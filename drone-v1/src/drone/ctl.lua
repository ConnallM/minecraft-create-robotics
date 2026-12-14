-- ctl.lua: one flight controller for hover, cruise and the transitions between them.
--
--  1. velocity loop: a_des = Kv (v_cmd - v) + a_ff (+ a small integral), limited
--  2. force needed: F_req = m (a_des - g)
--  3. attitude + thrust: find the nose direction x so that thrust along x plus the
--     model's aerodynamic force at that attitude gives F_req (a few damped fixed-point
--     steps). At low speed this points the nose along F_req (hover: straight up); at
--     cruise speed the wing makes most of it and x stays near the flight path. The roll
--     about x: in a hover the belly faces ref.belly (compass deg); in cruise the dorsal
--     side leans toward the needed force (banked turns). Blended by airspeed.
--  4. attitude loop: body rate from the quaternion error, angular acceleration from the
--     rate error, torque = I*alpha + w x I w
--  5. allocation: thrust split, gyro tilts and elevons by weighted least squares on the
--     model's own Jacobian (elevons fade in by themselves as airspeed grows), limited to
--     what the actuators can reach by the next tick: props ease toward the motor speed
--     (so the rpm command overshoots to get there: the lag is inverted), gyro tilt slews
--     2.87 deg/tick, elevons turn at the servo rate.
local V = require("vec")
local A = require("aero")
local C = {}

C.P = {
    Kv = 1.6, Kv_cruise = 0.9, Ki = 0.8, Ki_h = 0.3, Imax = 4.0, Ivel = 4, Iatt = 10,
    amax_hover = 6, amax_cruise = 4, dTau = 1.5, dMax = 8,       -- cruise: gentle - the sails carry only ~1/4 of the weight
    V_lo = 4, V_hi = 9,                    -- airspeed blend hover -> cruise (b/s)
    aoa_max = 90,                          -- deg between nose and flight path in fast cruise (the sails
                                           -- lift the same at any angle - no stall - so only "not backwards";
                                           -- 30 held the nose to the path while the props still carried
                                           -- most of the weight and dived it into the ground in the sim)
    aoa_speed = {12, 18},                  -- the aoa limit fades in between these airspeeds (b/s);
                                           -- below them the nose is free to flare up (tail-sitter slow-down)
    bank = 0.3,                            -- share of the wing blend that banks the dorsal into the force
    newton = 4,                            -- attitude solve iterations per tick
    -- body axes: x = nose (hover heading), y = dorsal (hover roll / cruise yaw), z = span (pitch)
    Kq = {1.5, 2.5, 2.5}, Kw = {3, 4, 4},  -- attitude (1/s) and rate (1/s) gains
    yawWing = {Kq = 1.5, Kw = 6},          -- yaw (y) gains in wing flight (blended by wc): softer and
                                           -- better damped - 2.5/4 weaved and diverged on long 22 b/s legs
    wmax = {0.8, 1.5, 1.5},                -- rad/s body rate limits
    authUse = 0.6,                         -- fraction of the torque authority the attitude loop may ask for
    hoverTwist = {use = 0.3, wmax = 0.35}, -- hover heading: share of its authority, rate limit (rad/s)
    brake = 0.5,                           -- decelerate rotations at this fraction of the authority
    aup_max = 5, adown_max = 6,            -- vertical acceleration limits (b/s^2)
    wT = 3,                                -- weight of thrust vs torque in the allocation
    twist_wait = {3, 10},                  -- hover: heading turns at full rate below 4 deg tilt error, stops by 15
    twist_row = 0.2,                       -- hover: weight of the heading torque in the allocation
    tilt_max = 11,                         -- deg gyro cone used
    el_max = 25,                           -- deg elevon deflection used
    rpm_max = 256,
    lamT = 1e-4, lamTilt = 1e-5, lamEl = 1e-5, lamTiltCruise = 1e-5,   -- pull toward equal thrust / no tilt / no elevon (weak)
    tilt_slew = 2.6,                       -- deg/tick the allocation may move a gyro (bench: 2.87)
    el_rate = 7.0,                         -- deg/tick the allocation may move an elevon (24 rpm servo: 7.2)
    lag_inv = 1.0,                         -- prop lag inversion (1 = dead-beat; <1 slows the reach and the command alike)
}

C.elZero = {0, 0}           -- elevon zero (bearing deg) per side, from drone.cfg
C.dbg = {}
local integ = {0, 0, 0}
-- disturbance estimate (world accel the model gets wrong: sail drag / lift / thrust errors) and
-- the acceleration commanded last tick, to compare with the one measured
local dist, aPrev = {0, 0, 0}, nil
local xPrev = nil
local uPrev = {0, 0, 0, 0, 0, 0, 0, 0}

-- actuator state expected during the next physics tick (what the last command reaches)
C.act = nil                 -- {rpm = {r1, r2}, u = {u1..u8}}

function C.reset() integ = {0, 0, 0} dist, aPrev = {0, 0, 0}, nil xPrev = nil uPrev = {0, 0, 0, 0, 0, 0, 0, 0} C.act = nil end

-- start from known actuator state (props spinning at rpm, no tilt, elevons at 0)
function C.initAct(rpm1, rpm2)
    C.act = {rpm = {rpm1 or 0, rpm2 or 0}}
    uPrev = {0, 0, 0, 0, 0, 0, 0, 0}
end
-- measured prop rotation (gyro getRotationSpeed, signed by hw) corrects the estimate
function C.measuredRpm(i, rpm)
    if C.act and rpm then C.act.rpm[i] = C.act.rpm[i] + 0.5 * (math.abs(rpm) - C.act.rpm[i]) end
end

local function compassVec(deg) local r = math.rad(deg) return {math.sin(r), 0, -math.cos(r)} end
C.compassVec = compassVec

-- ------------------------------------------------------------------ attitude solve
local function chooseY(x, s, ref, Freq, wc)
    local yh
    -- dorsal away from the belly direction b, turning up as the nose pitches over toward b:
    -- (x.b) up - b across the nose is -b with the nose up and up with the nose along b, never
    -- zero in between (plain -b vanishes in flat flight); flared back (x.b < 0) it stays -b
    if ref.belly then
        local b = compassVec(ref.belly)
        yh = V.unit(V.perp({-b[1], math.max(0, V.dot(x, b)), -b[3]}, x), nil)
    end
    if not yh or V.len(yh) < 0.5 then yh = V.unit(V.perp(s.y, x), {0, 1, 0}) end
    local yc = V.unit(V.perp(Freq, x), nil)
    if not yc or V.len(yc) < 0.5 then yc = V.unit(V.perp({0, 1, 0}, x), yh) end
    -- banking (dorsal toward the force) only up to P.bank: rolling about the nose is slow
    -- (~7 deg/s in game) and the sails lift too little for banking to turn much anyway
    local y = V.unit(V.perp(V.lerp(yh, yc, wc * C.P.bank), x), yh)
    return y
end

-- nose direction x where the props' thrust (along x) and the wing's force at that attitude
-- add up to Freq: the part of Freq - Faero(x) across x must vanish. Damped Newton on the
-- two angles across x, from last tick's answer; the nose stays within aoa_max of the
-- flight path in cruise. Returns x, y (dorsal) and the thrust needed along x.
local function aeroWorld(x, s, ref, Freq, wc, elTrim)
    local y = chooseY(x, s, ref, Freq, wc)
    local q = V.qFromAxes(x, y, V.cross(x, y))
    local Fa = A.aeroWrench(V.qrotInv(q, s.v), {0, 0, 0}, s.pressure, elTrim, C.elZero)
    local r = V.sub(Freq, V.qrot(q, Fa))
    return V.perp(r, x), r, y
end

local function aoaClamp(x, vdir, wc)
    if not vdir or wc <= 0 then return x end
    local lim = math.rad(180 - (180 - C.P.aoa_max) * wc)
    if V.dot(x, vdir) >= math.cos(lim) then return x end
    local side = V.unit(V.perp(x, vdir), nil)
    if V.len(side) < 0.5 then return x end
    return V.add(V.scale(vdir, math.cos(lim)), V.scale(side, math.sin(lim)))
end

function C.solveAttitude(s, ref, Freq, wc, elTrim)
    local vdir = s.speed > 0.5 and V.scale(s.v, 1 / s.speed) or nil
    local wa = V.smoothstep(s.speed, C.P.aoa_speed[1], C.P.aoa_speed[2])
    local x = xPrev
    if not x then
        local _, r0 = aeroWorld(s.x, s, ref, Freq, wc, elTrim)
        x = V.unit(r0, s.x)
    end
    local W = A.mass * 11
    local f, r, y = aeroWorld(x, s, ref, Freq, wc, elTrim)
    for _ = 1, C.P.newton do
        if V.len(f) < 0.002 * W then break end
        local b1 = V.unit(V.perp(y, x), nil)
        if V.len(b1) < 0.5 then break end
        local b2 = V.cross(x, b1)
        local h = 0.02
        local f1 = aeroWorld(V.unit(V.madd(x, b1, h)), s, ref, Freq, wc, elTrim)
        local f2 = aeroWorld(V.unit(V.madd(x, b2, h)), s, ref, Freq, wc, elTrim)
        local g = {V.dot(f, b1), V.dot(f, b2)}
        local J = {{(V.dot(f1, b1) - g[1]) / h, (V.dot(f2, b1) - g[1]) / h},
                   {(V.dot(f1, b2) - g[2]) / h, (V.dot(f2, b2) - g[2]) / h}}
        local d = V.solve(J, {-g[1], -g[2]})
        if not d then break end
        local n = math.sqrt(d[1] * d[1] + d[2] * d[2])
        if n > 0.25 then d[1], d[2] = d[1] * 0.25 / n, d[2] * 0.25 / n end
        local xn = aoaClamp(V.unit(V.add(x, V.add(V.scale(b1, d[1]), V.scale(b2, d[2])))), vdir, wa)
        local fn, rn, yn = aeroWorld(xn, s, ref, Freq, wc, elTrim)
        if V.len(fn) > V.len(f) * 1.5 then break end      -- no progress: keep the last good one
        x, f, r, y = xn, fn, rn, yn
    end
    x = aoaClamp(x, vdir, wa)
    y = chooseY(x, s, ref, Freq, wc)
    xPrev = x
    return x, y, math.max(0, V.dot(r, x))
end

-- ------------------------------------------------------------------ allocation
-- u = {T1, T2, ay1, az1, ay2, az2, el1, el2}; rows: thrust along body x, torque x y z
local NU = 8
local function rows(vb, wb, p, u)
    local F, Tq = A.wrench(vb, wb, p, u, C.elZero)
    local Fa = A.aeroWrench(vb, wb, p, {u[7], u[8]}, C.elZero)
    return {F[1] - Fa[1], Tq[1], Tq[2], Tq[3]}
end

local function scales()
    local W0 = A.mass * 11
    return {W0 / 2, W0 / 2, 0.2, 0.2, 0.2, 0.2, 20, 20}
end

-- rows at u and d(row)/d(u_j) by finite differences: J[j][i]
local function jacobian(s, u, SC)
    local r0 = rows(s.vb, s.wb, s.pressure, u)
    local J = {}
    for j = 1, NU do
        local up = {}
        for k = 1, NU do up[k] = u[k] end
        local h = SC[j] * 0.05
        up[j] = up[j] + h
        local r1 = rows(s.vb, s.wb, s.pressure, up)
        J[j] = {}
        for i = 1, 4 do J[j][i] = (r1[i] - r0[i]) / h end
    end
    return r0, J
end

-- box (lo/hi per variable) + the gyro cone
local function clampU(u, lo, hi)
    local tm = math.sin(math.rad(C.P.tilt_max))
    for j = 1, NU do u[j] = V.clamp(u[j], lo[j], hi[j]) end
    for i = 1, 2 do
        local a, b = u[1 + 2 * i], u[2 + 2 * i]
        local n = math.sqrt(a * a + b * b)
        if n > tm then u[1 + 2 * i], u[2 + 2 * i] = a * tm / n, b * tm / n end
    end
    return u
end

-- torque each body axis can be given right now (about the current trim), from the Jacobian
function C.authority(J, Treq, Tmax)
    local tm = math.sin(math.rad(C.P.tilt_max)) * 0.7
    local half = {}
    for i = 1, 2 do half[i] = math.max(0, math.min(Treq / 2, Tmax[i] - Treq / 2)) end
    half[3], half[4], half[5], half[6] = tm, tm, tm, tm
    half[7], half[8] = C.P.el_max, C.P.el_max
    local auth = {0, 0, 0}
    for i = 1, 3 do
        for j = 1, NU do auth[i] = auth[i] + math.abs(J[j][i + 1]) * half[j] end
    end
    return auth
end

-- weighted least squares with box limits (active set: clamp, fix, re-solve)
function C.allocate(s, Treq, tauReq, lo, hi, r0, J, u0, wx)
    local W0 = A.mass * 11
    local SC = scales()
    local L = 3
    local rowW = {C.P.wT / W0, (wx or 1) / (W0 * L), 1 / (W0 * L), 1 / (W0 * L)}
    local b = {Treq, tauReq[1], tauReq[2], tauReq[3]}
    local pref = {Treq / 2, Treq / 2, 0, 0, 0, 0, 0, 0}
    -- in cruise the elevons should hold the trim and leave the gyro cone free
    local lt = C.P.lamTilt + (C.P.lamTiltCruise - C.P.lamTilt) * (wx and (wx - C.P.twist_row) / (1 - C.P.twist_row) or 0)
    local lam = {C.P.lamT, C.P.lamT, lt, lt, lt, lt, C.P.lamEl, C.P.lamEl}
    local u = {}
    for j = 1, NU do u[j] = u0[j] end
    local fixed = {}
    for pass = 1, 4 do
        if pass > 1 then r0, J = jacobian(s, u, SC) end
        local e = {}
        for i = 1, 4 do e[i] = (b[i] - r0[i]) * rowW[i] end
        local free = {}
        for j = 1, NU do if not fixed[j] then free[#free + 1] = j end end
        local n = #free
        if n == 0 then break end
        local H, g = {}, {}
        for a = 1, n do
            H[a] = {}
            local ja = free[a]
            local s1 = 0
            for i = 1, 4 do s1 = s1 + J[ja][i] * SC[ja] * rowW[i] * e[i] end
            g[a] = s1 + lam[ja] * (pref[ja] - u[ja]) / SC[ja]
            for c = 1, n do
                local jc = free[c]
                local s2 = 0
                for i = 1, 4 do s2 = s2 + J[ja][i] * SC[ja] * J[jc][i] * SC[jc] * rowW[i] * rowW[i] end
                H[a][c] = s2 + (a == c and lam[ja] or 0)
            end
        end
        local dz = V.solve(H, g)
        if not dz then break end
        local un = {}
        for k = 1, NU do un[k] = u[k] end
        for a = 1, n do un[free[a]] = u[free[a]] + dz[a] * SC[free[a]] end
        local uc = clampU({table.unpack(un)}, lo, hi)
        local anyNew = false
        for j = 1, NU do
            if not fixed[j] and math.abs(uc[j] - un[j]) > 1e-9 then fixed[j] = true anyNew = true end
        end
        u = uc
        if not anyNew then break end
    end
    return u
end

-- ------------------------------------------------------------------ main update
-- s: est state; ref = {vcmd = world v, aff = world accel ff (opt), belly = compass deg (opt),
--   amax (opt), Kv (opt), hold = true for position hold integral, wcMax (opt) = cap on the
--   hover->wing blend, 0 = hover-only whatever the speed}
-- returns cmd = {rpm = {..}, dir = {{body dir},{..}}, el = {deg, deg}, T = {..}} and debug
function C.update(s, ref, dt)
    local P = C.P
    local m, g = A.mass, 11
    local wc = math.min(V.smoothstep(s.speed, P.V_lo, P.V_hi), ref.wcMax or 1)   -- wcMax 0: hover-only
    local Kv = ref.Kv or (P.Kv + (P.Kv_cruise - P.Kv) * wc)
    local ev = V.sub(ref.vcmd, s.v)
    -- integral only while holding a point, close to it and with the attitude settled
    -- (no wind-up while recovering from a knock)
    if ref.hold and dt and dt > 0 and V.len(ev) < P.Ivel and (C.dbg.attErr or 0) < P.Iatt then
        integ = {integ[1] + ev[1] * P.Ki_h * dt, integ[2] + ev[2] * P.Ki * dt, integ[3] + ev[3] * P.Ki_h * dt}
        integ = V.clampLen(integ, P.Imax)
    else
        integ = V.scale(integ, 0.98)
    end
    local a = V.add(V.scale(ev, Kv), integ)
    if ref.aff then a = V.add(a, ref.aff) end
    local amax = ref.amax or (P.amax_hover + (P.amax_cruise - P.amax_hover) * wc)
    -- vertical first: never trade away the climb/sink correction for sideways acceleration
    local ah = V.clampLen({a[1], 0, a[3]}, amax)
    a = {ah[1], V.clamp(a[2], -P.adown_max, P.aup_max), ah[3]}
    -- model-error compensation: what the last command actually achieved vs what it asked for,
    -- low-passed (P.dTau s), only while wing-borne and the attitude follows (else the miss is
    -- the attitude, not the model). The flight that stalled at 8-11 b/s with the props at 130
    -- rpm: the model's sails pushed back far less than the real ones, so it never asked for more.
    if aPrev and s.aRaw and dt and dt > 0 and wc > 0.3 and (C.dbg.attErr or 0) < P.Iatt then
        local f = math.min(1, dt / P.dTau)
        local inn = V.sub(s.aRaw, aPrev)
        if V.len(inn) > 2 * P.dMax then f = 0 end   -- a velocity glitch, not physics: ignore it
        for k = 1, 3 do dist[k] = dist[k] + (inn[k] - dist[k]) * f end
        dist = V.clampLen(dist, P.dMax)
    else
        dist = V.scale(dist, 0.97)
    end
    local ac = {a[1] - dist[1] * wc, a[2] - dist[2] * wc, a[3] - dist[3] * wc}
    aPrev = ac
    local Freq = {m * ac[1], m * (ac[2] + g), m * ac[3]}

    local elTrim = {uPrev[7], uPrev[8]}
    local x, y, Treq = C.solveAttitude(s, ref, Freq, wc, elTrim)
    local z = V.cross(x, y)
    local qd = V.qFromAxes(x, y, z)

    -- thrust limits at this airspeed
    local Tmax = {}
    for i = 1, 2 do
        local pr = A.props[i]
        local vax = pr and V.dot(s.vb, pr.axis) or 0
        Tmax[i] = A.maxThrust(vax, s.pressure, P.rpm_max)
    end
    Treq = math.min(Treq, (Tmax[1] + Tmax[2]) * 0.9)

    -- reachable by the next tick
    if not C.act then
        local r = A.rpmFor(Treq / 2, 0, s.pressure)
        C.initAct(r, r)
    end
    local spin = A.params.spin or 0.14
    local lo, hi = {}, {}
    local vax = {}
    for i = 1, 2 do
        local pr = A.props[i]
        vax[i] = pr and V.dot(s.vb, pr.axis) or 0
        local r0 = C.act.rpm[i]
        lo[i] = A.thrust(r0 + spin * (0 - r0) * P.lag_inv, vax[i], s.pressure)
        hi[i] = math.min(Tmax[i], A.thrust(r0 + spin * (P.rpm_max - r0) * P.lag_inv, vax[i], s.pressure))
    end
    local ts = math.sin(math.rad(P.tilt_slew))
    for j = 3, 6 do lo[j], hi[j] = uPrev[j] - ts, uPrev[j] + ts end
    for j = 7, 8 do
        lo[j] = math.max(-P.el_max, uPrev[j] - P.el_rate)
        hi[j] = math.min(P.el_max, uPrev[j] + P.el_rate)
    end

    -- what each axis can do now
    local SC = scales()
    local u0 = {table.unpack(uPrev)}
    for i = 1, 2 do u0[i] = A.thrust(C.act.rpm[i], vax[i], s.pressure) end
    u0 = clampU(u0, lo, hi)
    local r0, J = jacobian(s, u0, SC)
    local auth = C.authority(J, Treq, Tmax)

    -- attitude -> body rate -> angular acceleration, each axis bounded by its authority
    -- split the error: tilt (where the nose points) then twist (about the nose). In a hover
    -- the twist is the heading and waits for the tilt (they share the gyro cone); in cruise
    -- the twist is the bank and matters as much as the rest.
    local et = V.qrotInv(s.q, V.cross(s.x, x))
    local sn = V.len(et)
    local tiltAng = math.atan2(sn, V.dot(s.x, x))
    et = sn > 1e-9 and V.scale(et, tiltAng / sn) or {0, 0, 0}
    local qt = V.qmul(s.q, V.qexp(et))
    local etw = V.qlog(V.qmul(V.qconj(qt), qd))
    local twistW = wc + (1 - wc) * (1 - V.smoothstep(math.deg(tiltAng), P.twist_wait[1], P.twist_wait[2]))
    local e = {et[1] + etw[1] * twistW, et[2] + etw[2], et[3] + etw[3]}
    local Iw = V.mv(A.I, s.wb)
    local gyroT = V.cross(s.wb, Iw)
    local wd, alpha, amaxAx = {}, {}, {}
    for i = 1, 3 do
        local use, wm = P.authUse, P.wmax[i]
        if i == 1 then
            use = P.hoverTwist.use + (P.authUse - P.hoverTwist.use) * wc
            wm = P.hoverTwist.wmax + (P.wmax[1] - P.hoverTwist.wmax) * wc
        end
        local am = math.max(0.03, use * auth[i] / A.I[i][i])
        amaxAx[i] = am
        local ae = math.abs(e[i])
        local kq, kw = P.Kq[i], P.Kw[i]
        if i == 2 then kq, kw = kq + (P.yawWing.Kq - kq) * wc, kw + (P.yawWing.Kw - kw) * wc end
        local w = math.min(wm, kq * ae, math.sqrt(2 * P.brake * am * ae))
        wd[i] = V.sign(e[i]) * w
        alpha[i] = V.clamp(kw * (wd[i] - s.wb[i]), -am, am)
    end
    local tau = V.add(V.mv(A.I, alpha), gyroT)

    local u = C.allocate(s, Treq, tau, lo, hi, r0, J, u0, P.twist_row + (1 - P.twist_row) * wc)
    uPrev = u

    local cmd = {T = {u[1], u[2]}, el = {u[7], u[8]}, rpm = {}, dir = {}}
    for i = 1, 2 do
        local pr = A.props[i]
        local ax = pr and pr.axis or {1, 0, 0}
        local e1 = math.abs(ax[2]) < 0.9 and V.unit(V.perp({0, 1, 0}, ax)) or V.unit(V.perp({1, 0, 0}, ax))
        local e2 = V.cross(ax, e1)
        cmd.dir[i] = V.unit(V.add(ax, V.add(V.scale(e1, u[1 + 2 * i]), V.scale(e2, u[2 + 2 * i]))))
        -- rotation wanted next tick -> motor speed that gets there through the lag
        local rw = A.rpmFor(u[i], vax[i], s.pressure)
        local r0 = C.act.rpm[i]
        local rc = V.clamp(r0 + (rw - r0) / (spin * P.lag_inv), 0, P.rpm_max)
        cmd.rpm[i] = rc
        C.act.rpm[i] = r0 + spin * (math.floor(rc + 0.5) - r0)
    end
    C.dbg = {wc = wc, a = a, Freq = Freq, xd = x, yd = y, Treq = Treq, err = e, wd = wd, tau = tau, u = u,
             integ = integ, attErr = math.deg(V.len(e)), Tmax = Tmax, auth = auth, amaxAx = amaxAx}
    return cmd, C.dbg
end

return C

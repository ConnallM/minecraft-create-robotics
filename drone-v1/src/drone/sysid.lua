-- sysid.lua: learning the drone's dynamics.
--
-- In flight (every tick, cheap): recursive least squares on
--     m (a_measured - g) = cT * F_thrust(model) + cA * F_aero(model)
-- (3 equations a tick, world frame). cT scales the props' thrust (A.params.kT), cA the
-- sail forces (A.params.kA). The thrust that acted is the one the controller planned two
-- ticks ago (a command lands one tick after it is written and the finite-difference
-- acceleration lags one more), so predictions wait in a short queue. Only updated while
-- the data says something (enough force, attitude not changing wildly), with forgetting
-- so the estimate follows slow changes (fuel, a dropped payload).
-- Applied gently: A.params move a fraction of the way each second, inside hard bounds,
-- and the learned values are saved in drone.cfg on landing.
--
-- On the arm (bench, the drone held still): prop sign/thrust check from the gyro's own
-- getThrust/getThrustVector, elevon servo sweep (sign, zero, rate), sensor listing.
local V = require("vec")
local A = require("aero")
local L = {}

L.P = {
    delay = 2,          -- ticks between a planned thrust and the acceleration it shows in
    lambda = 0.997,     -- forgetting factor per tick (~17 s memory)
    minF = 0.3,         -- only learn while |F_thrust| or |F_aero| > minF * weight
    maxRate = 1.2,      -- skip ticks turning faster than this (rad/s)
    apply = 0.1,        -- fraction per second the model moves toward the estimate
    bounds = {cT = {0.5, 1.8}, cA = {0.5, 2.0}},
    p0 = 1.0,           -- initial covariance
}

L.est = {cT = 1, cA = 1, n = 0}
local Pm = {{L.P.p0, 0}, {0, L.P.p0}}
local queue = {}
local base = nil         -- the model's params when learning started (estimates scale these)

function L.reset()
    L.est = {cT = 1, cA = 1, n = 0}
    Pm = {{L.P.p0, 0}, {0, L.P.p0}}
    queue = {}
    base = {kT = A.params.kT, kA = A.params.kA}
end

-- world-frame thrust force of planned actuator vector u (body dirs as ctl makes them)
local function thrustWorld(q, u)
    local F = {0, 0, 0}
    for i = 1, 2 do
        local pr = A.props[i]
        if pr then
            local ax = pr.axis
            local e1 = math.abs(ax[2]) < 0.9 and V.unit(V.perp({0, 1, 0}, ax)) or V.unit(V.perp({1, 0, 0}, ax))
            local e2 = V.cross(ax, e1)
            local d = V.unit(V.add(ax, V.add(V.scale(e1, u[1 + 2 * i]), V.scale(e2, u[2 + 2 * i]))))
            F = V.madd(F, d, u[i])
        end
    end
    return V.qrot(q, F)
end

-- call once per control tick, after ctl.update: s = est state, u = the allocation just made,
-- elZero = elevon zeros. Returns true when the estimate moved.
function L.update(s, u, elZero, dt)
    if not base then L.reset() end
    -- this tick's plan, to be compared `delay` ticks from now
    queue[#queue + 1] = {u = {table.unpack(u)}}
    if #queue <= L.P.delay then return false end
    local old = table.remove(queue, 1)
    if not (s.aRaw and dt and dt > 0) then return false end
    if V.len(s.wb) > L.P.maxRate then return false end
    -- regressors with the model as it stands (scaled back to the base model)
    local kTnow, kAnow = A.params.kT, A.params.kA
    local Ft = V.scale(thrustWorld(s.q, old.u), base.kT / math.max(kTnow, 1e-6))
    -- the thrust that planned u assumed kTnow; with kT the props made u * kT/kTnow, so
    -- relative to the base model the regressor is u * base/kTnow (cT then = kT_true/base.kT)
    local Fa = A.aeroWrench(s.vb, s.wb, s.pressure, {old.u[7], old.u[8]}, elZero)
    Fa = V.scale(V.qrot(s.q, Fa), base.kA / math.max(kAnow, 1e-6))
    local W = A.mass * 11
    if V.len(Ft) < L.P.minF * W and V.len(Fa) < L.P.minF * W then return false end
    local y = {A.mass * s.aRaw[1], A.mass * (s.aRaw[2] + 11), A.mass * s.aRaw[3]}
    -- RLS, one row per axis (scaled by the weight to keep numbers near 1)
    local lam = L.P.lambda ^ (1 / 3)              -- forgetting spread over the three rows
    for k = 1, 3 do
        local h = {Ft[k] / W, Fa[k] / W}
        local yk = y[k] / W
        local Ph = {Pm[1][1] * h[1] + Pm[1][2] * h[2], Pm[2][1] * h[1] + Pm[2][2] * h[2]}
        local den = lam + h[1] * Ph[1] + h[2] * Ph[2]
        local K = {Ph[1] / den, Ph[2] / den}
        local err = yk - (h[1] * L.est.cT + h[2] * L.est.cA)
        L.est.cT = L.est.cT + K[1] * err
        L.est.cA = L.est.cA + K[2] * err
        local hP = {h[1] * Pm[1][1] + h[2] * Pm[2][1], h[1] * Pm[1][2] + h[2] * Pm[2][2]}
        for a = 1, 2 do for b = 1, 2 do Pm[a][b] = (Pm[a][b] - K[a] * hP[b]) / lam end end
    end
    -- keep P bounded (no wind-up when a direction is never excited)
    for a = 1, 2 do Pm[a][a] = V.clamp(Pm[a][a], 1e-4, 10) end
    L.est.n = L.est.n + 1
    return true
end

-- move the model toward the estimate (call every tick with dt); returns the change applied
function L.apply(dt)
    if not base or L.est.n < 40 then return nil end
    local b = L.P.bounds
    local cT = V.clamp(L.est.cT, b.cT[1], b.cT[2])
    local cA = V.clamp(L.est.cA, b.cA[1], b.cA[2])
    local f = math.min(1, L.P.apply * dt)
    local kT = A.params.kT + (base.kT * cT - A.params.kT) * f
    local kA = A.params.kA + (base.kA * cA - A.params.kA) * f
    A.params.kT, A.params.kA = kT, kA
    return {kT = kT, kA = kA, cT = cT, cA = cA}
end

function L.summary()
    return string.format("cT=%.3f cA=%.3f n=%d kT=%.3f kA=%.3f", L.est.cT, L.est.cA, L.est.n, A.params.kT, A.params.kA)
end

-- ------------------------------------------------------------------ bench tests (on the arm)
-- These run as plain functions with a `step(dt)` callback that keeps the main loop alive
-- (reads, telemetry) and a `log(fmt, ...)`. They return a result table for drone.cfg.

-- props: spin each one alone to a few speeds; the gyro bearing reports its own thrust and
-- thrust vector, which gives the rpm sign (thrust must point along +axis = toward the nose)
-- and checks kT against the mod's formula.
function L.benchProps(hw, step, log, rpms)
    rpms = rpms or {16, 32, 48}
    local res = {props = {}}
    for i = 1, 2 do
        local pr = hw.cfg.props and hw.cfg.props[i]
        local g = pr and hw.p(pr.gyro)
        if not g then log("BENCH prop %d: no gyro", i) else
            local rows = {}
            local sign = pr.sign or 1
            for _, r in ipairs(rpms) do
                hw.setProp(i, r, {1, 0, 0})
                step(2.0)                                   -- spin-up ~0.35 s time constant
                local okv, tv = pcall(g.getThrustVector)
                local okt, th = pcall(g.getThrust)
                local okr, rot = pcall(g.getRotationSpeed)
                local d = okv and type(tv) == "table" and V.xyz(tv) or nil
                local dn = d and V.unit(V.qrotInv(hw.Rb, d)) or nil        -- model frame
                rows[#rows + 1] = {rpm = r, thrust = okt and th or nil, rot = okr and rot or nil, dir = dn}
                log("BENCH prop %d rpm=%d thrust=%s rot=%s dir=%s", i, r, tostring(okt and th), tostring(okr and rot),
                    dn and V.fmt(dn, 2) or "?")
            end
            hw.setProp(i, 0, {1, 0, 0})
            step(1.0)
            -- sign: thrust vector should point along the prop axis (+x, toward the nose)
            local last = rows[#rows]
            if last and last.dir then
                local ax = A.props[i] and A.props[i].axis or {1, 0, 0}
                local c = V.dot(last.dir, ax)
                if c < -0.5 then sign = -sign log("BENCH prop %d: thrust pointed backwards -> sign flipped to %d", i, sign) end
            end
            -- kT from getThrust (which is before airflow scaling and pressure): thrust = kT * rpm
            local num, den = 0, 0
            for _, rw in ipairs(rows) do
                if rw.thrust and rw.rpm > 0 then num = num + math.abs(rw.thrust) * rw.rpm den = den + rw.rpm * rw.rpm end
            end
            local kT = den > 0 and num / den or nil
            log("BENCH prop %d: sign=%d kT(getThrust)=%s model=%.3f", i, sign, kT and string.format("%.3f", kT) or "?", A.params.kT)
            res.props[i] = {sign = sign, kT = kT, rows = rows}
        end
    end
    return res
end

-- elevons: drive each one to +/-15 and back, read the bearing angle: which motor sign
-- turns it which way, where it rests, how fast it moves.
function L.benchElevons(hw, step, log)
    local res = {elevons = {}}
    hw.armed = true
    for i = 1, 2 do
        local el = hw.cfg.elevons and hw.cfg.elevons[i]
        if not (el and hw.p(el.bearing)) then log("BENCH elevon %d: missing", i) else
            local function ang() hw.read() return hw.state.elevons[i].angle end
            local rest = ang()
            local trace = {}
            for _, d in ipairs({15, 0, -15, 0}) do
                hw.setElevon(i, d)
                local t0 = os.clock()
                for k = 1, 10 do step(0.1) trace[#trace + 1] = {d = d, t = os.clock() - t0, a = ang()} end
            end
            local up, dn
            for _, tr in ipairs(trace) do
                if tr.d == 15 then up = tr.a end
                if tr.d == -15 then dn = tr.a end
            end
            local sign = el.sign or 1
            if up and dn and rest and (up - rest) < 0 and (dn - rest) > 0 then sign = -sign end
            log("BENCH elevon %d rest=%s +15->%s -15->%s sign=%d", i, tostring(rest), tostring(up), tostring(dn), sign)
            res.elevons[i] = {sign = sign, rest = rest, up = up, dn = dn, trace = trace}
        end
    end
    hw.safe()
    return res
end

-- which torsion spring drives which elevon (setup never paired them, so the limits stayed 0
-- and the elevons never moved in flight). This asks the springs: all springs
-- open, ONE elevon motor turning at a time - the spring that reports isRunning is that elevon's.
-- (getAngle does read the angle: it read 0 because the unpaired springs sat at limit 0.)
-- Also logs the raw bearing readings (what getAngle / other getters actually return).
function L.benchSprings(hw, step, log)
    local res = {springs = {}}
    local springs, seen = {}, {}
    for _, sp in ipairs(hw.found.spring or {}) do if not seen[sp] then seen[sp] = true springs[#springs + 1] = sp end end
    local els = hw.cfg.elevons or {}
    local function setLim(l) for _, sp in ipairs(springs) do pcall(hw.p(sp).setLimit, l) end end
    local function spinOne(i, rpm)
        local m = els[i] and hw.p(els[i].motor)
        local r = rpm * ((els[i] and els[i].sign) or 1)
        if m and m.setGeneratedSpeed then pcall(m.setGeneratedSpeed, r)
        elseif m and m.setTargetSpeed then pcall(m.setTargetSpeed, r) end
    end
    local function raw(i)
        local b = els[i] and hw.p(els[i].bearing)
        if not b then return "missing" end
        local out = {}
        for _, f in ipairs({"getAngle", "getRotationSpeed", "getSpeed", "isAssembled"}) do
            if b[f] then local ok, v = pcall(b[f]) out[#out + 1] = f .. "=" .. tostring(ok and v or "err") end
        end
        return table.concat(out, " ")
    end
    setLim(45)
    for i = 1, 2 do
        step(0.5)
        local hits = {}
        spinOne(i, 24)
        for k = 1, 12 do
            step(0.1)
            for _, sp in ipairs(springs) do
                local ok, r = pcall(hw.p(sp).isRunning)
                if ok and r then hits[sp] = (hits[sp] or 0) + 1 end
            end
            if k == 6 then log("BENCH elevon %d turning: bearing %s", i, raw(i)) end
        end
        spinOne(i, 0)
        local list, who = {}, nil
        for _, sp in ipairs(springs) do
            list[#list + 1] = string.format("%s %d/12", sp, hits[sp] or 0)
            if (hits[sp] or 0) >= 1 then who = (who == nil) and sp or false end   -- a spring turns only until it reaches its limit
        end
        log("BENCH elevon %d motor only: springs running %s -> %s", i, table.concat(list, ", "),
            who and who or (who == false and "more than one" or "none"))
        if who then res.springs[i] = who end
        step(1.5)
    end
    setLim(0)
    if not (res.springs[1] and res.springs[2]) or res.springs[1] == res.springs[2] then
        log("BENCH springs: not a clean pair (%s / %s) - nothing saved", tostring(res.springs[1]), tostring(res.springs[2]))
        res.springs = nil
    end
    return res
end

return L

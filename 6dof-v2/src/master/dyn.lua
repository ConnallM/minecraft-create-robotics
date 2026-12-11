-- dyn: dynamics model + measurement for the clutch arm (master 89).
--
-- How a locked swivel bearing behaves (read from Simulated's bytecode,
-- SwivelBearingBlockEntity.updateServoCoefficients):
--   I_used = max(10, inertia of the BIGGER of the two bodies it joins, about the axis)
--            (the base is not a body, so J1 uses its own body only)
--   spring  k = swivel_stiffness * I_used     (config, default 1600)
--   damper  c = swivel_damping   * I_used     (config, default 40)
-- It's a spring-damper pulling the body to the bearing's target angle. The
-- body each spring really swings is the whole chain above it, I_true >> I_used,
-- so with I_ratio = I_used / I_true:
--   natural frequency  wn   = sqrt(stiffness * I_ratio)
--   damping ratio      zeta = swivel_damping / (2*sqrt(stiffness)) * sqrt(I_ratio)
--   gravity sag        = gravity torque / k
-- `dyn` predicts these from each body's mass / inertia (cc_sable telemetry);
-- `ring` measures them from the bodies' real orientations during a step.
local M = {}

local STIFFNESS = 1600     -- simulated-server.toml swivel_stiffness (keep in sync)
local DAMPING   = 40       -- simulated-server.toml swivel_damping

local ctx                  -- set by M.init: P, NJ, kin, move, sync, angles, LOG, print
function M.init(c) ctx = c end

-- ---------- quaternion / vector helpers ({w, x, y, z}) ----------
local function qmul(a, b)
    return {a[1]*b[1] - a[2]*b[2] - a[3]*b[3] - a[4]*b[4],
            a[1]*b[2] + a[2]*b[1] + a[3]*b[4] - a[4]*b[3],
            a[1]*b[3] - a[2]*b[4] + a[3]*b[1] + a[4]*b[2],
            a[1]*b[4] + a[2]*b[3] - a[3]*b[2] + a[4]*b[1]}
end
local function qconj(q) return {q[1], -q[2], -q[3], -q[4]} end
local function qrot(q, v)
    local r = qmul(qmul(q, {0, v[1], v[2], v[3]}), qconj(q))
    return {r[2], r[3], r[4]}
end
local function qmat(q)   -- rotation matrix
    local w, x, y, z = q[1], q[2], q[3], q[4]
    return {{1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)},
            {2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)},
            {2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)}}
end
local function dot(a, b) return a[1]*b[1] + a[2]*b[2] + a[3]*b[3] end
local function sub(a, b) return {a[1] - b[1], a[2] - b[2], a[3] - b[3]} end
local function cross(a, b) return {a[2]*b[3] - a[3]*b[2], a[3]*b[1] - a[1]*b[3], a[1]*b[2] - a[2]*b[1]} end
local function mvec(A, v)
    return {A[1][1]*v[1] + A[1][2]*v[2] + A[1][3]*v[3],
            A[2][1]*v[1] + A[2][2]*v[2] + A[2][3]*v[3],
            A[3][1]*v[1] + A[3][2]*v[2] + A[3][3]*v[3]}
end
local function quadform(I, a) return dot(a, mvec(I, a)) end   -- a^T I a
local function norm180(a) return (a + 180) % 360 - 180 end

-- Physical angle of joint j (degrees) from the parent / child body orientations:
-- the twist of the relative rotation about the joint axis.
local function physAngle(j, qParent, qChild)
    local qr = qmul(qconj(qParent), qChild)
    local a = ctx.kin.model.joints[j].axis
    local s = qr[2]*a[1] + qr[3]*a[2] + qr[4]*a[3]
    local ang = math.deg(2 * math.atan2(s, qr[1]))
    return norm180(ctx.kin.model.signs[j] * ang)
end

-- ---------- telemetry ----------
local function probeAll(timeout)
    rednet.broadcast({}, ctx.P .. "probe")
    local snaps, n = {}, 0
    local deadline = os.clock() + (timeout or 2)
    while n < 6 do
        local rem = deadline - os.clock()
        if rem <= 0 then break end
        local _, m = rednet.receive(ctx.P .. "probed", rem)
        if type(m) == "table" and m.body and not snaps[m.body] then
            snaps[m.body] = m.snap or false
            n = n + 1
        end
    end
    return snaps
end

-- ---------- settle wait ----------
-- Poll every body's angular velocity until the whole arm is still (two polls
-- in a row under `thresh` rad/s). Returns seconds waited and the last worst
-- rate, or nil if no telemetry answers. Gives up after `timeout` seconds.
function M.settle(timeout, thresh)
    thresh = thresh or 0.01
    local t0, calm, worst = os.clock(), 0, 0
    while os.clock() - t0 < (timeout or 5) do
        local snaps = probeAll(0.5)
        local got = 0
        worst = 0
        for b = 1, 6 do
            local s = snaps[b]
            if s and s.w then
                got = got + 1
                worst = math.max(worst, math.sqrt(s.w[1]^2 + s.w[2]^2 + s.w[3]^2))
            end
        end
        if got == 0 then return nil end
        if worst < thresh then
            calm = calm + 1
            if calm >= 2 then return os.clock() - t0, worst end
        else
            calm = 0
        end
        sleep(0.05)
    end
    return os.clock() - t0, worst
end

-- ---------- model prediction ----------
function M.predict()
    local snaps = probeAll(2)
    for b = 1, 6 do
        if not snaps[b] then ctx.print("No telemetry from body " .. b .. " (its computer must be on the moving part)") return nil end
        local s = snaps[b]
        if type(s.q) ~= "table" or type(s.q[1]) ~= "number" or type(s.mass) ~= "number" or type(s.com) ~= "table"
            or type(s.com[1]) ~= "number" or type(s.inertia) ~= "table" then
            ctx.print("Body " .. b .. " sent telemetry in an unexpected format - update tele.lua on its computer")
            ctx.LOG("DYN bad_snap body=%d %s", b, textutils and textutils.serialize(s) or "?")
            return nil
        end
    end
    local kin, model = ctx.kin, ctx.kin.model
    local q = {} for j = 1, ctx.NJ do q[j] = ctx.angles[j] or 0 end
    local T = kin.transforms(q)
    local wt = model.world.t
    -- every body's COM (world) and inertia tensor (world axes)
    local body = {}
    for b = 1, 6 do
        local s = snaps[b]
        local sc = type(s.scale) == "table" and s.scale[1] or (s.scale or 1)
        local local_ = sub(s.com, s.rot)
        local r = qrot(s.q, local_)
        local comW = {s.pos[1] + r[1]*sc, s.pos[2] + r[2]*sc, s.pos[3] + r[3]*sc}
        local R = qmat(s.q)
        -- I_world = R I R^T
        local IW = {}
        for i = 1, 3 do
            IW[i] = {}
            for k = 1, 3 do
                local acc = 0
                for a = 1, 3 do for c = 1, 3 do acc = acc + R[i][a] * s.inertia[a][c] * R[k][c] end end
                IW[i][k] = acc
            end
        end
        body[b] = {m = s.mass, com = comW, I = IW, Ilocal = s.inertia}
    end
    local g = 9.81
    local okG, grav = pcall(function() return aero.getGravity() end)
    local gvec = {0, -g, 0}
    if okG and type(grav) == "table" and grav.y then gvec = {grav.x, grav.y, grav.z} end

    local rows, worstNeed = {}, 0
    for j = 1, ctx.NJ do
        local jd = model.joints[j]
        local tr = T[j - 1]
        local a = mvec(tr.R, jd.axis)
        local pv = mvec(tr.R, jd.pivot)
        local pivotW = {pv[1] + tr.t[1] + wt[1], pv[2] + tr.t[2] + wt[2], pv[3] + tr.t[3] + wt[3]}
        local Itrue, tau = 0, 0
        for b = j, 6 do
            local B = body[b]
            local r = sub(B.com, pivotW)
            local along = dot(r, a)
            Itrue = Itrue + quadform(B.I, a) + B.m * (dot(r, r) - along * along)
            tau = tau + dot(cross(r, {gvec[1] * B.m, gvec[2] * B.m, gvec[3] * B.m}), a)
        end
        local Ichild = quadform(body[j].Ilocal, jd.axis)
        local Iused
        if j == 1 then Iused = math.max(10, Ichild)
        else Iused = math.max(10, math.max(quadform(body[j - 1].Ilocal, jd.axis), Ichild)) end
        local ratio = Iused / Itrue
        local wn = math.sqrt(STIFFNESS * ratio)
        local zeta = DAMPING / (2 * math.sqrt(STIFFNESS)) * math.sqrt(ratio)
        local settle = zeta < 1 and 4 / (zeta * wn) or 4 / wn
        local sag = math.deg(tau / (STIFFNESS * Iused))
        local need = 0.8 * 2 * math.sqrt(STIFFNESS) / math.sqrt(ratio)   -- damping for zeta = 0.8
        worstNeed = math.max(worstNeed, need)
        rows[j] = {Iused = Iused, Itrue = Itrue, wn = wn, zeta = zeta, settle = settle, sag = sag, need = need,
                   mass = 0}
        for b = j, 6 do rows[j].mass = rows[j].mass + body[b].m end
    end
    return rows, worstNeed
end

function M.dyn()
    local rows, worstNeed = M.predict()
    if not rows then return end
    ctx.print(string.format("model (stiffness %d, damping %d):", STIFFNESS, DAMPING))
    ctx.print(" J  load   I_used/I_true   f(Hz)  zeta  settle  sag(deg)")
    for j = 1, ctx.NJ do
        local r = rows[j]
        ctx.print(string.format(" %d %6.0f  %6.0f/%-7.0f  %5.2f  %4.2f  %5.2fs  %+6.2f", j, r.mass, r.Iused, r.Itrue,
            r.wn / (2 * math.pi), r.zeta, r.settle, r.sag))
        ctx.LOG("DYN J%d mass=%.1f Iused=%.1f Itrue=%.1f wn=%.2f zeta=%.3f settle=%.2f sag=%.3f",
            j, r.mass, r.Iused, r.Itrue, r.wn, r.zeta, r.settle, r.sag)
    end
    ctx.print(string.format("swivel_damping for zeta>=0.8 on every joint: ~%.0f (now %d)", worstNeed, DAMPING))
    ctx.LOG("DYN need_damping=%.1f", worstNeed)
end

-- ---------- step-response measurement ----------
local function recordAll(dur, tag)
    rednet.broadcast({dur = dur, tag = tag}, ctx.P .. "rec")
end
local function collect(tag, timeout)
    local recs, n = {}, 0
    local deadline = os.clock() + timeout
    while n < 6 do
        local rem = deadline - os.clock()
        if rem <= 0 then break end
        local _, m = rednet.receive(ctx.P .. "recd", rem)
        if type(m) == "table" and m.tag == tag and m.body and not recs[m.body] then
            recs[m.body] = m
            n = n + 1
        end
    end
    return recs
end

-- physical angle series of joint j: {t (epoch ms), a (deg)}
local function series(recs, j)
    local child = recs[j]
    if not child or #child.t == 0 then return nil end
    local parent = j > 1 and recs[j - 1] or nil
    if j > 1 and (not parent or #parent.t == 0) then return nil end
    local out, pi = {}, 1
    for i = 1, #child.t do
        local qp = {1, 0, 0, 0}
        if parent then
            while pi < #parent.t and math.abs(parent.t[pi + 1] - child.t[i]) <= math.abs(parent.t[pi] - child.t[i]) do
                pi = pi + 1
            end
            qp = parent.q[pi]
        end
        out[#out + 1] = {child.t[i], physAngle(j, qp, child.q[i])}
    end
    return out
end

-- Analyse the response after the drive finished (tDone, epoch ms).
local function analyse(s, startAng, target, tDone)
    local before, after = {}, {}
    for _, p in ipairs(s) do
        if p[1] < tDone then before[#before + 1] = p else after[#after + 1] = p end
    end
    if #after < 10 then return nil end
    -- final value: mean of the last second
    local tEnd = after[#after][1]
    local sum, n = 0, 0
    for _, p in ipairs(after) do if p[1] >= tEnd - 1000 then sum, n = sum + p[2], n + 1 end end
    local final = sum / n
    local res = {final = final, err = norm180(final - target), overshoot = 0}
    -- extrema of (angle - final)
    local ext = {}
    for i = 2, #after - 1 do
        local e0, e1, e2 = after[i - 1][2] - final, after[i][2] - final, after[i + 1][2] - final
        if (e1 > e0 and e1 >= e2) or (e1 < e0 and e1 <= e2) then
            if math.abs(e1) > 0.03 then ext[#ext + 1] = {after[i][1], e1} end
        end
    end
    for _, p in ipairs(after) do res.overshoot = math.max(res.overshoot, math.abs(p[2] - final)) end
    -- period and damping from successive opposite-sign extrema
    local halves, decs = {}, {}
    for i = 2, #ext do
        if ext[i][2] * ext[i - 1][2] < 0 then
            halves[#halves + 1] = (ext[i][1] - ext[i - 1][1]) / 1000
            decs[#decs + 1] = math.log(math.abs(ext[i - 1][2]) / math.abs(ext[i][2]))
        end
    end
    if #halves >= 1 then
        local h = 0 for _, v in ipairs(halves) do h = h + v end
        local period = 2 * h / #halves
        local d = 0 for _, v in ipairs(decs) do d = d + v end
        local delta = 2 * d / #decs                       -- log decrement per full cycle
        local zeta = delta / math.sqrt(4 * math.pi * math.pi + delta * delta)
        res.freq = 1 / period
        res.zeta = zeta
        res.wn = 2 * math.pi / period / math.sqrt(math.max(1e-6, 1 - zeta * zeta))
    end
    -- settle: last time it was more than 0.1 deg from final
    res.settle = 0
    for _, p in ipairs(after) do
        if math.abs(p[2] - final) > 0.1 then res.settle = (p[1] - tDone) / 1000 end
    end
    return res
end

function M.ring(j, deg)
    deg = deg or 20
    local P = ctx.P
    ctx.sync(1)
    if not ctx.angles[j] then ctx.print("J" .. j .. " offline") return end
    local start = ctx.angles[j]
    local target = start + deg
    local plan = ctx.prof.sim(j, math.abs(deg), ctx.getMaxRpm(), ctx.getRamp())
    local recDur = plan + 6
    local tag = "ring" .. os.epoch("utc")
    recordAll(recDur, tag)
    sleep(0.5)                                         -- a little rest before the step
    local t0 = os.epoch("utc")
    local res = ctx.move({[j] = target})[j]
    if not res then ctx.print("move did not complete") return end
    local tDone = os.epoch("utc")
    ctx.print("recording the ring-down...")
    local recs = collect(tag, recDur + 8)
    local s = series(recs, j)
    if not s then ctx.print("no telemetry for J" .. j .. " (needs bodies " .. (j - 1) .. " and " .. j .. ")") return end
    -- physical angle at rest before the move = this joint's zero offset
    local sum, n = 0, 0
    for _, p in ipairs(s) do if p[1] < t0 then sum, n = sum + p[2], n + 1 end end
    local offset = n > 0 and (sum / n - start) or 0
    local physTarget = target + offset
    local a = analyse(s, start + offset, physTarget, tDone)
    if not a then ctx.print("not enough samples after the move") return end
    ctx.print(string.format("J%d step %+.1f deg at max %d RPM (drive miss %+.2f):", j, deg, ctx.getMaxRpm(), res.miss or 0))
    ctx.print(string.format("  physical error after settling  %+.3f deg  (gravity sag + drive miss)", a.err))
    ctx.print(string.format("  overshoot / ring amplitude     %.3f deg", a.overshoot))
    if a.freq then
        ctx.print(string.format("  oscillation  %.2f Hz, zeta %.2f", a.freq, a.zeta))
    else
        ctx.print("  no clear oscillation")
    end
    ctx.print(string.format("  settled within 0.1 deg after   %.2fs", a.settle))
    ctx.LOG("RING J%d deg=%.1f rpm=%d done_ms=%d err=%.3f over=%.3f freq=%s zeta=%s settle=%.2f offset=%.3f",
        j, deg, ctx.getMaxRpm(), tDone - t0, a.err, a.overshoot, tostring(a.freq), tostring(a.zeta), a.settle, offset)
    -- coupling: how much the other joints were shaken
    local shake = {}
    for k = 1, ctx.NJ do
        if k ~= j then
            local sk = series(recs, k)
            if sk then
                local lo, hi = math.huge, -math.huge
                for _, p in ipairs(sk) do lo, hi = math.min(lo, p[2]), math.max(hi, p[2]) end
                shake[#shake + 1] = string.format("J%d %.2f", k, hi - lo)
            end
        end
    end
    if #shake > 0 then
        ctx.print("  other joints shaken (deg p-p): " .. table.concat(shake, ", "))
        ctx.LOG("RING J%d shake %s", j, table.concat(shake, ","))
    end
    -- full trace to the log for offline analysis
    local parts = {}
    for _, p in ipairs(s) do parts[#parts + 1] = string.format("%d:%.3f", p[1] - t0, p[2] - offset) end
    for i = 1, #parts, 40 do
        ctx.LOG("TRACE J%d %s", j, table.concat(parts, " ", i, math.min(#parts, i + 39)))
    end
    ctx.print("returning...")
    ctx.move({[j] = start})
    return {freq = a.freq, zeta = a.zeta, err = a.err, overshoot = a.overshoot, settle = a.settle, deg = deg, shake = shake}
end

M._test = {physAngle = physAngle, analyse = analyse, series = series}   -- for offline tests
-- `bodies`: log every body's raw telemetry (pose, mass, COM, inertia) - no motion.
function M.bodies()
    local snaps = probeAll(2)
    for b = 1, 6 do
        local s = snaps[b]
        if s then
            ctx.LOG("BODY %d %s", b, textutils.serialize(s, {compact = true}))
            ctx.print(string.format("body %d mass %.0f pos %.3f %.3f %.3f", b, s.mass or 0, s.pos[1], s.pos[2], s.pos[3]))
        else
            ctx.print("body " .. b .. ": no telemetry")
        end
    end
end

return M

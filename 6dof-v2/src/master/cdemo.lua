-- cdemo: showcase demos for the clutch arm (master 89), driven from clarm.
--
--   points            touch every red marker (tool tip just short of the block)
--   trace square|circle [hover] [speed]
--                     glide the tip continuously around the lime square / blue
--                     ring with the tool pointing down, hover blocks above them
--   dance [beats]     Create mechanical-arm jukebox rave, as one smooth motion
--   ride [tip|side] [slow|normal|fast|<blocks/s>]
--                     stand on the end effector while it circles the arm
--   touch x y z       touch the top of any world block (tool down)
--   markers           the /function commands that place / clear the markers
--
-- Point-to-point moves use clarm's normal precise move. Traces and the dance
-- are trajectories: every joint gets a list of angles every DT seconds and
-- follows it with its clutch engaged (joint.lua trajFollow), so the motion is
-- continuous instead of a hop per point. Every pose of every plan is checked
-- against the voxel model, the ground, the markers and the nearby builds
-- before anything moves.
--
-- Plans take a while to compute on a CC computer, so each is saved in plans/
-- and reused; `replan` clears them (needed after changing markers or the model).
local M = {}
local C               -- context from clarm (see M.init)
local kin, ik, mk

M.DT        = 0.1     -- s between trajectory samples
M.RAMP      = 1.0     -- s to speed up / slow down (about 1.5x the arm's ring period)
M.STANDOFF  = 0.3     -- blocks between the tip and a touched block face
M.APPROACH  = 2.0     -- blocks backed off along the tool before the final approach
M.HOVER     = 1.0     -- default trace height of the tip above the marker tops
M.SPEED     = 1.5     -- default trace tip speed, blocks/s
M.PATH_DS   = 0.2     -- blocks between IK solutions along a traced path
M.MAX_JSPEED = 200    -- deg/s any joint may be asked for in a trajectory
M.PLAN_DIR  = "plans"
M.PLAN_VER  = 5     -- 5: ferry trips/entries may pull in toward the arm (stations at the reach edge)
M.DWELL     = 0.3   -- s to pause at each touched point (no GPS check)

-- Fingerprint of what plans depend on (markers + arm model): a plan made for
-- other markers or another build is never trusted, it's re-planned.
local function signature()
    if not (mk and mk.all) then return "none" end
    local all, h = mk.all(), 0
    for _, b in ipairs(all) do h = (h * 31 + b[1] * 7 + b[2] * 13 + b[3] * 17) % 1000000007 end
    -- the arm's geometry too (joint positions, the tool tip), so a rebuilt arm replans
    for _, j in ipairs(kin.model.joints) do
        h = (h * 31 + math.floor(j.pivot[1] * 8) * 3 + math.floor(j.pivot[2] * 8) * 5 + math.floor(j.pivot[3] * 8) * 11) % 1000000007
    end
    local t = kin.model.tool or {}
    h = (h * 31 + math.floor((t.tip or 0) * 1000)) % 1000000007
    return string.format("%d_%d_%d", #all, #kin.model.blocks, h)
end

function M.init(ctx)
    C = ctx
    kin, ik, mk = ctx.kin, ctx.ik, ctx.markers
    M.SIG = signature()
end
-- obstacles changed (e.g. platforms turned off): saved plans made with the old set are replanned
function M.resign() M.SIG = signature() end

-- ---- screen: status line, progress bar and short messages (ui.lua via clarm) ----
local function task(t) if C.ui then C.ui.task(t) else C.print(t) end end
local function steps(i, n) if C.ui then C.ui.steps(i, n) end end
local function say(t) if C.say then C.say(t) else C.print(t) end end
local function good(t) if C.good then C.good(t) else C.print(t) end end
local function warn(t) if C.warn then C.warn(t) else C.print(t) end end
local function err(t) if C.err then C.err(t) else C.print(t) end end

local function yield()
    if os and os.queueEvent and os.pullEvent then os.queueEvent("cdemo_yield") os.pullEvent("cdemo_yield") end
end
M.yield = yield

-- ---------- small helpers ----------
local function v3(x, y, z) return {x, y, z} end
local function add(a, b) return {a[1] + b[1], a[2] + b[2], a[3] + b[3]} end
local function sub(a, b) return {a[1] - b[1], a[2] - b[2], a[3] - b[3]} end
local function mul(a, s) return {a[1] * s, a[2] * s, a[3] * s} end
local function len(a) return math.sqrt(a[1] * a[1] + a[2] * a[2] + a[3] * a[3]) end
local function unit(a) local l = len(a) return {a[1] / l, a[2] / l, a[3] / l} end
local DOWN = v3(0, -1, 0)
local AXIS = {-272.5, 1808.5}      -- J1 axis, world x / z

local function copy(q) return {q[1], q[2], q[3], q[4], q[5], q[6]} end
local HOME = {0, 0, 0, 0, 0, 0}

-- Roll J6 so the end-effector cube sits square to the world's blocks, choosing
-- the aligned roll nearest `near` (the previous pose's J6), so J6 never jumps.
local function squareUp(q, near)
    q[6] = ik.alignRoll(q, near or q[6] or 0)
    return q
end
M.squareUp = squareUp

-- bring free joints (J1, J4, J6) next to `prev` so a chain of solutions has no 360 jumps
local function unwrapNear(q, prev)
    for _, i in ipairs({1, 4, 6}) do
        while q[i] - prev[i] > 180 do q[i] = q[i] - 360 end
        while q[i] - prev[i] < -180 do q[i] = q[i] + 360 end
    end
    return q
end

-- ---------- plan cache (plain Lua tables in plans/<key>.lua) ----------
local function ser(v)
    local t = type(v)
    if t == "number" then
        if v == math.floor(v) and math.abs(v) < 1e9 then return string.format("%d", v) end
        return string.format("%.5f", v)
    elseif t == "string" then return string.format("%q", v)
    elseif t == "boolean" then return tostring(v)
    elseif t == "table" then
        local parts, n = {}, #v
        for i = 1, n do parts[#parts + 1] = ser(v[i]) end
        for k, x in pairs(v) do
            if not (type(k) == "number" and k >= 1 and k <= n and k == math.floor(k)) then
                parts[#parts + 1] = "[" .. ser(k) .. "]=" .. ser(x)
            end
        end
        return "{" .. table.concat(parts, ",") .. "}"
    end
    return "nil"
end
M.ser = ser

local function planPath(key) return M.PLAN_DIR .. "/" .. key .. ".lua" end
local function loadPlan(key)
    local p = planPath(key)
    if not fs.exists(p) then return nil end
    local f = fs.open(p, "r")
    local txt = f.readAll()
    f.close()
    local fn = load("return " .. txt)
    local ok, plan = pcall(fn)
    if ok and type(plan) == "table" and plan.ver == M.PLAN_VER and plan.sig == M.SIG then return plan end
    return nil
end
local function savePlan(key, plan)
    plan.ver, plan.sig = M.PLAN_VER, M.SIG
    if not fs.exists(M.PLAN_DIR) then fs.makeDir(M.PLAN_DIR) end
    local f = fs.open(planPath(key), "w")
    f.write(ser(plan))
    f.close()
end
local function cached(key, build)
    local plan = loadPlan(key)
    if plan then return plan end
    task("Planning " .. key .. " (first time only, then saved)...")
    local why
    plan, why = build()
    if plan then savePlan(key, plan) end
    return plan, why
end
function M.replan()
    if fs.exists(M.PLAN_DIR) then fs.delete(M.PLAN_DIR) end
    say("Saved plans cleared; each demo replans on its next run.")
end

-- ---------- time scaling ----------
-- Smooth speed profile over a distance L at cruise V with ramps of R seconds
-- (cosine-shaped acceleration, so speed AND acceleration start and end at 0
-- smoothly). Returns total time and s(t).
local function profile(L, V, R)
    if L <= 0 then return 0, function() return 0 end end
    if L < V * R then V = L / R end         -- too short to reach V: lower it, keep the ramp length
    local dRamp = V * R / 2                 -- distance covered by one ramp
    local Tc = (L - 2 * dRamp) / V
    local T = 2 * R + Tc
    local function s(t)
        if t <= 0 then return 0 end
        if t >= T then return L end
        if t < R then                       -- v = V(1-cos(pi t/R))/2
            return V / 2 * (t - R / math.pi * math.sin(math.pi * t / R))
        elseif t < R + Tc then
            return dRamp + V * (t - R)
        else
            local u = T - t
            return L - V / 2 * (u - R / math.pi * math.sin(math.pi * u / R))
        end
    end
    return T, s
end
M.profile = profile

-- Sample a chain of joint poses (with cumulative distances `dist`) along a leg
-- of length L, at speed V: returns poses every DT.
local function timeLeg(poses, dist, V, out, ramp)
    local L = dist[#dist]
    local T, s = profile(L, V, ramp or M.RAMP)
    local n = math.max(1, math.ceil(T / M.DT))
    local k = 1
    for i = (#out == 0 and 0 or 1), n do
        local d = s(math.min(T, i * M.DT))
        while k < #dist - 1 and dist[k + 1] < d do k = k + 1 end
        local span = dist[k + 1] - dist[k]
        local f = span > 0 and (d - dist[k]) / span or 0
        if f < 0 then f = 0 elseif f > 1 then f = 1 end
        local a, b = poses[k], poses[k + 1] or poses[k]
        local q = {}
        for j = 1, 6 do q[j] = a[j] + (b[j] - a[j]) * f end
        out[#out + 1] = q
    end
    return out
end
M.timeLeg = timeLeg

-- Check every sample of a trajectory: pose clear, joint speeds sane.
local function checkTraj(qs)
    for i, q in ipairs(qs) do
        if i % 10 == 0 then yield() end
        local bad = kin.poseProblem(q)
        if bad then return string.format("sample %d (t=%.1fs): %s", i, (i - 1) * M.DT, bad) end
        if i > 1 then
            for j = 1, 6 do
                local v = math.abs(q[j] - qs[i - 1][j]) / M.DT
                if v > M.MAX_JSPEED then return string.format("J%d needs %.0f deg/s at t=%.1fs", j, v, (i - 1) * M.DT) end
            end
        end
    end
    return nil
end
M.checkTraj = checkTraj

-- ---------- pre-checked legs ----------
-- A leg list is the poses to move through, each with its pose and the path from
-- the previous one checked at plan time against the same model and markers, so
-- at run time they're sent without the slow re-check.
-- Shortest clear route from `from` to `to` through any of the waypoints `vias`
-- (e.g. the previous point's approach, home, this point's approach): a tiny
-- breadth-first search where two poses are linked if the straight joint-space
-- path between them is clear. Returns the poses after `from`, or nil.
local function planLegs(from, to, vias)
    if kin.poseProblem(to) then return nil end
    local nodes = {to}
    for _, v in ipairs(vias or {}) do
        if v and not kin.poseProblem(v) then nodes[#nodes + 1] = v end
    end
    -- generic detours: turn J1 first with the arm upright, then lower it halfway
    -- (gets round platforms and markers that the direct swing would clip)
    local ends = {to, from}
    for _, v in ipairs(vias or {}) do if v then ends[#ends + 1] = v end end
    for _, e in ipairs(ends) do
        for _, v in ipairs({{e[1], 0, 0, 0, 0, e[6]}, {e[1], e[2] / 2, e[3] / 2, e[4], e[5] / 2, e[6]}}) do
            if not kin.poseProblem(v) then nodes[#nodes + 1] = v end
        end
    end
    local prevOf, frontier, seen = {}, {0}, {[0] = true}     -- node 0 = from
    local function pose(i) return i == 0 and from or nodes[i] end
    while #frontier > 0 do
        local nextF = {}
        for _, a in ipairs(frontier) do
            for b = 1, #nodes do
                if not seen[b] and not kin.pathProblem(pose(a), nodes[b]) then
                    seen[b], prevOf[b] = true, a
                    if b == 1 then                              -- reached the target: walk back
                        local route, k = {}, 1
                        while k ~= 0 do table.insert(route, 1, nodes[k]) k = prevOf[k] end
                        return route
                    end
                    nextF[#nextF + 1] = b
                end
            end
            yield()
        end
        frontier = nextF
    end
    return nil
end
M.planLegs = planLegs

-- A safe way home from anywhere: straight if that's clear, otherwise via poses
-- that tuck the arm first (wrist straight, arm upright, halfway, base turned).
function M.planHome(from)
    local q = from
    local vias = {
        {q[1], q[2], q[3], 0, 0, q[6]},
        {q[1], 0, 0, q[4], q[5], q[6]},
        {q[1], q[2] / 2, q[3] / 2, q[4], q[5] / 2, q[6]},
        {q[1], q[2] / 2, q[3] / 2, q[4] / 2, q[5] / 2, q[6] / 2},
        {q[1], q[2], q[3] / 2, q[4], q[5], q[6]},
        {q[1], q[2] / 2, q[3], q[4], q[5], q[6]},
        {q[1], q[2], q[3], q[4], 0, q[6]},
        {0, q[2], q[3], q[4], q[5], q[6]},
    }
    return planLegs(from, HOME, vias)
end

-- ---------- traced paths (tool down) ----------
-- legs = list of tip polylines (world coords, already densified)
local function solvePath(legs, ref)
    local prev = ref
    local solved = {}
    for li, pts in ipairs(legs) do
        local poses, dist = {}, {0}
        for i, p in ipairs(pts) do
            if i % 5 == 0 then yield() end
            local q = ik.solve(p, DOWN, {ref = prev, fast = true})
            if q then unwrapNear(q, prev) end
            if not q or ik.jointDist(prev, q) > 15 then
                -- lost the branch: full search, but it must stay close to the previous pose
                local q2, why = ik.solve(p, DOWN, {ref = prev})
                if q2 then unwrapNear(q2, prev) end
                if not q2 or (i > 1 or li > 1) and ik.jointDist(prev, q2) > 15 then
                    return nil, string.format("no smooth solution at %.1f %.1f %.1f (%s)", p[1], p[2], p[3], why or "jump")
                end
                q = q2
            end
            squareUp(q, prev[6])
            poses[#poses + 1] = q
            if i > 1 then dist[#dist + 1] = dist[#dist] + len(sub(p, pts[i - 1])) end
            prev = q
        end
        solved[li] = {poses = poses, dist = dist}
    end
    return solved
end

local function densify(a, b)
    local n = math.max(1, math.ceil(len(sub(b, a)) / M.PATH_DS))
    local out = {}
    for i = 0, n do out[#out + 1] = add(a, mul(sub(b, a), i / n)) end
    return out
end

local function shapeLegs(shape, hover)
    if shape == "square" then
        local s = mk.square
        local y = s.y + 1 + hover
        local cx, cz, h = s.cx, s.cz, s.half
        local c = {v3(cx - h, y, cz - h), v3(cx + h, y, cz - h), v3(cx + h, y, cz + h), v3(cx - h, y, cz + h)}
        return {densify(c[1], c[2]), densify(c[2], c[3]), densify(c[3], c[4]), densify(c[4], c[1])}
    elseif shape == "circle" then
        local c = mk.circle
        local y = c.y + 1 + hover
        local cx, cz, r = c.cx, c.cz, c.r
        local n = math.max(24, math.ceil(2 * math.pi * r / M.PATH_DS))
        local pts = {}
        for i = 0, n do
            local a = 2 * math.pi * i / n
            pts[#pts + 1] = v3(cx + r * math.cos(a), y, cz + r * math.sin(a))
        end
        return {pts}
    end
    return nil
end

local function planTrace(shape, hover, speed)
    local legs = shapeLegs(shape, hover)
    if not legs then return nil, "unknown shape" end
    -- the start pose: best full-search solution near home
    local start = legs[1][1]
    local q0, why = ik.solve(start, DOWN, {ref = HOME})
    if not q0 then return nil, "start not reachable: " .. tostring(why) end
    squareUp(q0, 0)
    local solved, why2 = solvePath(legs, q0)
    if not solved then return nil, why2 end
    local qs, tips = {}, {}
    for li, leg in ipairs(solved) do
        timeLeg(leg.poses, leg.dist, speed, qs)
        if li < #solved then                    -- brief pause at each corner
            for _ = 1, 2 do qs[#qs + 1] = copy(qs[#qs]) end
        end
    end
    local bad = checkTraj(qs)
    if bad then return nil, bad end
    for i, q in ipairs(qs) do
        if i % 20 == 0 then yield() end
        tips[i] = ik.tipWorld(q)
    end
    -- lift-off point above the start / end (tip APPROACH higher)
    local above = add(start, v3(0, M.APPROACH, 0))
    local qa = ik.solve(above, DOWN, {ref = q0})
    if not qa then return nil, "can't reach above the start" end
    squareUp(qa, q0[6])
    local last = qs[#qs]
    local endTip = tips[#tips]
    local qe = ik.solve(add(endTip, v3(0, M.APPROACH, 0)), DOWN, {ref = last})
    if not qe then return nil, "can't lift off at the end" end
    unwrapNear(qe, last)
    squareUp(qe, last[6])
    return {shape = shape, hover = hover, speed = speed, dt = M.DT, qs = qs, tips = tips,
            above = qa, lift = qe, dur = (#qs - 1) * M.DT,
            entry = planLegs(HOME, qs[1], {qa}) or false, exit = planLegs(qs[#qs], HOME, {qe}) or false}
end

-- ---------- reporting ----------
-- How far the real tip was from the planned path: rebuild the tip from the
-- angles each joint actually had at every sample (it reports them back).
local function tipDeviation(plan, results)
    local maxD, sum, n = 0, 0, 0
    for i, q in ipairs(plan.qs) do
        local qa = copy(q)
        for j = 1, 6 do
            local r = results[j]
            if r and type(r.act) == "table" and r.act[i] then qa[j] = r.act[i] end
        end
        local d = len(sub(ik.tipWorld(qa), plan.tips[i]))
        maxD = math.max(maxD, d)
        sum, n = sum + d * d, n + 1
        if i % 20 == 0 then yield() end
    end
    return maxD, n > 0 and math.sqrt(sum / n) or 0
end

local function report(results)
    local ok, worst, wj = true, 0, nil
    for j = 1, 6 do
        local r = results[j]
        if r then
            C.print(string.format("  J%d  tracking max %.2f  rms %.2f deg   landed %+.2f  [%s]", j,
                r.max_err or 0, r.rms or 0, r.miss or 0, tostring(r.why)))
            if r.why ~= "ok" then ok = false end
            if (r.max_err or 0) >= worst then worst, wj = r.max_err or 0, j end
        end
    end
    if ok and wj then say(string.format("Tracking: worst %.2f deg (J%d)", worst, wj)) end
    return ok
end

-- ---------- markers ----------
function M.markers()
    say("Marker blocks (datapack clarmpoints, /reload once):")
    say("  /function clarm:points   red points (" .. #mk.points .. ")")
    say("  /function clarm:shapes   square + ring")
    say("  /function clarm:clear    remove them all")
    say("  /function clarm:clear_previous   old layout")
    C.print(string.format("  square centre %.1f %d %.1f (half %.1f), ring centre %.1f %d %.1f (r %.1f)",
        mk.square.cx, mk.square.y, mk.square.cz, mk.square.half, mk.circle.cx, mk.circle.y, mk.circle.cz, mk.circle.r))
end

-- ---------- touch a block ----------
-- Approach candidates for block (x, y, z): tool straight down onto the top,
-- then from the sides (the side facing the arm first), then 45 deg down.
local function touchCandidates(b)
    local c = v3(b[1] + 0.5, b[2] + 0.5, b[3] + 0.5)
    local out = {}
    out[#out + 1] = {name = "from above", dir = DOWN, tip = add(c, v3(0, 0.5 + M.STANDOFF, 0))}
    local hx, hz = c[1] - AXIS[1], c[3] - AXIS[2]
    local sides = {v3(1, 0, 0), v3(-1, 0, 0), v3(0, 0, 1), v3(0, 0, -1)}
    table.sort(sides, function(a, bb) return a[1] * hx + a[3] * hz > bb[1] * hx + bb[3] * hz end)
    for _, d in ipairs(sides) do
        out[#out + 1] = {name = "from the side", dir = d, tip = sub(c, mul(d, 0.5 + M.STANDOFF))}
    end
    local h = len(v3(hx, 0, hz))
    if h > 0 then
        local d = unit(v3(hx / h, -1, hz / h))
        out[#out + 1] = {name = "45 deg down", dir = d, tip = add(c, v3(0, 0.5 + M.STANDOFF + 0.4, 0))}
    end
    return out
end

-- Plan touching block b: {pre, touch, how} with the approach path checked.
local function planTouch(b)
    for _, cand in ipairs(touchCandidates(b)) do
        local pre = sub(cand.tip, mul(cand.dir, M.APPROACH))
        local qp = ik.solve(pre, cand.dir, {ref = HOME})
        if qp then
            squareUp(qp, 0)
            local qt = ik.solve(cand.tip, cand.dir, {ref = qp, fast = true})
            if qt and ik.jointDist(qp, qt) < 40 then
                unwrapNear(qt, qp)
                squareUp(qt, qp[6])
                if not (kin.poseProblem(qp) or kin.poseProblem(qt) or kin.pathProblem(qp, qt)) then
                    return {pre = qp, touch = qt, how = cand.name, tip = cand.tip}
                end
            end
        end
        yield()
    end
    return nil
end
M.planTouch = planTouch

local function at(q, checked) return C.move(q, checked and {checked = true} or nil) end
local function poseOf(q) local t = {} for j = 1, 6 do t[j] = ik.norm180(q[j]) end return t end

-- go from wherever we are to q, through home if the direct path isn't clear
local function goTo(q)
    C.sync(1)
    local cur = {}
    for j = 1, 6 do cur[j] = C.angles[j] or 0 end
    local tgt = poseOf(q)
    if kin.pathProblem(cur, tgt) then
        local r = at(HOME)
        if not C.isPowered() or not r or next(r) == nil then return false end
    end
    local r = at(tgt)
    return C.isPowered() and r ~= nil and next(r) ~= nil
end

-- Plans start from home: get there first (a normal, checked move) unless we're already there.
local function startFromHome()
    C.sync(1)
    for j = 1, 6 do
        if math.abs(ik.norm180(C.angles[j] or 0)) > 0.5 then
            at(HOME)
            break
        end
    end
    return C.isPowered()
end

-- run a pre-checked leg list
local function runLegs(legs)
    for _, q in ipairs(legs) do
        local r = at(poseOf(q), true)
        if not C.isPowered() or not r or next(r) == nil then return false end
    end
    return true
end

local function planPoints()
    -- One pass home -> p1 -> p2 -> ... -> home. Each point is reached straight
    -- from the previous one when that path is clear, otherwise via its approach
    -- pose (or from home). Every leg is checked here, so it runs unchecked later.
    local touches, legs = {}, {}
    local cur, lastPre = HOME, nil
    for i, p in ipairs(mk.points) do
        local t = planTouch(p)
        local l = t and planLegs(cur, t.touch, {t.pre, lastPre, HOME}) or nil
        touches[i], legs[i] = (t and l) and t or false, l or false
        if t and l then cur, lastPre = t.touch, t.pre end
        yield()
    end
    local back = planLegs(cur, HOME, {lastPre})
    return {touches = touches, legs = legs, back = back or false}
end

function M.points(check)
    local plan = cached("points", function() return planPoints() end)
    if not startFromHome() then return end
    local n, errs = 0, {}
    for i, p in ipairs(mk.points) do
        local t, legs = plan.touches[i], plan.legs[i]
        local label = string.format("point %d (%d %d %d, %s)", i, p[1], p[2], p[3], p[4])
        steps(i - 1, #mk.points)
        if not t then
            warn(string.format("Point %d can't be reached without hitting something - skipped", i))
        else
            task(string.format("Points %d/%d: %s", i, #mk.points, p[4]))
            C.print(string.format(">> %s: %s%s", label, t.how, #legs > 1 and " (via its approach)" or ""))
            if not runLegs(legs) then err("Points stopped") return end
            n = n + 1
            if check then
                local e = C.eeOnline() and C.where() or nil
                if e and e.err then errs[#errs + 1] = e.err end
            else
                sleep(M.DWELL)
            end
        end
    end
    steps(#mk.points, #mk.points)
    task("Points: back home")
    if plan.back then runLegs(plan.back) else at(HOME) end
    local worst, sum = 0, 0
    for _, e in ipairs(errs) do worst, sum = math.max(worst, e), sum + e end
    good(string.format("Points: %d of %d touched%s", n, #mk.points,
        #errs > 0 and string.format(", EE vs model mean %.3f worst %.3f blocks", sum / #errs, worst) or ""))
    C.LOG("CDEMO points n=%d worst=%.3f", n, worst)
end

function M.touch(x, y, z)
    local t = planTouch({x, y, z})
    if not t then err("Can't touch that block without hitting something (or it's out of reach)") return end
    task(string.format("Touching block %d %d %d (%s)", x, y, z, t.how))
    if not goTo(t.pre) then return end
    at(poseOf(t.touch))
    if not C.isPowered() then return end
    sleep(M.DWELL)
    good("Touched")
    task("Going home")
    at(poseOf(t.pre))
    at(HOME)
end

-- ---------- trace ----------
function M.trace(shape, hover, speed, check)
    hover = hover or M.HOVER
    speed = speed or M.SPEED
    if hover < 0.25 then err("hover must be at least 0.25 blocks") return end
    local key = string.format("trace_%s_h%.2f_v%.2f", shape, hover, speed)
    local plan, why = cached(key, function() return planTrace(shape, hover, speed) end)
    if not plan then err("Can't trace the " .. tostring(shape) .. ": " .. tostring(why)) return end
    task(string.format("Trace %s: moving to the start", shape))
    C.print(string.format(">> trace %s: tip %.2f above the markers at %.1f blocks/s, %.1fs, %d samples",
        shape, hover, speed, plan.dur, #plan.qs))
    if not startFromHome() then return end
    if plan.entry then
        if not runLegs(plan.entry) then return end
    else
        if not goTo(plan.above) then return end
        at(poseOf(plan.qs[1]))
    end
    if not C.isPowered() then return end
    task(string.format("Trace %s: %.1f blocks/s, %.1f above", shape, speed, hover))
    local results = C.runTraj(plan.qs, plan.dt, {checked = true})
    if not results then return end
    local ok = report(results)
    local maxD, rmsD = tipDeviation(plan, results)
    C.print(string.format("  tip vs planned path: max %.3f  rms %.3f blocks  (from the joints' own angles)", maxD, rmsD))
    if ok then good(string.format("Trace %s done: tip within %.2f blocks", shape, maxD)) end
    C.LOG("CDEMO trace %s hover=%.2f speed=%.2f dur=%.1f dev_max=%.3f dev_rms=%.3f ok=%s", shape, hover, speed,
        plan.dur, maxD, rmsD, tostring(ok))
    if not C.isPowered() then return end
    if check then
        local e = C.eeOnline() and C.where() or nil
        if e then C.LOG("CDEMO trace_end ee_err=%.3f", e.err or -1) end
    end
    task(string.format("Trace %s: back home", shape))
    if plan.exit then runLegs(plan.exit) else at(poseOf(plan.lift)) at(HOME) end
end

-- ---------- ride: stand on the end effector and get whisked around ----------
-- One face of the end-effector cube stays pointing straight up the whole way,
-- so a player can stand on it:
--   tip  - the tool points straight up; you stand on the end (the modem plate)
--   side - the tool lies level, pointing out from J1, and J6 rolls the cube so
--          one side face is on top
-- The track: board (tip on the east side, side mode a quarter turn round on the
-- south side), circle the arm twice while swooping in
-- and out (twice a lap) and up and down (three times a lap), then glide back
-- to the boarding pose. Every pose is checked with a rider-sized body (0.6 x
-- 1.8 blocks) standing on the face, against the arm, the ground and markers.
M.RIDE_SPEED = 1.2           -- blocks/s when no speed is given (remote runs)
-- Speed range. The top ends come from simulating the ride against the joint
-- response fitted from real recordings (1-tick delay, ~2-tick loop) - a model
-- that reproduced the real failures - keeping the worst tracking error near
-- 2.6 deg, well under the 4 deg abort. The side ride swings the arm harder.
M.RIDE_MIN, M.RIDE_MAX = 0.3, {tip = 8.0, side = 7.0}
M.RIDE_RAMP  = 2.0           -- s to speed up / slow down (gentle on the rider)
M.RIDE_WAIT  = 10            -- s to climb on before it starts
M.RIDE_SIDE_FACE = {1, 0, 0} -- the cube face you stand on in side mode (EE body frame)
local UP = v3(0, 1, 0)
local RIDE = {
    -- the whole track stays in the band where the face can be held level without
    -- the elbow having to flip (boarding lower forced a flip on the climb)
    -- start: where you board, degrees round from east (90 = south), so the two
    -- rides board at different spots a quarter turn apart
    -- long revolute arm (tool +3): tip ride raised 6 - y70-75 tracks flip somewhere on every start angle
    tip  = {start = 0,  board = {r = 9, y = 76}, r0 = 8.5, rA = 2.0, y0 = 78, yA = 2.0},
    side = {start = 90, board = {r = 10, y = 70}, r0 = 9.0, rA = 2.5, y0 = 72, yA = 2.0},
}

-- rider body as extra blocks on the EE body (schematic frame), size 0.6
local function riderBlocks(mode)
    local c, d = ik.TOOL_C, ik.TOOL_D
    local n, base
    if mode == "tip" then n, base = d, ik.TIP else n, base = M.RIDE_SIDE_FACE, 0.5 end
    local out = {}
    for _, h in ipairs({0.45, 1.35}) do
        out[#out + 1] = {c[1] + n[1] * (base + h), c[2] + n[2] * (base + h), c[3] + n[3] * (base + h), 6, 0.6}
    end
    return out
end
local function withRider(mode, fn)
    local blocks = kin.model.blocks
    local n0 = #blocks
    for _, b in ipairs(riderBlocks(mode)) do blocks[#blocks + 1] = b end
    local ok, a, b = pcall(fn)
    for i = #blocks, n0 + 1, -1 do blocks[i] = nil end
    if not ok then error(a, 0) end
    return a, b
end

local function smooth(x) if x <= 0 then return 0 elseif x >= 1 then return 1 end return x * x * (3 - 2 * x) end

-- the track: world points for the face, and the tool direction at each
local function ridePath(mode, theta0)
    local P = RIDE[mode]
    local turns, blend = 4 * math.pi, 0.6 * math.pi
    local out = {}
    local n = math.ceil(turns * P.r0 / M.PATH_DS)
    for i = 0, n do
        local th = turns * i / n
        local w = smooth(th / blend) * smooth((turns - th) / blend)
        local r = P.board.r + (P.r0 + P.rA * math.sin(2 * th) - P.board.r) * w
        local y = P.board.y + (P.y0 + P.yA * math.sin(3 * th) - P.board.y) * w
        local a = math.rad(theta0) + th
        local ux, uz = math.cos(a), math.sin(a)
        local face = v3(AXIS[1] + r * ux, y, AXIS[2] + r * uz)
        local tip, dir
        if mode == "tip" then tip, dir = face, UP
        else tip, dir = sub(face, v3(0, 0.5, 0)), v3(ux, 0, uz) end   -- level tool, face top 0.5 above the tip centre
        out[#out + 1] = {tip = tip, dir = dir, face = face}
    end
    return out
end

local function rideRoll(mode, q, near)
    if mode == "tip" then q[6] = ik.alignRoll(q, near)        -- tool up: keep the cube's sides on the grid
    else q[6] = ik.rollFaceTo(q, M.RIDE_SIDE_FACE, UP, near) end
    return q
end

-- The track's poses are planned once per mode (with the rider on board) and
-- saved; the speed only changes the timing, so any speed in range starts at once.
local function planRidePath(mode)
    local lastWhy
    for _, offset in ipairs({0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180}) do
        local theta0 = RIDE[mode].start + offset
        local pts = ridePath(mode, theta0)
        local poses, dist, prev = {}, {0}, nil
        local bad
        for i, p in ipairs(pts) do
            if i % 5 == 0 then yield() end
            local q = prev and ik.solve(p.tip, p.dir, {ref = prev, fast = true})
            if q then unwrapNear(q, prev) end
            if not q or ik.jointDist(prev, q) > 15 then
                q = ik.solve(p.tip, p.dir, {ref = prev or HOME})
                if q and prev then unwrapNear(q, prev) end
                if not q or (prev and ik.jointDist(prev, q) > 15) then
                    bad = string.format("no smooth pose at %.1f %.1f %.1f", p.face[1], p.face[2], p.face[3])
                    break
                end
            end
            rideRoll(mode, q, prev and prev[6] or 0)
            poses[#poses + 1] = q
            if i > 1 then dist[#dist + 1] = dist[#dist] + len(sub(p.face, pts[i - 1].face)) end
            prev = q
        end
        if not bad then
            bad = withRider(mode, function()
                for i, q in ipairs(poses) do
                    if i % 10 == 0 then yield() end
                    local w = kin.poseProblem(q)
                    if w then return string.format("pose %d: %s", i, w) end
                end
                return nil
            end)
        end
        if not bad then
            return {mode = mode, poses = poses, dist = dist, theta0 = theta0, length = dist[#dist],
                    board = pts[1].face, entry = planLegs(HOME, poses[1], {}) or false}
        end
        lastWhy = string.format("start %d deg: %s", theta0, bad)
        C.print("  " .. lastWhy .. " - trying the track rotated")
        task("Planning the ride: trying the track rotated...")
    end
    return nil, lastWhy
end
M.planRidePath = planRidePath
M.withRider = withRider

function M.rideRange(mode)
    mode = (mode == "side" or mode == "face") and "side" or "tip"
    return M.RIDE_MIN, M.RIDE_MAX[mode]
end

-- the timed trajectory for a speed (used by the ride and by the tests)
function M.rideTraj(path, speed)
    local qs = {}
    timeLeg(path.poses, path.dist, speed, qs, M.RIDE_RAMP)
    for i = 2, #qs do
        for j = 1, 6 do
            if math.abs(qs[i][j] - qs[i - 1][j]) / M.DT > M.MAX_JSPEED then
                return nil, string.format("J%d would need more than %d deg/s", j, M.MAX_JSPEED)
            end
        end
    end
    return qs
end

function M.ride(mode, speed)
    mode = (mode == "side" or mode == "face") and "side" or "tip"
    local lo, hi = M.rideRange(mode)
    speed = tonumber(speed) or M.RIDE_SPEED
    if speed < lo or speed > hi then
        err(string.format("Ride %s: speed must be %.1f - %.1f blocks/s (faster falls behind its path)", mode, lo, hi))
        return
    end
    local path, why = cached("ridepath_" .. mode, function() return planRidePath(mode) end)
    if not path then err("Can't plan the ride: " .. tostring(why)) return end
    local qs, why2 = M.rideTraj(path, speed)
    if not qs then err("Can't ride that fast: " .. tostring(why2)) return end
    local dur = (#qs - 1) * M.DT
    local b = path.board
    C.print(string.format(">> ride (%s face up) at %.1f blocks/s: %.0f blocks of track, %.0fs", mode, speed, path.length, dur))
    say(string.format("Ride (%s) at %.1f blocks/s: %.0f blocks of track, %.0fs", mode == "tip" and "standing on the top" or "standing on a side", speed, path.length, dur))
    say(string.format("Board at %.1f %.1f %.1f, on the %s", b[1], b[2], b[3],
        mode == "tip" and "top of the end computer (where its modem is)" or "side of the end computer facing up"))
    task("Ride: moving to the boarding spot")
    if not startFromHome() then return end
    if path.entry then
        if not runLegs(path.entry) then return end
    elseif not goTo(path.poses[1]) then return end
    for left = M.RIDE_WAIT, 1, -1 do
        task(string.format("Ride: climb on - starting in %ds", left))
        steps(M.RIDE_WAIT - left, M.RIDE_WAIT)
        sleep(1)
        if not C.isPowered() then warn("Ride cancelled (power off)") return end
    end
    task(string.format("Ride: hold on! %.1f blocks/s", speed))
    local results = C.runTraj(qs, M.DT, {checked = true})
    if results then report(results) end
    if C.isPowered() then
        good("Ride over - step off. The arm holds here; type home once you're clear.")
    end
    C.LOG("CDEMO ride %s speed=%.2f dur=%.1f", mode, speed, dur)
end

-- ---------- ferry: a bridge between coloured platforms ----------
-- Stand on the end computer (a side face up, as in `ride face`), right-click
-- it, type a station's name: after a second the arm carries you there and
-- waits for the next one. Runs until Q on the master.
--
-- Station = the end computer's cube cell next to its platform (markers.lua):
-- the tool lies level along a world axis (d), one side of the cube faces up,
-- and the platform (pad) is on another side (l), its top flush with the
-- cube's top. The cube sits FERRY_GAP away from the pad so they never touch.
-- A trip lifts straight up, swings round the arm in a smooth arc while the
-- tool turns between the two stations' directions, and sets down straight.
M.FERRY_SPEED = 2.5          -- blocks/s when none is given
M.FERRY_MIN, M.FERRY_MAX = 0.5, 6.0
M.FERRY_GAP = 0.15           -- blocks of air between the cube and its platform
M.FERRY_LIFT = 0.15          -- share of a trip spent going straight up / down at each end

local function stationGeom(st)
    local c = v3(st.x + 0.5 - st.lx * M.FERRY_GAP, st.y + 0.5, st.z + 0.5 - st.lz * M.FERRY_GAP)
    local d = v3(st.dx, 0, st.dz)
    return c, d
end

-- the arm's pose at a station, with the rider on board
local function stationPose(st, ref)
    local c, d = stationGeom(st)
    local q = ik.solve(add(c, mul(d, ik.TIP)), d, {ref = ref or HOME})
    if not q then return nil, "out of reach" end
    rideRoll("side", q, ref and ref[6] or 0)
    local bad = withRider("side", function() return kin.poseProblem(q) end)
    if bad then return nil, bad end
    return q
end
M.stationPose = stationPose

local function polar(p) local dx, dz = p[1] - AXIS[1], p[3] - AXIS[2] return math.sqrt(dx * dx + dz * dz), math.atan2(dz, dx) end
local function wrapPi(a) return (a + math.pi) % (2 * math.pi) - math.pi end

-- cube-centre points and tool directions for a trip A -> B
local function ferryPoints(A, B, bump, longWay, pull, early)
    local cA, dA = stationGeom(A)
    local cB, dB = stationGeom(B)
    local rA, aA = polar(cA)
    local rB, aB = polar(cB)
    local da = wrapPi(aB - aA)
    if longWay then da = da - (da >= 0 and 2 * math.pi or -2 * math.pi) end
    local oA = wrapPi(math.atan2(dA[3], dA[1]) - aA)          -- tool yaw relative to radial
    local oB = wrapPi(math.atan2(dB[3], dB[1]) - aB)
    local approxLen = math.abs(da) * (rA + rB) / 2 + math.abs(cB[2] - cA[2]) + 2 * bump
    local n = math.max(20, math.ceil(approxLen / M.PATH_DS))
    local out = {}
    for i = 0, n do
        local s = i / n
        local w = smooth((s - M.FERRY_LIFT) / (1 - 2 * M.FERRY_LIFT))   -- sideways only after the lift
        -- swing in toward the arm mid-trip; `early` starts pulling in while still lifting
        -- (stations at the edge of the reach can't be lifted straight up)
        local r = rA + (rB - rA) * w - (pull or 0) * math.sin(math.pi * (early and s or w))
        local a = aA + da * w
        local y = cA[2] + (cB[2] - cA[2]) * w + bump * math.sin(math.pi * s)
        local yaw = a + oA + (oB - oA) * w
        local dir = v3(math.cos(yaw), 0, math.sin(yaw))
        local c = v3(AXIS[1] + r * math.cos(a), y, AXIS[2] + r * math.sin(a))
        if i == 0 then c, dir = cA, dA elseif i == n then c, dir = cB, dB end
        out[#out + 1] = {tip = add(c, mul(dir, ik.TIP)), dir = dir, face = add(c, v3(0, 0.5, 0))}
    end
    return out
end

-- Plan one trip: poses + distances (re-timed per speed at run time), rider checked.
M.legWhys = {}
-- every joint within tol degrees (J1/J4/J6 may differ by whole turns)
local function samePose(q, p, tol)
    for j = 1, 6 do
        local d = q[j] - p[j]
        if j == 1 or j == 4 or j == 6 then d = ik.norm180(d) end
        if math.abs(d) > tol then return false end
    end
    return true
end
M.samePose = samePose
-- A trip must END in B's station pose (the one the next trip starts from):
-- following the IK along the way can land on the mirrored arm (J1 +180, J4
-- +180, J2/J3 flipped) with the cube in the same place, and the next trip
-- would then swing the arm, rider and all, across to the other one.
local function planFerryLeg(A, B, qA, qB)
    local lastWhy
    M.legWhys = {}
    if qB == nil then qB = stationPose(B) end          -- qB = "any": end wherever the IK leads
    if not qB then return nil, "no pose at " .. B.name end
    -- Try gentle shapes first. Face-up reach thins out with height (y 73 only
    -- 12 out) and stops ~16 out, so lifts stay low and the trip can swing in
    -- toward the arm - from the start for stations at the edge of the reach.
    for _, shape in ipairs({{1.5, 0}, {1.5, 2}, {2.5, 2}, {1, 4}, {2.5, 4}, {1, 0}, {3, 0},
                            {1.5, 1}, {1, 1}, {0.5, 1.5}, {1.5, 1.5}, {1, 1, true}, {0.5, 1.5, true},
                            {1, 2, true}, {1.5, 3, true}, {0.5, 3, true}, {2, 5, true}, {1, 6, true}}) do
        local bump, pull, early = shape[1], shape[2], shape[3]
        for _, longWay in ipairs({false, true}) do
            local pts = ferryPoints(A, B, bump, longWay, pull, early)
            local poses, dist, prev = {qA}, {0}, qA
            local bad
            for i = 2, #pts do
                local p = pts[i]
                if i % 5 == 0 then yield() end
                local q = ik.solve(p.tip, p.dir, {ref = prev, fast = true})
                if q then unwrapNear(q, prev) end
                if not q or ik.jointDist(prev, q) > 15 then
                    q = ik.solve(p.tip, p.dir, {ref = prev})
                    if q then unwrapNear(q, prev) end
                    if not q or ik.jointDist(prev, q) > 15 then
                        bad = string.format("no smooth pose at %.1f %.1f %.1f", p.face[1], p.face[2], p.face[3])
                        break
                    end
                end
                rideRoll("side", q, prev[6])
                poses[#poses + 1] = q
                dist[#dist + 1] = dist[#dist] + len(sub(p.face, pts[i - 1].face))
                prev = q
            end
            if not bad and qB ~= "any" and not samePose(poses[#poses], qB, 3) then
                local e = poses[#poses]
                bad = string.format("ends on another arm configuration at %s (%.0f %.0f %.0f %.0f %.0f %.0f)", B.name,
                    e[1], e[2], e[3], e[4], e[5], e[6])
            end
            if not bad then
                bad = withRider("side", function()
                    for i, q in ipairs(poses) do
                        if i % 10 == 0 then yield() end
                        local w = kin.poseProblem(q)
                        if w then return string.format("pose %d: %s", i, w) end
                    end
                    return nil
                end)
            end
            if not bad then return {poses = poses, dist = dist, length = dist[#dist], bump = bump, pull = pull, early = early, longWay = longWay} end
            lastWhy = string.format("lift %.1f in %.1f%s%s: %s", bump, pull, early and " early" or "", longWay and " (long way)" or "", bad)
            M.legWhys[#M.legWhys + 1] = lastWhy
        end
    end
    return nil, lastWhy
end
M.planFerryLeg = planFerryLeg

local function stationByName(name)
    for i, st in ipairs(mk.stations or {}) do
        if st.name == name then return st, i end
    end
    return nil
end

-- every station's pose and every trip, planned once and saved
-- Each station's pose, plus how to get there from home and back: via a pose
-- a little above the station (same orientation), so the tool comes straight
-- down onto it instead of swinging through its platform.
local function stationAbove(st, q, lift, inward)
    local c, d = stationGeom(st)
    local pa = add(add(c, v3(0, lift, 0)), mul(d, ik.TIP - (inward or 0)))   -- d points away from the arm
    local qa = ik.solve(pa, d, {ref = q, fast = true})
    if not qa then qa = ik.solve(pa, d, {ref = q}) end
    if qa then unwrapNear(qa, q) rideRoll("side", qa, q[6]) end
    return qa
end
M.stationAbove = stationAbove
-- planned ways from home down onto a station and back (false if none)
local function stationLegs(st, q)
    local entry, exit = false, false
    for _, la in ipairs({{2, 0}, {3.5, 0}, {5, 0}, {1.5, 1.5}, {2, 3}, {1, 3}, {3, 4}}) do
        local qa = stationAbove(st, q, la[1], la[2])
        if qa and not kin.poseProblem(qa) then
            entry = entry or planLegs(HOME, q, {qa}) or false
            exit = exit or planLegs(q, HOME, {qa}) or false
        end
        if entry and exit then break end
    end
    return entry, exit
end
M.stationLegs = stationLegs
-- Every station's pose on ONE arm configuration. A station's cube can be held
-- by different arms (wrist bent either way, or reaching back over the arm);
-- with the rider kept level the arm can't change between them on a trip, so a
-- trip ends on whichever the IK leads to. The seed (first station with a way
-- in from home) takes its usual pose; every other station takes the pose the
-- trip from the seed arrives in. Then every trip starts and ends on poses that
-- belong together, and the next trip starts exactly where the last one ended.
local function ferryStationPoses(stations)
    local q, seed = {}, nil
    for i, st in ipairs(stations) do
        task("Planning ferry stations: " .. st.name)
        local p = stationPose(st)
        if p and stationLegs(st, p) then seed, q[i] = i, p break end
    end
    for i, st in ipairs(stations) do
        if not seed then q[i] = stationPose(st) or false
        elseif i ~= seed then
            task("Planning ferry stations: " .. st.name)
            local leg = planFerryLeg(stations[seed], st, q[seed], "any")
            q[i] = leg and leg.poses[#leg.poses] or stationPose(st) or false
        end
    end
    return q, seed
end
M.ferryStationPoses = ferryStationPoses
local function ferryPlans()
    local poses = cached("ferry_stations", function()
        local out, seed = ferryStationPoses(mk.stations)
        local entry, exit = {}, {}
        for i, st in ipairs(mk.stations) do
            entry[i], exit[i] = false, false
            if out[i] then
                task("Planning the way in and out: " .. st.name)
                entry[i], exit[i] = stationLegs(st, out[i])
            end
        end
        return {q = out, entry = entry, exit = exit, seed = seed}
    end)
    return poses
end
local function ferryLeg(i, j, stq)
    local A, B = mk.stations[i], mk.stations[j]
    return cached("ferry_" .. A.name .. "_" .. B.name, function()
        task(string.format("Planning the trip %s -> %s (first time only)", A.name, B.name))
        local leg, why = planFerryLeg(A, B, stq.q[i], stq.q[j])
        if not leg then return {none = true, why = why} end
        return leg
    end)
end
function M.ferryPlanAll()
    local stq = ferryPlans()
    local n, missing = 0, {}
    for i = 1, #mk.stations do
        for j = 1, #mk.stations do
            if i ~= j and stq.q[i] and stq.q[j] then
                local leg = ferryLeg(i, j, stq)
                if leg.none then missing[#missing + 1] = mk.stations[i].name .. "->" .. mk.stations[j].name else n = n + 1 end
            end
        end
    end
    return n, missing
end

local route
function M.ferry(startName, speed)
    if not (mk.stations and #mk.stations >= 2) then err("No ferry stations defined (markers.lua)") return end
    if mk.enabled and not mk.enabled.platforms then err("Platforms are turned off (obstacles platforms on, after /function clarm:platforms)") return end
    speed = tonumber(speed) or M.FERRY_SPEED
    if speed < M.FERRY_MIN or speed > M.FERRY_MAX then
        err(string.format("Ferry speed must be %.1f - %.1f blocks/s", M.FERRY_MIN, M.FERRY_MAX)) return
    end
    local stq = ferryPlans()
    local _, at = stationByName(startName or mk.stations[1].name)
    if not at then err("No station called '" .. tostring(startName) .. "'") return end
    if not stq.q[at] then err("Station " .. mk.stations[at].name .. " can't be reached") return end
    local names = {}
    for i, st in ipairs(mk.stations) do names[i] = {name = st.name, colour = st.colour or st.name} end
    local function tell(msg)
        msg.on, msg.at, msg.stations = true, mk.stations[at].name, names
        rednet.broadcast(msg, C.P .. "ferry")
    end

    -- which trips exist (all planned and saved beforehand), for routing via other stations
    local ok = {}
    for i = 1, #mk.stations do
        ok[i] = {}
        for j = 1, #mk.stations do
            if i ~= j and stq.q[i] and stq.q[j] then ok[i][j] = not ferryLeg(i, j, stq).none end
        end
    end
    function route(a, b)
        local prevOf, seen, queue = {}, {[a] = true}, {a}
        while #queue > 0 do
            local u = table.remove(queue, 1)
            for v = 1, #mk.stations do
                if not seen[v] and ok[u][v] then
                    seen[v], prevOf[v] = true, u
                    if v == b then
                        local path, k = {}, b
                        while k ~= a do table.insert(path, 1, k) k = prevOf[k] end
                        return path
                    end
                    queue[#queue + 1] = v
                end
            end
        end
        return nil
    end

    -- the arm must already be at a trip's start: never swing over to it (rider on board)
    local function atPose(q0, name)
        C.sync(1)
        local cur = {}
        for jj = 1, 6 do cur[jj] = C.angles[jj] or 1e9 end
        if samePose(cur, q0, 5) then return true end
        err(string.format("Ferry stopped: the arm isn't in %s's pose (%.0f %.0f %.0f %.0f %.0f %.0f) - step off, then home", name,
            cur[1], cur[2], cur[3], cur[4], cur[5], cur[6]))
        C.LOG("FERRY refuse at %s: not at the station pose", name)
        return false
    end
    -- empty trips (nobody on board): over to a station that has a way in / out from home
    local function rideEmpty(from, to)
        for _, nxt in ipairs(route(from, to) or {}) do
            local leg = ferryLeg(from, nxt, stq)
            local qs = {}
            timeLeg(leg.poses, leg.dist, speed, qs, M.RIDE_RAMP)
            if not atPose(qs[1], mk.stations[from].name) then return false end
            task(string.format("Ferry: %s -> %s (empty)", mk.stations[from].name, mk.stations[nxt].name))
            local results = C.runTraj(qs, M.DT, {checked = true})
            if not results or not C.isPowered() then return false end
            C.LOG("FERRY %s -> %s empty", mk.stations[from].name, mk.stations[nxt].name)
            from = nxt
        end
        return from == to
    end

    task("Ferry: going to " .. mk.stations[at].name)
    local enterAt = at
    if not stq.entry[at] then        -- no way in from home: in at another station, then over empty
        for k = 1, #mk.stations do
            if stq.entry[k] and route(k, at) then enterAt = k break end
        end
        if enterAt == at then err("No safe way from home to " .. mk.stations[at].name .. " - try another start station") return end
    end
    if not startFromHome() then return end
    if not runLegs(stq.entry[enterAt]) then err("Couldn't get to " .. mk.stations[enterAt].name) return end
    if enterAt ~= at and not rideEmpty(enterAt, at) then err("Couldn't get over to " .. mk.stations[at].name) return end
    say(string.format("Ferry running at %.1f blocks/s. Stand on the end computer, right-click it,", speed))
    say("and type a station. Q here stops ferry mode (space = emergency stop).")
    C.LOG("FERRY start at=%s speed=%.2f", mk.stations[at].name, speed)
    while true do
        task("Ferry at " .. mk.stations[at].name:upper() .. " - waiting (Q to stop)")
        tell({status = "ready"})
        local dest
        while not dest do
            local e, a, b, c = os.pullEvent()
            if e == "key" and a == keys.q then
                tell({status = "off"})
                rednet.broadcast({on = false}, C.P .. "ferry")
                C.LOG("FERRY stop at=%s", mk.stations[at].name)
                for left = 5, 1, -1 do
                    task(string.format("Ferry stopped - step off; going home in %ds", left))
                    sleep(1)
                end
                local outAt = at
                if not stq.exit[at] then    -- no way home from here: over (empty) to a station with one
                    for k = 1, #mk.stations do
                        if stq.exit[k] and route(at, k) then outAt = k break end
                    end
                    if outAt ~= at and not rideEmpty(at, outAt) then
                        warn("Ferry stopped - couldn't get over to " .. mk.stations[outAt].name .. " to go home; move it by hand.") return
                    end
                end
                if stq.exit[outAt] then
                    task("Ferry: going home")
                    if runLegs(stq.exit[outAt]) then good("Ferry mode stopped; the arm is home.") end
                else
                    warn("Ferry stopped at " .. mk.stations[at].name .. " - no planned way home from here; move it by hand.")
                end
                return
            elseif e == "rednet_message" and c == C.P .. "ferry_go" and type(b) == "table" then
                if b.hello then tell({status = "ready"})
                else
                    local want = tostring(b.dest or ""):lower():gsub("%s", "")
                    local _, j = stationByName(want)
                    if not j then tell({status = "unknown", dest = want})
                    elseif j == at then tell({status = "here", dest = want})
                    else dest = j end
                end
            end
        end
        -- direct trip if there is one, otherwise the fewest hops via other stations
        local hops = route(at, dest)
        if not hops then
            tell({status = "noroute", dest = mk.stations[dest].name})
            warn("No safe route " .. mk.stations[at].name .. " -> " .. mk.stations[dest].name)
        else
            local trips, total = {}, 0
            local from = at
            for _, to in ipairs(hops) do
                local leg = ferryLeg(from, to, stq)
                local qs = {}
                timeLeg(leg.poses, leg.dist, speed, qs, M.RIDE_RAMP)
                trips[#trips + 1] = {from = from, to = to, qs = qs}
                total = total + (#qs - 1) * M.DT + 1
                from = to
            end
            tell({status = "going", dest = mk.stations[dest].name, eta = total})
            for k, t in ipairs(trips) do
                local A, B = mk.stations[t.from].name, mk.stations[t.to].name
                task(string.format("Ferry: %s -> %s%s in 1s - hold on", A, B, #trips > 1 and string.format(" (hop %d/%d)", k, #trips) or ""))
                sleep(1)
                if not atPose(t.qs[1], A) then tell({status = "stopped"}) return end
                task(string.format("Ferry: %s -> %s", A, B))
                local results = C.runTraj(t.qs, M.DT, {checked = true})
                if not results or not C.isPowered() then
                    tell({status = "stopped"})
                    err("Ferry stopped mid-trip - the arm holds where it is")
                    return
                end
                C.LOG("FERRY %s -> %s dur=%.1f", A, B, (#t.qs - 1) * M.DT)
                at = t.to
            end
            tell({status = "arrived"})
        end
    end
end

-- ---------- dance ----------
-- Homage to Create's mechanical arm, which raves when a record plays next to
-- it (ArmRenderer: the base spins, the two arm segments ride sines at a 2:1
-- ratio, the head bobs). Here it's one continuous trajectory: the base turns a
-- full circle every 16 beats, shoulder and elbow sway at 2 and 4 beats, the
-- wrist keeps the tool upright with a nod on every beat, and the two rolls
-- shimmy every 4 beats. Everything fades in and out over 2 s, so it starts and ends at rest.
M.BEAT = 0.9   -- s per beat; 0.6 outran the joints' ~0.15 s response (J2/J5 fell 4+ deg behind)
local GROOVE = {0, 15, 35, 0, 20, 0}    -- leaning pose the dance sways around (tool up)

local function dancePose(t, env, spin)
    local b = t / M.BEAT
    local s2 = math.sin(2 * math.pi * b / 2)
    local s4 = math.sin(2 * math.pi * b / 4)
    local j2 = GROOVE[2] + env * 10 * s2
    local j3 = GROOVE[3] + env * 20 * s4
    return {spin,
            j2,
            j3,
            env * 20 * s4,
            (j3 - j2) + env * 4 * math.sin(2 * math.pi * b / 2),   -- tool pitch = -J2 + J3 - J5 ~ 0, plus a nod every 2 beats
            env * 40 * math.sin(2 * math.pi * b / 4)}
end

local function planDance(beats)
    local T = beats * M.BEAT
    local fade = 2.0
    local spinRate = 360 / (16 * M.BEAT)          -- deg/s at full groove
    local qs, spin = {}, 0
    local n = math.ceil((T + 2 * fade) / M.DT)
    for i = 0, n do
        local t = i * M.DT
        local env
        if t < fade then env = (1 - math.cos(math.pi * t / fade)) / 2
        elseif t > T + fade then env = (1 + math.cos(math.pi * (t - T - fade) / fade)) / 2
        else env = 1 end
        if i > 0 then spin = spin + spinRate * env * M.DT end
        qs[#qs + 1] = dancePose(t, env, spin)
        if i % 20 == 0 then yield() end
    end
    local bad = checkTraj(qs)
    if bad then return nil, bad end
    return {dt = M.DT, qs = qs, beats = beats, fade = fade, dur = n * M.DT}
end

local DRUM = {"basedrum", "hat", "snare", "hat", "basedrum", "hat", "snare", "snare"}
local TUNE = {6, 10, 13, 18, 6, 10, 13, 10}

function M.dance(beats)
    beats = math.max(8, math.min(64, math.floor(beats or 32)))
    local plan, why = cached("dance_" .. beats, function() return planDance(beats) end)
    if not plan then err("Dance plan failed: " .. tostring(why)) return end
    C.print(string.format(">> dance: %d beats, %.0fs", beats, plan.dur))
    task(string.format("Dance: %d beats", beats))
    at(HOME)
    if not C.isPowered() then return end
    local speaker = peripheral.find and peripheral.find("speaker")
    local function music(t0)
        if not speaker then while true do os.pullEvent("__no_speaker") end end
        local k = 0
        while true do
            local beatAt = t0 + (plan.fade + k * M.BEAT) * 1000
            local wait = (beatAt - os.epoch("utc")) / 1000
            if wait > 0 then sleep(wait) end
            local b = k % 8 + 1
            pcall(speaker.playNote, DRUM[b], 1.5, 3)
            pcall(speaker.playNote, "bit", 1, TUNE[b])
            k = k + 1
            if k >= plan.beats then while true do os.pullEvent("__done") end end
        end
    end
    local results = C.runTraj(plan.qs, plan.dt, {beat = music})
    if results then report(results) end
    if C.isPowered() then at(HOME) end
end

return M

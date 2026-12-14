-- Docking mode for the clutch arm (6DOF V2): follow a flying ship and mate the
-- end computer's docking connector with the ship's.
--
-- Ported from the V1 arm's `follow` (computer 57, ik6.lua) - same ship beacon
-- (computer 65 on the ship: broadcasts its connector's block centre, outward
-- facing and roll reference ~10x a second), same dock logic:
--   * the arm's connector faces the ship's, block centres SPACING (+gap) apart
--   * both connectors are powered ("armed") once within SPACING + 1
--   * arriving at mating distance while armed = docked (the latch report via
--     getConnectedName needs Nameplates on both sublevels, so it's a bonus)
--   * docked: the arm freezes, holds HOLD s, unpowers both connectors, then
--     stays still until the ship has moved REARM blocks and left the mating zone
--   * near the ship, the target only updates for moves over NEAR_THRESH: the
--     connectors attract, so chasing sub-block motion drags the ship along
--   (spacing: each connector extends 1 block, so faces start just over 2 blocks apart)
-- What's new on V2: instead of a burst of separate moves per update, the
-- joints run in streaming mode - the master sends a smoothed setpoint (angle +
-- speed for every joint) ten times a second and each joint servos to it every
-- tick, clutch engaged. Moves are speed- and acceleration-limited, and every
-- setpoint is collision-checked (arm, connector, markers, platforms).
local M = {}
local C, kin, ik
local datalog = dofile("datalog.lua")
local ctow = dofile("ctow.lua")

M.SPACING   = 3.1     -- connector block centres apart when docking: each connector extends 1 block,
                      -- so their faces need a 2-block gap (+ a hair - they attract the rest)
M.LATCH_SLOP = 0.6    -- blocks past mating distance that still count as mated
M.HOLD      = 3       -- s docked before releasing
M.REARM     = 2       -- blocks the ship must move from where it docked before docking again
M.NEAR_THRESH = 0.5   -- target deadband near the ship (blocks)
M.FAR_THRESH  = 0.1   -- target deadband further out
M.NEAR_ZONE = 2       -- blocks past the arming distance where the near deadband applies
M.MATE_HITS = 2       -- consecutive close updates before believing it (GPS jumps)
M.DT        = 0.1     -- s between setpoints
M.VMAX      = {30, 30, 30, 45, 45, 60}    -- deg/s per joint
M.AMAX      = {40, 40, 40, 60, 60, 80}    -- deg/s^2 per joint
M.BIG       = 60      -- deg: a retarget this far is planned as a separate checked move
M.LOST      = 2       -- s without a beacon message: stop and wait
M.LEAD      = 0.3     -- s: aim this far ahead of a moving ship (the arm's own lag)
M.LEAD_NEAR = 0.2     -- s: the same in the last few blocks, for a ship that's drifting (not when still)
M.LEAD_GLIDE = 0.4    -- s: and while gliding in (the arm trails a moving ship by about this much)
M.DRIFT     = 0.25    -- blocks/s: above this near the ship it counts as drifting, and is followed closely
M.DRIFT_THRESH = 0.2  -- blocks: the near deadband while drifting (M.NEAR_THRESH when still)
M.RECHOOSE  = 1.5     -- s: while reaching for one connector, how often to check if the other is reachable
M.LATCH_WAIT = 4      -- s in position waiting for a latch report before assuming the dock
M.CREEP_STEP = 0.1    -- blocks: no latch after 1 s in position -> creep this much closer every 0.5 s...
M.CREEP_MAX  = 0.6    -- ...up to this much (the faces may just be a hair too far apart to pull together)
-- Final approach: STAGE on the connector's axis this far back, wait until it's
-- really lined up, then GLIDE straight in along the axis (a new pose every tick,
-- each a tiny step, so the path is a straight line - moving the joints straight
-- to the final pose bows sideways). The connectors are only powered in the last
-- ARM_AT blocks, lined up, so they pull together square instead of yanking.
M.STAGE       = 1.5   -- blocks back from the docking distance
M.GLIDE_V     = 0.4   -- blocks/s along the axis (glide following a moving ship)
M.GLIDE_VMAX  = 1.0   -- planned glide: starts at this (blocks/s)...
M.GLIDE_VMIN  = 0.15  -- ...and slows to this as the connectors meet...
M.GLIDE_SLOW  = 1.2   -- ...over the last this-many blocks
M.GLIDE_LAT   = 0.1   -- start gliding only within this sideways...
M.GLIDE_ANG   = 1.5   -- ...and this many degrees...
M.GLIDE_SPEED = 1.0   -- ...with the ship slower than this (blocks/s; the glide follows the ship as it goes)
M.ABORT_LAT   = 0.3   -- gliding and off by more than this sideways...
M.ABORT_ANG   = 4     -- ...or degrees (the ship moved / tilted): back to the stage
M.GLIDE_PLAN_SPEED = 0.25 -- ship slower than this (blocks/s): glide on a planned straight-line trajectory
M.GLIDE_SLOW_AFTER = 3   -- aborted glides before the glide slows to half speed...
M.GLIDE_PAUSE_AFTER = 6  -- ...and before pausing at the stage for a moment
M.ARM_AT      = 0.15  -- power the connectors only this close to the docking distance (faces ~2 blocks apart)...
M.ARM_LAT     = 0.1   -- ...and lined up within this sideways...
M.ARM_ANG     = 2     -- ...and degrees, so they attract straight, not at an angle
M.CAL_DEG    = 2      -- deg: the step each joint makes when measuring the arm's dynamics with a ship docked
M.PROFILE_DIR = "shipdyn"
M.APPROACH  = 2       -- blocks a planned (big) move stops short of the dock; streaming does the rest
-- Dock targets by name: cube = the original test beacon (one connector, from
-- the V1 arm), ship = the airship (computer 91: a connector on each side),
-- drone = the drone-v1 flight computer (its id in drone.id on this computer).
M.TARGETS   = {cube = 65, ship = 91}
M.holding = nil       -- {id, t} while `dock ... keep` holds a latched target

-- Sides of the end computer (computer 90 faces west in the build) as vectors in
-- the arm's body frame (= world at home). "top" is the tool axis.
M.SIDE_VEC = {front = {-1, 0, 0}, back = {1, 0, 0}, left = {0, 0, 1}, right = {0, 0, -1}, top = {0, 1, 0}}

local SHOULDER = {-272.5, 64.5, 1808.5}   -- J2's height on J1's axis (reach fallback; set from the model in init)

local function v3(x, y, z) return {x, y, z} end
local function add(a, b) return {a[1] + b[1], a[2] + b[2], a[3] + b[3]} end
local function sub(a, b) return {a[1] - b[1], a[2] - b[2], a[3] - b[3]} end
local function mul(a, s) return {a[1] * s, a[2] * s, a[3] * s} end
local function dot(a, b) return a[1] * b[1] + a[2] * b[2] + a[3] * b[3] end
local function cross(a, b) return {a[2] * b[3] - a[3] * b[2], a[3] * b[1] - a[1] * b[3], a[1] * b[2] - a[2] * b[1]} end
local function len(a) return math.sqrt(dot(a, a)) end
local function unit(a) local l = len(a) if l < 1e-9 then return nil end return {a[1] / l, a[2] / l, a[3] / l} end
local function copy(q) return {q[1], q[2], q[3], q[4], q[5], q[6]} end
local V = {len = len, sub = sub, dot = dot, unit = unit, copy = copy}   -- (one upvalue instead of five: CC's 60 limit)
local function sd(a, b) local d = (b - a) % 360 if d > 180 then d = d - 360 end return d end

local function task(t) C.ui.task(t) end

function M.init(ctx)
    C = ctx
    if fs.exists("drone.id") then
        local h = fs.open("drone.id", "r")
        local id = h and tonumber((h.readAll() or ""):match("%d+"))
        if h then h.close() end
        if id then M.TARGETS.drone = id end
    end
    kin, ik = ctx.kin, ctx.ik
    pcall(function()
        local j1, j2 = ik.toWorld(kin.model.joints[1].pivot), ik.toWorld(kin.model.joints[2].pivot)
        SHOULDER = {j1[1], j2[2], j1[3]}
    end)
    M.ctowCtx = {kin = kin, ik = ik, cdemo = ctx.cdemo, yield = ctx.cdemo and ctx.cdemo.yield, ui = ctx.ui,
        say = ctx.say, warn = ctx.warn, err = ctx.err, runTraj = ctx.runTraj, isPowered = ctx.isPowered,
        sync = ctx.sync, angles = ctx.angles, move = ctx.move}
    ctow.init(M.ctowCtx)
end

-- ---------- geometry ----------
-- The connector is one block beside the end computer, on side `face` (body frame).
local face = M.SIDE_VEC.front
local function connCentre(q)                   -- world centre of the arm's connector block
    local _, d, c = ik.tool(q)                 -- schematic frame: tip, axis, cube centre
    local f = ik.faceWorld(q, face)
    return ik.toWorld(add(c, f)), f
end

-- The connector as an extra block on the EE body for the whole docking
-- session (collision checks, planned moves included). Added once, not per
-- call: the solver and the setpoint stream run side by side, and per-call
-- add/remove could interleave.
local connBlock
local function addConnector()
    local c = ik.TOOL_C
    connBlock = {c[1] + face[1], c[2] + face[2], c[3] + face[3], 6, 1.0}
    table.insert(kin.model.blocks, connBlock)
end
local function removeConnector()
    local b = kin.model.blocks
    for i = #b, 1, -1 do if b[i] == connBlock then table.remove(b, i) end end
    connBlock = nil
end
local function withConnector(fn) return fn() end

-- Unwrap the free joints (J1, J4, J6) next to `near` so moves take the short way.
local function unwrapNear(q, near)
    for _, j in ipairs({1, 4, 6}) do q[j] = near[j] + sd(near[j], q[j]) end
    return q
end

-- J6 roll for a tool-axis connector: square to the ship's 12 o'clock (90 deg steps).
local function squareRoll(q, up, near)
    local a = ik.rollFaceTo(q, {1, 0, 0}, up, near)
    return a + 90 * math.floor((near - a) / 90 + 0.5)
end

-- Pose putting the arm's connector SPACING+gap from the ship's, facing it.
-- tr = beacon message. Returns q, shortBy (blocks the arm is reaching short) or nil, why.
local function dockPose(tr, gap, prev)
    local n = unit({tr.dx, tr.dy, tr.dz})
    if not n then return nil, "beacon sent no facing" end
    local up = tr.ux and unit({tr.ux, tr.uy, tr.uz})
    local want = mul(n, -1)                                    -- our connector looks back at the ship
    local S = {tr.x, tr.y, tr.z}
    local cWant = add(S, mul(n, M.SPACING + gap + 1))          -- EE centre (connector is 1 beyond it)
    local isTop = face[2] == 1

    -- tool-axis directions to try (side connectors: the axis lies across the facing)
    local axes = {}
    if isTop then axes = {want}
    else
        local cands = {}
        if up then
            local s = cross(up, n)
            cands = {up, mul(up, -1), s, mul(s, -1)}           -- square to the ship first
        end
        local a0 = unit(cross(n, math.abs(n[2]) < 0.9 and {0, 1, 0} or {1, 0, 0}))
        local b0 = cross(n, a0)
        for k = 0, 7 do
            local th = k * math.pi / 4
            cands[#cands + 1] = add(mul(a0, math.cos(th)), mul(b0, math.sin(th)))
        end
        local prevAxis = prev and select(2, ik.tool(prev))
        if prevAxis then
            local p = unit(sub(prevAxis, mul(n, dot(prevAxis, n))))
            if p then table.sort(cands, function(x, y) return dot(x, p) > dot(y, p) end) table.insert(cands, 1, p) end
        end
        axes = cands
    end

    -- Any solution within CLOSE deg of where the arm is wins at once; otherwise
    -- the nearest. (Taking the first that worked let the arm wander through its
    -- spare freedom - J1 drifted ~90 deg - until it needed a big jump.)
    local CLOSE = 10
    local function solveAt(c, full, maxAxes)
        local best, bestD
        for k, t in ipairs(axes) do
            if (full or maxAxes) and k > (maxAxes or 4) then break end   -- slow searches: the likeliest axes only
            local q, qwhy = ik.solve(add(c, mul(t, ik.TIP)), t, {ref = prev, fast = not full})
            M.lastTry = string.format("axis %d %s: %s", k, full and "full" or "fast", q and "ok" or tostring(qwhy))
            if q then
                if prev then unwrapNear(q, prev) end
                local near = prev and prev[6] or 0
                if isTop then q[6] = up and squareRoll(q, up, near) or near
                else q[6] = ik.rollFaceTo(q, face, want, near) end
                local bad = kin.poseProblem(q)
                if not bad then
                    M.lastTry = string.format("axis %d %s", k, full and "full" or "fast")
                    local d = prev and ik.jointDist(prev, q) or 0
                    if d < CLOSE then return q end
                    if not best or d < bestD then best, bestD = q, d end
                else
                    M.lastTry = M.lastTry .. " then " .. bad
                end
            end
        end
        return best
    end
    return withConnector(function()
        local q = solveAt(cWant, false) or (not M.wasShort and solveAt(cWant, true))
        if q then M.wasShort = false return q, nil end
        -- out of reach: reach toward it along the shoulder->target line, same orientation
        local dv = sub(cWant, SHOULDER)
        for _, k in ipairs({0.95, 0.9, 0.8, 0.7, 0.6, 0.5}) do
            local c = add(SHOULDER, mul(dv, k))
            q = solveAt(c, false, 4) or (k == 0.9 and not M.wasShort and solveAt(c, true))
            if q then M.wasShort = true return q, len(dv) * (1 - k) end
        end
        M.wasShort = true
        return nil, "out of reach"
    end)
end
M.dockPose = dockPose

-- ---------- a pose the arm can glide straight in from ----------
-- The same connector pose is reached by several joint configurations (J1 one way or the
-- other, elbow up or down, wrist flipped). From some of them the straight line in runs
-- through a singularity - J4 lining up with J1, so a hair of travel needs a big swing -
-- and the glide can't be planned; chasing it instead bowed the tool 0.3-0.7 blocks off
-- line and every glide aborted (drone, 2026-12-13). glideBranch finds a configuration,
-- nearest to qRef, whose whole straight glide plans. Returns qStage, qFinal or nil, why.
local GSHAPES = {
    {40, 60, 0, 60}, {-40, -60, 0, -60}, {60, 40, 0, 90}, {-60, -40, 0, -90},
    {20, 90, 0, 70}, {-20, -90, 0, -70}, {80, -40, 0, 120}, {-80, 40, 0, -120},
    {-40, -110, -65, 50}, {40, 110, 65, -50}, {-50, -110, 90, 60}, {50, 110, -90, -60},
}
local IDENT = function() return {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}} end
-- the straight glide q0 -> qF's tip, orientation held: its last pose (the final dock pose
-- on q0's own configuration - qF itself may have been solved on another) or nil
local function straightOK(q0, qF)
    local t0, tF = ik.tipWorld(q0), ik.tipWorld(qF)
    local poses = ctow.rotPath(q0, sub(tF, t0), t0, IDENT, nil)
    return poses and poses[#poses]
end
M.straightOK = straightOK
function M.glideBranch(tr, gap, back, qRef)
    local q0, short = dockPose(tr, gap + back, qRef)
    if not q0 then return nil, short or "out of reach" end
    if short then return nil, string.format("out of reach (%.1f short)", short) end
    local qF = dockPose(tr, gap, q0)
    local qE = qF and straightOK(q0, qF)
    if qE then return q0, qE end
    -- the other configurations at the stage point, nearest to qRef first
    local tipS, dirS = ik.tool(q0)
    local cands = {}
    local function distinct(q, o) local d = 0 for j = 1, 5 do d = math.max(d, math.abs(sd(o[j], q[j]))) end return d > 3 end
    for h = 0, 7 do
        for _, s5 in ipairs(GSHAPES) do
            local q, pe, de = ik.solveFrom({h * 45 - 180, s5[1], s5[2], s5[3], s5[4], q0[6]}, tipS, dirS, 60)
            if pe < ik.POS_TOL * 3 and de < ik.DIR_TOL * 3 and distinct(q, q0) and not kin.poseProblem(q) then
                local new = true
                for _, o in ipairs(cands) do if not distinct(q, o) then new = false break end end
                if new then cands[#cands + 1] = q end
            end
        end
    end
    table.sort(cands, function(a, b) return ik.jointDist(qRef, a) < ik.jointDist(qRef, b) end)
    for _, c in ipairs(cands) do
        local qa, sh = dockPose(tr, gap + back, c)            -- the roll set as for any dock pose
        if qa and not sh and not distinct(qa, c) then          -- still this configuration (J1-J5; dockPose sets the roll)
            local qf = dockPose(tr, gap, qa)
            local qe = qf and straightOK(qa, qf)
            if qe then return qa, qe end
        end
    end
    return nil, "no configuration glides straight in"
end

-- A beacon's connectors: the airship lists several (conns), the cube sends one.
local function connsOf(m)
    if type(m.conns) == "table" and #m.conns > 0 then return m.conns end
    return {{key = nil, x = m.x, y = m.y, z = m.z, dx = m.dx, dy = m.dy, dz = m.dz, ux = m.ux, uy = m.uy, uz = m.uz}}
end
local function connByKey(m, key)
    for _, c in ipairs(connsOf(m)) do if c.key == key then return c end end
    return connsOf(m)[1]
end
local function nameOf(id)
    for n, i in pairs(M.TARGETS) do if i == id then return n end end
    return "beacon " .. tostring(id)
end

-- How well our connector lines up with the ship's (S = its centre, n = its
-- outward facing): dist between centres, axial = along n beyond the wanted
-- standoff (+ = too far back), lateral = sideways offset, ang = angle between
-- the two faces (0 = looking straight at each other).
local function alignment(q, S, n, standoff)
    local cc, f = connCentre(q)
    local d = sub(cc, S)
    local along = dot(d, n)
    local lat = sub(d, mul(n, along))
    local c = math.max(-1, math.min(1, -dot(f, n)))
    return len(d), along - standoff, len(lat), math.deg(math.acos(c))
end

M.alignment = alignment
function M.setFace(side) face = M.SIDE_VEC[side] or face end   -- (tests / tools)

-- ---------- docked dynamics profiles (one per named ship) ----------
local function profilePath(name) return fs.combine(M.PROFILE_DIR, (name:gsub("[^%w%-_ ]", "_")) .. ".lua") end
function M.loadProfile(name)
    if not name or name == "" then return nil end
    local path = profilePath(name)
    if not fs.exists(path) then return nil end
    local h = fs.open(path, "r")
    local t = textutils.unserialise(h.readAll() or "")
    h.close()
    return type(t) == "table" and t or nil
end
-- With the connectors latched the arm and ship are one rigid body: step each
-- joint a little and measure how it rings (dyn.ring - same analysis as the
-- `ring` command), i.e. the arm's dynamics with this ship on the end.
local function calibrate(name, w)
    local label = name ~= "" and ("'" .. name .. "'") or "this unnamed ship"
    C.say(string.format("Measuring the arm's dynamics with %s attached (each joint steps %d deg)...", label, M.CAL_DEG))
    C.LOG("DOCK calibrate ship=%q", name)
    local prof = {name = name, t = os.epoch("utc"), deg = M.CAL_DEG, joints = {}}
    for j = 1, 6 do
        if not C.isPowered() then break end
        task(string.format("Docked: measuring J%d with %s", j, label))
        local ok, r = pcall(C.dyn.ring, j, M.CAL_DEG)
        if ok and type(r) == "table" then
            prof.joints[j] = {freq = r.freq, zeta = r.zeta, err = r.err, overshoot = r.overshoot, settle = r.settle}
            if w then w.note(string.format("CAL J%d freq=%s zeta=%s err=%.3f over=%.3f settle=%.2f", j, tostring(r.freq),
                tostring(r.zeta), r.err or 0, r.overshoot or 0, r.settle or 0)) end
            datalog.append("shipdyn.csv", {"t_ms", "ship", "joint", "deg", "freq_hz", "zeta", "err_deg", "overshoot_deg", "settle_s"},
                os.epoch("utc"), name ~= "" and name or "(unnamed)", j, M.CAL_DEG, r.freq, r.zeta, r.err, r.overshoot, r.settle)
        else
            C.warn(string.format("J%d: no measurement (%s)", j, ok and "no telemetry" or tostring(r)))
        end
    end
    if name ~= "" then
        pcall(fs.makeDir, M.PROFILE_DIR)
        local h = fs.open(profilePath(name), "w")
        if h then h.write(textutils.serialise(prof)) h.close() end
        C.good("Saved the docked dynamics for '" .. name .. "' - next time it's loaded instead of measured.")
    else
        C.say("Unnamed ship: not saved (put a Nameplate on it to keep its profile).")
    end
    return prof
end
-- measure (and save) now, with a ship already held (dyncal): name = its nameplate
function M.calibrate(name)
    if not (M.holding or M.kept) then return nil, "not holding anything (dock ... keep first)" end
    if not name or name == "" then return nil, "give the ship's name (its nameplate), e.g. dyncal Flying Wing" end
    if not C.isPowered() then return nil, "no master power" end
    M.current = calibrate(name, nil)
    return M.current
end

-- After clarm restarts (Ctrl+T, `clarm` - NOT a reboot of this computer, which reboots the
-- EE and lets go) it no longer knows it holds the drone. `held drone`: if the drone's own
-- telemetry says its connector is latched, take it as held (kept) again.
function M.adopt(target)
    if M.holding or M.kept then return true, "already holding" end
    local id = M.TARGETS[target or "drone"] or tonumber(target)
    if not id then return false, "don't know '" .. tostring(target) .. "'" end
    local deadline = os.clock() + 3
    while os.clock() < deadline do
        local from, m = rednet.receive("dr_tele", deadline - os.clock())
        if type(m) == "table" and (m.id == id or from == id) then
            if not m.conn then return false, "the drone says its connector isn't latched" end
            M.kept = {id = id, t = os.clock()}
            C.LOG("DOCK adopt id=%d conn=%s", id, tostring(m.conn))
            return true, "holding the drone again (its connector: " .. tostring(m.conn) .. ")"
        end
    end
    return false, "no telemetry from the drone"
end

-- Turn the held ship (dock ... keep) so its nose (the ux/uy/uz its beacon sends) points
-- straight up, pivoting about the connectors. Returns ok, message.
-- The held ship as it is now, for turning / moving it: a fresh beacon message (with its
-- shape), the joint angles, its nose, its hull box checked against the arm, and the
-- connector's centre and facing. Returns t or nil, why.
local function heldNow(tag)
    local held = M.holding or M.kept
    if not held then return nil, "not holding anything (dock ... keep first)" end
    if not C.isPowered() then return nil, "no master power" end
    local msg
    local deadline = os.clock() + 2
    while os.clock() < deadline do
        local _, m = rednet.receive(C.P .. "track", deadline - os.clock())
        if type(m) == "table" and m.id == held.id then
            msg = m
            ctow.noteShape(m)
            if not (m.hull and m.hull.o) or ctow.shapes[m.id] then break end
        end
    end
    if not msg then return nil, "no beacon from the held ship" end
    local n = unit({msg.ux or 0, msg.uy or 0, msg.uz or 0})
    if not (msg.ux and n) then return nil, "the ship doesn't say which way its nose points" end
    local tilt = math.deg(math.acos(math.max(-1, math.min(1, n[2]))))
    C.sync(1)
    local q0 = {}
    for j = 1, 6 do
        if not C.angles[j] then return nil, "joint " .. j .. " angle unknown" end
        q0[j] = C.angles[j]
    end
    local pivot, f0 = connCentre(q0)
    local box, bwhy = ctow.hullBox(msg, q0)
    local pruned = 0
    if box and box.parts then box, pruned = ctow.pruneBox(q0, box) end
    if box and ctow.hullProblem(q0, box) then box, bwhy = nil, "its shape already overlaps the arm" end
    if box then
        C.say(string.format("Checking the ship's shape (%s) against the arm, the ground and obstacles%s.",
            box.parts and string.format("%d boxes", #box.parts) or "size estimate",
            pruned > 0 and string.format("; %d next to the connector left out", pruned) or ""))
    else
        C.warn("Not checking the ship's own shape (" .. tostring(bwhy) .. ").")
    end
    C.LOG("%s start tilt=%.1f n=%.3f,%.3f,%.3f box=%s pruned=%d", tag, tilt, n[1], n[2], n[3], box and (box.parts and #box.parts or 1) or 0, pruned)
    local R6 = kin.transforms(q0)[6].R
    local noseB = {R6[1][1] * n[1] + R6[2][1] * n[2] + R6[3][1] * n[3], R6[1][2] * n[1] + R6[2][2] * n[2] + R6[3][2] * n[3],
        R6[1][3] * n[1] + R6[2][3] * n[2] + R6[3][3] * n[3]}
    return {held = held, msg = msg, n = n, tilt = tilt, q0 = q0, pivot = pivot, f0 = f0, box = box, noseB = noseB, face = face}
end

-- the held ship's nose, from a fresh beacon message: degrees off straight up
local function tiltAfter(held)
    local deadline = os.clock() + 2
    while os.clock() < deadline do
        local _, m = rednet.receive(C.P .. "track", deadline - os.clock())
        if type(m) == "table" and m.id == held.id and m.uy then
            return math.deg(math.acos(math.max(-1, math.min(1, m.uy / math.max(1e-9, len({m.ux, m.uy, m.uz}))))))
        end
    end
end

-- Drone work (orient, launchpose) ignores the datapack markers (platforms, points, shapes):
-- they're cleared before the drone flies. The builds round the arm (worldobs.lua) still count.
M.DRONE_MARKERS = false
local function droneObstacles(fn)
    local held = M.holding or M.kept
    if M.DRONE_MARKERS or not (held and held.id == M.TARGETS.drone) then return fn() end
    local saved, savedN = kin.obstacles, kin.nObstacles
    local okL, list = pcall(dofile, "worldobs.lua")
    kin.setObstacles(okL and type(list) == "table" and list or {}, ik.toSchem)
    C.LOG("DRONEOBS markers ignored: %d build blocks kept (of %d)", kin.nObstacles, savedN or 0)
    local r = table.pack(pcall(fn))
    kin.obstacles, kin.nObstacles = saved, savedN
    if not r[1] then error(r[2], 0) end
    return table.unpack(r, 2, r.n)
end

local function orientNow()
    local h, why0 = heldNow("ORIENT")
    if not h then return false, why0 end
    if h.tilt < 1 then return true, string.format("already pointing up (%.1f deg off)", h.tilt) end
    local ok, why = ctow.orient({q0 = h.q0, pivot = h.pivot, f0 = h.f0, n = h.n, box = h.box, profile = M.current, axis = SHOULDER,
        face = h.face, noseB = h.noseB, note = function(t) C.LOG("ORIENT %s", t) end})
    if not ok then C.err("Can't turn the ship upright: " .. tostring(why)) C.LOG("ORIENT fail %s", tostring(why)) return false, why end
    local t2 = tiltAfter(h.held)
    C.LOG("ORIENT done tilt_after=%s", t2 and string.format("%.1f", t2) or "?")
    if t2 then C.good(string.format("Ship turned: nose %.1f deg from straight up (was %.0f).", t2, h.tilt)) end
    return true, t2 and string.format("nose %.1f deg from vertical", t2) or "turned"
end
function M.orient() return droneObstacles(orientNow) end

-- The launch spot (launch.cfg on this computer): {q = {J1..J5}} - a fixed arm pose holding the
-- connector level, J6 turned each launch to point the nose up (connector on the tool axis) -
-- or {p = connector centre (world), u = facing out} (solved by IK each time).
M.LAUNCH_FILE = "launch.cfg"
local function loadSpot()
    if not fs.exists(M.LAUNCH_FILE) then return nil end
    local f = fs.open(M.LAUNCH_FILE, "r")
    local t = f and textutils.unserialise(f.readAll() or "")
    if f then f.close() end
    if type(t) == "table" and ((type(t.p) == "table" and type(t.u) == "table") or type(t.q) == "table") then return t end
end

-- launchpose [find]: move the held ship to the launch spot, nose straight up, along a
-- joint-space path checked all the way. "find" looks for a spot in front of the arm first
-- (clear of the arm, the ground and obstacles, with room to climb) and saves it.
local function launchPoseNow(find)
    local h, why0 = heldNow("LAUNCHPOSE")
    if not h then return false, why0 end
    local a = {q0 = h.q0, face = h.face, noseB = h.noseB, box = h.box, axis = SHOULDER}
    local spot = loadSpot()
    if find == "set" then
        -- launchpose set: the arm's pose now (J1..J5) is the launch pose from now on
        spot = {q = {h.q0[1], h.q0[2], h.q0[3], h.q0[4], h.q0[5]}}
        local f = fs.open(M.LAUNCH_FILE, "w")
        if f then f.write(textutils.serialise(spot)) f.close() end
        C.LOG("LAUNCHPOSE set q=%.2f,%.2f,%.2f,%.2f,%.2f", h.q0[1], h.q0[2], h.q0[3], h.q0[4], h.q0[5])
        return true, string.format("launch pose saved: %.1f %.1f %.1f %.1f %.1f", h.q0[1], h.q0[2], h.q0[3], h.q0[4], h.q0[5])
    end
    if spot and spot.q and not find then
        -- fixed pose: J6 turns the nose up; one check, no search
        local qL, why = ctow.launchFixed(a, spot.q, true)
        if not qL then C.LOG("LAUNCHPOSE fail pose: %s", tostring(why)) return false, "the launch pose doesn't work for the ship as held: " .. tostring(why) end
        local ok, why2 = ctow.jointMove(h.q0, {qL}, h.box, M.current, function(t) C.LOG("LAUNCHPOSE %s", t) end)
        if not ok then C.LOG("LAUNCHPOSE fail move: %s", tostring(why2)) return false, "can't get there: " .. tostring(why2) end
        local t2 = tiltAfter(h.held)
        C.LOG("LAUNCHPOSE done tilt_after=%s", t2 and string.format("%.1f", t2) or "?")
        if t2 then C.good(string.format("At the launch pose: nose %.1f deg from straight up.", t2)) end
        return true, t2 and string.format("at the launch spot, nose %.1f deg from vertical", t2) or "at the launch spot"
    end
    if find or not spot then
        if not find then C.LOG("LAUNCHPOSE fail no spot saved") return false, "no launch spot saved (launchpose find)" end
        task("Looking for a launch spot in front of the arm")
        local t0 = os.clock()
        local s2, tries = ctow.findLaunch(a)
        C.LOG("LAUNCHPOSE find tries=%d t=%.1f %s", tries, os.clock() - t0,
            s2 and string.format("deg=%d r=%d dy=%d p=%.1f,%.1f,%.1f", s2.deg, s2.r, s2.dy, s2.p[1], s2.p[2], s2.p[3]) or "none")
        if not s2 then return false, "no clear launch spot in front of the arm" end
        spot = s2
        local f = fs.open(M.LAUNCH_FILE, "w")
        if f then f.write(textutils.serialise(spot)) f.close() end
        C.good(string.format("Launch spot saved: %d blocks out, %+d deg, connector at %.1f %.1f %.1f.", spot.r, spot.deg, spot.p[1], spot.p[2], spot.p[3]))
    end
    local qL, why = ctow.launchQ(a, spot, true)
    if not qL then C.LOG("LAUNCHPOSE fail spot: %s", tostring(why)) return false, "the launch spot doesn't work for the ship as held: " .. tostring(why) end
    -- straight there, else by way of a nose-up pose: lifted where it is, above the spot, or
    -- above half way; the first route whose every leg is clear
    local here = {p = h.pivot, u = h.f0}
    local mid = {p = mul(add(h.pivot, spot.p), 0.5), u = spot.u}
    local function up(sp, k) return {p = add(sp.p, {0, k, 0}), u = sp.u} end
    local routes = {{}}
    for _, k in ipairs({2, 4, 6}) do routes[#routes + 1] = {up(here, k)} end
    for _, k in ipairs({3, 6}) do routes[#routes + 1] = {up(spot, k)} end
    for _, k in ipairs({3, 6}) do routes[#routes + 1] = {up(mid, k)} end
    for _, k in ipairs({4, 6}) do routes[#routes + 1] = {up(here, k), up(spot, k)} end
    local ok, why2, tried = false, "no route", 0
    for _, r in ipairs(routes) do
        local targets, bad = {}, nil
        for _, sp in ipairs(r) do
            local qv, vwhy = ctow.launchQ(a, sp, false)
            if not qv then bad = vwhy break end
            targets[#targets + 1] = qv
        end
        if not bad then
            targets[#targets + 1] = qL
            tried = tried + 1
            ok, why2 = ctow.jointMove(h.q0, targets, h.box, M.current, function(t) C.LOG("LAUNCHPOSE %s", t) end)
            if ok or why2 == "stopped" then break end
            C.LOG("LAUNCHPOSE route %d via: %s", #targets - 1, tostring(why2))
        end
    end
    if not ok then C.LOG("LAUNCHPOSE fail move: %s", tostring(why2)) return false, "can't get there: " .. tostring(why2) end
    local t2 = tiltAfter(h.held)
    C.LOG("LAUNCHPOSE done tilt_after=%s", t2 and string.format("%.1f", t2) or "?")
    if t2 then C.good(string.format("At the launch spot: nose %.1f deg from straight up.", t2)) end
    return true, t2 and string.format("at the launch spot, nose %.1f deg from vertical", t2) or "at the launch spot"
end
function M.launchPose(find) return droneObstacles(function() return launchPoseNow(find) end) end

-- ---------- streaming ----------
local streaming = false
local function streamOn()
    rednet.broadcast({on = true}, C.P .. "stream")
    streaming = true
    C.LOG("DOCK stream on")
end
local function streamOff(wait)
    if not streaming then return end
    rednet.broadcast({on = false}, C.P .. "stream")
    streaming = false
    C.LOG("DOCK stream off")
    if wait then
        local left, deadline = 6, os.clock() + 2
        while left > 0 and os.clock() < deadline do
            local _, m = rednet.receive(C.P .. "sdone", deadline - os.clock())
            if type(m) == "table" then left = left - 1 end
        end
    end
    C.markSync()
end

-- one step of a speed- and acceleration-limited follower toward qT
local function stepToward(qs, vs, qT, dt)
    local nq, nv, done = {}, {}, true
    for j = 1, 6 do
        local e = qT[j] - qs[j]
        local vmax, amax = M.VMAX[j], M.AMAX[j]
        local vd = math.sqrt(2 * amax * math.abs(e))            -- fastest speed that can still stop in time
        if vd > vmax then vd = vmax end
        if e < 0 then vd = -vd end
        local dv = vd - vs[j]
        local lim = amax * dt
        if dv > lim then dv = lim elseif dv < -lim then dv = -lim end
        nv[j] = vs[j] + dv
        nq[j] = qs[j] + nv[j] * dt
        if (e > 0 and nq[j] > qT[j]) or (e < 0 and nq[j] < qT[j]) or math.abs(e) < 0.02 then nq[j], nv[j] = qT[j], 0 end
        if math.abs(qT[j] - nq[j]) > 0.05 then done = false end
    end
    return nq, nv, done
end

-- Let go of a target left attached by `dock ... keep` + q (outside the dock loop):
-- unpower both connectors, wait for them to retract, back the arm out along its connector.
function M.release()
    if M.holding then os.queueEvent("cl6_release") return true end      -- the dock loop does it
    local id = M.kept and M.kept.id
    rednet.broadcast({state = "disarm", id = id}, C.P .. "dock")
    rednet.broadcast({state = "disarm", id = "ee"}, C.P .. "dock")
    M.kept = nil
    sleep(1.5)
    if not C.isPowered() and not C.powerOn() then return false end
    C.sync(1)
    local q0 = {}
    for j = 1, 6 do
        if C.angles[j] == nil then C.err("J" .. j .. " didn't report its angle") return false end
        q0[j] = C.angles[j]
    end
    local _, f = connCentre(q0)
    local home = ctow.leave(q0, f, function() end)
    C.LOG("DOCK release home=%s", tostring(home))
    return home
end

-- ---------- the dock loop ----------
-- ---------- planning a dock ahead (the drone station: dockplan) ----------
-- tr = where the ship's connector WILL be (beacon fields x,y,z, dx,dy,dz, ux,uy,uz).
-- Finds the nearest connector position to it, within 3 blocks, that the arm can reach
-- AND glide straight in to (the same position first, unless opts.avoid - a docking
-- there just failed). opts.pre: then move the arm to its approach pose for it now, so
-- the dock starts gliding as soon as the ship holds still there.
-- Returns {ok, x, y, z, moved (blocks), msg}.
local function offsetsAround(tr, avoid)
    local n = unit({tr.dx, tr.dy, tr.dz}) or {1, 0, 0}
    local up = {0, 1, 0}
    local l = unit(cross(up, n)) or {0, 0, 1}
    local u = cross(n, l)
    local list = {}
    for a = -2, 3 do for b = -2, 2 do for c = -2, 2 do
        local d = math.sqrt(a * a + b * b + c * c)
        if d <= 3.01 and not (avoid and d < 0.5) then
            -- toward the arm (+n) and up first among equals: away from the ground and the hull
            list[#list + 1] = {d = d - 0.01 * a - 0.005 * b, v = add(add(mul(n, a), mul(u, b)), mul(l, c)), len = d}
        end
    end end end
    table.sort(list, function(x, y) return x.d < y.d end)
    return list
end
local function sideInfo()
    rednet.broadcast({}, C.P .. "dockinfo")
    local _, info = rednet.receive(C.P .. "dockinfo_r", 1.5)
    if type(info) == "table" and info.side and M.SIDE_VEC[info.side] then face = M.SIDE_VEC[info.side] return info.side end
    return nil
end
function M.plan(tr, opts)
    opts = opts or {}
    if not sideInfo() then return {ok = false, msg = "the arm's end computer didn't say where its connector is"} end
    if opts.pre and not C.isPowered() and not C.powerOn() then return {ok = false, msg = "no master power"} end
    if C.isPowered() then C.sync(1) end
    local qs = {}
    for j = 1, 6 do qs[j] = (C.angles and C.angles[j]) or 0 end
    addConnector()
    local found, tried = nil, 0
    local ok, err = pcall(function()
        for _, o in ipairs(offsetsAround(tr, opts.avoid)) do
            if tried >= (opts.max or 40) then break end
            local t2 = {}
            for k, v in pairs(tr) do t2[k] = v end
            t2.x, t2.y, t2.z = tr.x + o.v[1], tr.y + o.v[2], tr.z + o.v[3]
            M.wasShort = false
            local q0, short = dockPose(t2, 0, qs)              -- cheap reach test first
            if q0 and not short then
                tried = tried + 1
                local qa = M.glideBranch(t2, 0, M.STAGE, qs)
                if qa then found = {tr = t2, q = qa, off = o} return end
            end
        end
    end)
    if not ok then removeConnector() return {ok = false, msg = "planning failed: " .. tostring(err)} end
    if not found then
        removeConnector()
        return {ok = false, msg = string.format("nowhere within 3 blocks the arm can reach and glide in to (%d reachable tried)", tried)}
    end
    local t2 = found.tr
    local res = {ok = true, x = t2.x, y = t2.y, z = t2.z, moved = found.off.len,
        msg = found.off.len < 0.5 and "ok there"
            or string.format("move %.2f %.2f %.2f", t2.x, t2.y, t2.z)}
    C.LOG("DOCK plan %s (%d tried)%s", res.msg, tried, opts.pre and " - moving to the approach pose" or "")
    if opts.pre then
        local qApp = dockPose(t2, M.STAGE + M.APPROACH, found.q) or found.q
        unwrapNear(qApp, qs)
        local legs = C.planLegs(qs, qApp, {})
        local moved = legs ~= nil
        if legs then
            for _, l in ipairs(legs) do
                local r = C.move({l[1], l[2], l[3], l[4], l[5], l[6]}, {checked = true})
                if not C.isPowered() or not r or next(r) == nil then moved = false break end
            end
        end
        if moved then M.prePlan = {id = tr.id, q = found.q, t = os.clock()}
        else res.msg = res.msg .. " (couldn't move to the approach pose ahead - will from where it is)" end
    end
    removeConnector()
    return res
end

function M.dock(target, gap, opts)
    gap = gap or 0
    opts = opts or {}
    local beaconId = tonumber(target) or (target and M.TARGETS[tostring(target):lower()])
    if target and not beaconId then C.err("dock: no target called '" .. tostring(target) .. "' - use: dock cube|ship") return end
    -- which side of the end computer has the connector?
    local function askSide()
        rednet.broadcast({}, C.P .. "dockinfo")
        local _, info = rednet.receive(C.P .. "dockinfo_r", 1.5)
        return info
    end
    local info = askSide()
    if type(info) ~= "table" then
        -- an old program still running on it: restart it so it loads the docking code
        task("Dock: restarting the end computer...")
        rednet.broadcast({joint = 0}, C.P .. "reboot")
        sleep(4)
        info = askSide()
    end
    if type(info) ~= "table" then
        C.err("The ARM's end computer (90 - the one at the tip of the arm, not the ship) isn't answering.")
        C.say("Check its screen: it needs its ender modem, and Ctrl+R restarts it.")
        return
    end
    local side = info.side
    if side and M.SIDE_VEC[side] then
        face = M.SIDE_VEC[side]
        C.say("Docking connector on the end computer's " .. side .. " side.")
    else
        face = M.SIDE_VEC.front
        C.warn("No docking connector on the end computer - tracking only (its front side aims at the ship).")
    end

    -- find the ship
    task("Dock: listening for the ship's beacon...")
    local first
    local deadline = os.clock() + 4
    while os.clock() < deadline do
        local id, m, p = rednet.receive(nil, deadline - os.clock())
        if (p == C.P .. "track" or p == "ik6_track") and type(m) == "table" and (m.x or m.conns)
           and (not beaconId or m.id == beaconId) then
            first = m break
        end
    end
    if not first then C.err("No beacon heard" .. (beaconId and (" from the " .. nameOf(beaconId) .. " (computer " .. beaconId .. ")") or "") .. " - is its computer on?") return end
    beaconId = first.id
    local multi = #connsOf(first) > 1
    local standoff = M.SPACING + gap
    local DOCK_DIST, UNDOCK_DIST = standoff + 1, standoff + 2.5

    if not C.isPowered() and not C.powerOn() then return end
    C.sync(1)
    local qs = {}
    for j = 1, 6 do
        if C.angles[j] == nil then C.err("J" .. j .. " didn't report its angle") return end
        qs[j] = C.angles[j]
    end
    local vs = {0, 0, 0, 0, 0, 0}
    local lastMsg = first
    local connKey = nil                         -- which of the target's connectors (nil = its only one)
    local lastTr = connByKey(first, connKey)
    local qT, lastS, lastN = nil, nil, nil
    local trNew = true
    local armed, docks, mateHits = false, 0, 0
    local holdOff, dockP = false, nil
    local lastHeard = os.clock()
    local statusText, short = "", nil
    local reported = false
    local unconfirmed = 0
    local blocked = 0
    local lastDistLog
    local prevPos, vel = nil, nil              -- ship connector velocity (blocks/s), smoothed
    local lastChoice = 0
    local actA, actE, actT = {}, {}, {}        -- joints' actual angles / tracking errors (cl6_sang) and when
    local creep = 0                            -- blocks closer than the standoff, while waiting for a latch
    local retargeted, reportName = false, nil
    local ap = nil                             -- metrics for the approach in progress (from arming)
    local dw = datalog.open("dock_" .. nameOf(beaconId), {"t_ms", "phase", "conn", "armed", "mate", "creep",
        "dist", "axial", "lateral", "ang", "dist_act", "axial_act", "lateral_act", "ang_act",
        "ship_x", "ship_y", "ship_z", "nx", "ny", "nz", "vx", "vy", "vz", "yaw", "pitch", "roll",
        "retarget", "updates_s", "q1", "q2", "q3", "q4", "q5", "q6", "a1", "a2", "a3", "a4", "a5", "a6", "track_err_max"})
    dw.note(string.format("start beacon=%d gap=%.2f side=%s", beaconId, gap, tostring(side)))
    C.LOG("DOCK data %s", dw.path)
    -- the arm as it really is: setpoints, with each joint's reported actual angle where fresh
    local function actualQ()
        local q, all, emax = copy(qs), true, 0
        for j = 1, 6 do
            if actA[j] and os.clock() - actT[j] < 0.6 then
                q[j] = qs[j] + sd(qs[j], actA[j])
                emax = math.max(emax, math.abs(actE[j] or 0))
            else all = false end
        end
        return q, all, emax
    end
    local function approachStart(dist)
        ap = {t0 = os.clock(), retargets = 0, reversals = 0, lastAx = nil, lastDir = 0, farT = 0, maxLat = 0,
              maxAng = 0, samples = 0, startDist = dist}
    end
    local msgCount, rate, rateT = 0, 0, os.clock()

    local function shipArm(on)
        rednet.broadcast({state = on and "arm" or "disarm", id = beaconId, conn = connKey}, C.P .. "dock")
        armed = on
        C.LOG("DOCK %s", on and "arm" or "disarm")
    end
    local function status(t, col)
        if t ~= statusText then statusText = t task(t) C.LOG("DOCK status %s", t) end
    end

    C.say(string.format("Docking with the %s (computer %d%s, gap %+.1f). Q stops, space = emergency stop.",
        nameOf(beaconId), beaconId, multi and (", " .. #connsOf(first) .. " connectors") or "", gap))
    C.LOG("DOCK start beacon=%d gap=%.2f side=%s", beaconId, gap, tostring(side))
    M.wasShort = false
    addConnector()
    streamOn()
    local timer = os.startTimer(M.DT)
    local why = nil

    -- Setpoints go out on their own schedule, stepped by real elapsed time, so
    -- a slow pose search never stalls the arm (it keeps heading for the last
    -- target meanwhile).
    local G = {mode = "stage", g = M.STAGE, aborts = 0}
    -- Choose a configuration that can glide straight in before the first move, so the
    -- arm never has to swing from one to another right next to the ship (it can't see
    -- the ship's hull). A pre-planned one (dockplan ... pre) for this target is used as is.
    do
        local pre = M.prePlan
        M.prePlan = nil
        if pre and pre.id == beaconId and os.clock() - pre.t < 600 then
            G.branch = pre.q
            C.LOG("DOCK using the pre-planned stage pose")
        elseif not multi then
            task("Dock: choosing a pose that glides straight in...")
            local qb, bwhy = withConnector(function() return M.glideBranch(lastTr, gap, M.STAGE, qs) end)
            if qb then G.branch = qb C.LOG("DOCK stage pose %.0f %.0f %.0f %.0f %.0f %.0f", qb[1], qb[2], qb[3], qb[4], qb[5], qb[6])
            else C.LOG("DOCK no straight-glide pose yet: %s", tostring(bwhy)) end
        end
    end
    local function streamer()
        local lastStep = os.clock()
        while true do
            local t = os.startTimer(M.DT)
            repeat local _, id = os.pullEvent("timer") until id == t
            local now = os.clock()
            local dt = math.min(now - lastStep, 0.3)
            lastStep = now
            if streaming and G.traj then
                -- a planned glide: every joint follows the timed straight-line path exactly
                local tr = G.traj
                local x = (now - tr.t0) / tr.dt
                local i = math.floor(x) + 1
                if i >= #tr.qs then
                    qs, vs, qT = copy(tr.qs[#tr.qs]), {0, 0, 0, 0, 0, 0}, copy(tr.qs[#tr.qs])
                    G.traj = nil
                else
                    local a, b, f = tr.qs[i], tr.qs[i + 1], x - (i - 1)
                    local nq, nv = {}, {}
                    for j = 1, 6 do nq[j] = a[j] + (b[j] - a[j]) * f nv[j] = (b[j] - a[j]) / tr.dt end
                    qs, vs, qT = nq, nv, copy(nq)
                end
                rednet.broadcast({ts = os.epoch("utc"), q = qs, v = vs}, C.P .. "sp")
            elseif streaming then
                if qT then
                    local nq, nv, done = stepToward(qs, vs, qT, dt)
                    local bad = kin.poseProblem(nq)
                    if bad then
                        blocked = blocked + 1
                        vs = {0, 0, 0, 0, 0, 0}
                        qT = copy(qs)
                        status("BLOCKED: " .. bad)
                        C.LOG("DOCK blocked %s", bad)
                        lastS = nil
                    else
                        qs, vs = nq, nv
                        if not done then blocked = 0 end
                    end
                end
                rednet.broadcast({ts = os.epoch("utc"), q = qs, v = vs}, C.P .. "sp")
            end
        end
    end

    -- stage -> glide state; returns the extra gap to aim for and whether to re-solve now
    local function glideUpdate(ax, lat, ang, speed, dist)
        if dist > standoff + M.STAGE + 3 and G.mode ~= "stage" then G.mode, G.branch = "stage", nil end      -- far off again
        if G.mode == "stage" then
            if (lat > M.GLIDE_LAT or ang > M.GLIDE_ANG) and os.clock() - (G.fix or 0) > 0.5 then
                G.fix = os.clock()                  -- not lined up at the stage: re-solve the stage pose
                return M.STAGE, true
            end
            if G.pauseUntil and os.clock() < G.pauseUntil then return M.STAGE, false end
            if math.abs(ax - M.STAGE) < 0.2 and lat < M.GLIDE_LAT and ang < M.GLIDE_ANG and speed < M.GLIDE_SPEED then
                local v = M.GLIDE_V * (G.aborts >= M.GLIDE_SLOW_AFTER and 0.5 or 1)
                G.mode, G.g, G.S = "glide", ax, {lastTr.x, lastTr.y, lastTr.z}
                G.branch = nil                      -- on the chosen configuration now
                if speed < M.GLIDE_PLAN_SPEED then
                    -- Plan the whole glide as one straight line and time it, so all the joints
                    -- move in step. (Chasing a new target every tick, each joint at its own
                    -- speed limit, bowed the path 0.3-0.9 blocks near poses where J1 and J4
                    -- must turn a lot for a small move - and the glide kept aborting.)
                    local q0 = copy(qs)
                    local qF = dockPose(lastTr, gap - creep, q0)
                    local traj
                    if qF then
                        local t0, tF = ik.tipWorld(q0), ik.tipWorld(qF)
                        local poses, tips, ps = ctow.rotPath(q0, V.sub(tF, t0), t0, function() return {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}} end, nil)
                        G.whyNoPath = not poses and string.format("straight line blocked %.0f%% in: %s", (tonumber(ps) or 0) * 100, tostring(tips)) or nil
                        if poses then
                            -- the last hair: exact final alignment (only if qF is on this configuration)
                            if ik.jointDist(poses[#poses], qF) < 5 then poses[#poses + 1], tips[#tips + 1] = qF, tF end
                            local vmax = M.GLIDE_VMAX * (G.aborts >= M.GLIDE_SLOW_AFTER and 0.5 or 1)
                            traj = ctow.timeProfile(poses, tips, function(d, tot)
                                return M.GLIDE_VMIN + (vmax - M.GLIDE_VMIN) * math.min(1, math.max(0, (tot - d) / M.GLIDE_SLOW))
                            end, 1.5)
                            if not traj then G.whyNoPath = "no timing within the joint speed limits" end
                        end
                    end
                    if not traj then
                        dw.note(string.format("glide plan failed: %s", not qF and "no final dock pose"
                            or (G.whyNoPath or "no straight-line path")))
                        -- another configuration may glide straight in: re-pose to it (a planned
                        -- move) and glide from there. At most once per 3 aborted glides.
                        if (G.branchAt or -99) <= G.aborts - 3 then
                            G.branchAt = G.aborts
                            status("Can't glide straight in from this pose - looking for one that can")
                            local qa, bwhy = M.glideBranch(lastTr, gap - creep, M.STAGE, qs)
                            if qa and ik.jointDist(qa, qs) > 5 then
                                G.branch, G.mode = qa, "stage"
                                dw.note(string.format("re-posing for a straight glide: %.0f %.0f %.0f %.0f %.0f %.0f",
                                    qa[1], qa[2], qa[3], qa[4], qa[5], qa[6]))
                                C.LOG("DOCK repose for a straight glide")
                                status("Re-posing so the glide in is straight")
                                return M.STAGE, true
                            end
                            dw.note("no other configuration glides straight in (" .. tostring(bwhy) .. ") - following instead")
                        end
                    end
                    if traj then
                        G.traj = {qs = traj, t0 = os.clock(), dt = 0.1}
                        G.g = 0
                        dw.note(string.format("glide planned from %.2f (lat %.3f ang %.2f) %d samples (%.1fs)", ax, lat, ang, #traj, (#traj - 1) * 0.1))
                        status("Lined up - gliding straight in")
                        return 0, false, true
                    end
                end
                dw.note(string.format("glide from %.2f (lat %.3f ang %.2f) following the ship", ax, lat, ang))
                status("Lined up - gliding in")
                return G.g, true
            end
            return M.STAGE, false
        end
        local moved = G.S and V.len(V.sub({lastTr.x, lastTr.y, lastTr.z}, G.S)) or 0
        if lat > M.ABORT_LAT or ang > M.ABORT_ANG or (G.traj and moved > 0.2) then
            G.mode, G.traj, G.doneAt = "stage", nil, nil
            M.armRelax = nil
            G.aborts = G.aborts + 1
            dw.note(string.format("glide aborted #%d (lat %.3f ang %.2f ship moved %.2f) - back to the stage", G.aborts, lat, ang, moved))
            if G.aborts >= M.GLIDE_PAUSE_AFTER and G.aborts % M.GLIDE_PAUSE_AFTER == 0 then
                G.pauseUntil = os.clock() + 5
                C.warn(string.format("Gliding in keeps going off line (%d tries) - holding at the stage for 5s.", G.aborts))
            elseif G.aborts == M.GLIDE_SLOW_AFTER then
                C.say("Gliding in at half speed from now on.")
            end
            status("Drifted off line - backing out to line up again")
            return M.STAGE, true
        end
        if G.traj then return 0, false, true end            -- a planned glide is playing
        if G.g == 0 then                                     -- glide done: hold for the latch
            G.doneAt = G.doneAt or os.clock()
            local waited = os.clock() - G.doneAt
            if waited > 1.5 and not M.armRelax then
                M.armRelax = 2
                dw.note(string.format("not armed %.1fs after the glide (axial %.3f lat %.3f ang %.2f) - relaxing the arming limits", waited, ax, lat, ang))
            end
            if waited > 1.5 and os.clock() - (G.refix or 0) > 2 then
                G.refix = os.clock()
                return 0, true                               -- re-solve the final pose (sag, drift)
            end
            return 0, false
        end
        G.g = math.max(0, G.g - M.GLIDE_V * (G.aborts >= M.GLIDE_SLOW_AFTER and 0.5 or 1) * M.DT)
        return G.g, true
    end
    M._G = G

    -- tow mode: carry the latched ship to opts.tow, let go, back out, go home
    local function letGo()
        shipArm(false)
        rednet.broadcast({state = "disarm", id = "ee"}, C.P .. "dock")
        sleep(1.5)                                   -- connectors retract
    end
    local function towAndLeave(via)
        if via ~= "reported" then
            C.warn("No latch was reported, so the ship may not be attached - not towing.")
            letGo()
            M.towFinished = "tow-skipped"
            return
        end
        C.sync(1)
        local q0 = {}
        for j = 1, 6 do q0[j] = C.angles[j] and (qs[j] + sd(qs[j], C.angles[j])) or qs[j] end
        local S0 = {lastTr.x, lastTr.y, lastTr.z}
        local dest = {}
        for i = 1, 3 do
            local v = tostring(opts.tow[i] or "~")
            local rel = v:sub(1, 1) == "~"
            local num = tonumber(rel and v:sub(2) or v) or 0
            dest[i] = rel and (S0[i] + num) or num
        end
        local box, bwhy
        if not opts.nohull then box, bwhy = ctow.hullBox(lastMsg, q0) end
        if box and box.parts then ctow.pruneBox(q0, box) end
        if box and ctow.hullProblem(q0, box) then
            bwhy = "its size estimate already overlaps the arm"
            box = nil
        end
        if box then
            C.say(string.format("Ship estimated as a %.1f x %.1f x %.1f box (mass %.0f) - checked against the arm, ground and obstacles.",
                box.L[1], box.L[2], box.L[3], box.mass))
            local w = box.world
            C.say(string.format("  estimate spans x %.0f..%.0f  y %.0f..%.0f  z %.0f..%.0f (compare with the real ship)", w.lo[1], w.hi[1], w.lo[2], w.hi[2], w.lo[3], w.hi[3]))
            dw.note(string.format("hull box %.1fx%.1fx%.1f mass %.1f x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f", box.L[1], box.L[2], box.L[3], box.mass,
                w.lo[1], w.hi[1], w.lo[2], w.hi[2], w.lo[3], w.hi[3]))
        else
            C.warn("Not checking the ship's own shape (" .. tostring(opts.nohull and "nohull" or bwhy) .. ").")
        end
        dw.note(string.format("tow to %.2f,%.2f,%.2f from %.2f,%.2f,%.2f", dest[1], dest[2], dest[3], S0[1], S0[2], S0[3]))
        local ok, qEnd = ctow.tow({q0 = q0, S0 = S0, dest = dest, free = opts.free, speed = opts.speed,
            profile = M.current, box = box, note = function(t) dw.note(t) end, dockPose = dockPose, tr = lastTr, gap = gap, msg = lastMsg,
            axis = SHOULDER})
        letGo()
        if not C.isPowered() then M.towFinished = "fault" return end
        local _, f = connCentre(qEnd or q0)
        local home = ctow.leave(qEnd or q0, f, function(t) dw.note(t) end)
        if ok then C.good("Towed, let go, and " .. (home and "home." or "stopped short of home."))
        else C.warn("Didn't tow (see above) - let go" .. (home and " and went home." or ".")) end
        C.LOG("DOCK tow ok=%s home=%s", tostring(ok), tostring(home))
        M.towFinished = ok and "towed" or "tow-failed"
    end

    -- keep: hold the latched target (both connectors stay powered) until a release
    -- (`release` typed or from the station: event cl6_release) or q (q leaves it attached)
    local function keepHold(via)
        status(string.format("DOCKED - holding the %s until 'release' (q leaves it attached) | docks %d", nameOf(beaconId), docks))
        C.LOG("DOCK keep via=%s", via)
        dw.note("keep: holding until release")
        M.holding = {id = beaconId, t = os.clock()}
        while true do
            local e, a, b, proto = os.pullEvent()
            -- restart (dr_restart from the drone / station, or `arm restart`): stop holding on but
            -- leave it attached (like q); clarm restarts and takes it back (M.restartReq)
            if e == "rednet_message" and proto == "dr_restart" and a ~= os.getComputerID() and type(b) == "table" then
                M.restartReq = {by = tostring(b.by) .. " " .. tostring(a), id = beaconId}
                C.LOG("DOCK keep: restart asked by %s", M.restartReq.by)
                e, a = "key", keys.q
            end
            -- the station's netWatch is busy running this dock, so its radio
            -- release/stop arrives here directly
            if e == "rednet_message" and proto == C.P .. "cmd" and type(b) == "table" then
                local cmd = type(b.line) == "string" and b.line:match("^%s*(%S+)")
                if cmd == "release" then
                    rednet.send(a, {seq = b.seq, ok = true, msg = "releasing"}, C.P .. "status")
                    e = "cl6_release"
                elseif cmd == "stop" then
                    rednet.send(a, {seq = b.seq, ok = true, msg = "stopping (kept attached)"}, C.P .. "status")
                    e, a = "key", keys.q
                elseif cmd == "restart" then
                    rednet.send(a, {seq = b.seq, ok = true, msg = "restarting (kept attached)"}, C.P .. "status")
                    rednet.broadcast({from = os.getComputerID(), by = "clarm"}, "dr_restart")
                    M.restartReq = {by = "station " .. tostring(a), id = beaconId}
                    e, a = "key", keys.q
                elseif cmd == "orient" or cmd == "launchpose" then
                    -- orient: turn the held ship so its nose points straight up; launchpose [find]:
                    -- move it to the launch spot (the drone before a launch)
                    rednet.send(a, {seq = b.seq, ok = true, msg = cmd == "orient" and "turning" or "moving to the launch spot"}, C.P .. "status")
                    local ok, why
                    if cmd == "orient" then ok, why = M.orient()
                    else
                        local arg = b.line:match("^%s*%S+%s+(%S+)")
                        ok, why = M.launchPose(arg == "find" or (arg == "set" and "set") or nil)
                    end
                    rednet.send(a, {seq = b.seq, done = true, ok = ok and true or false, msg = tostring(why)}, C.P .. "status")
                    status(string.format("DOCKED - holding the %s until 'release' (q leaves it attached) | docks %d", nameOf(beaconId), docks))
                elseif cmd == "dyncal" then
                    -- measure the arm's dynamics with the held ship now (and save them under its name)
                    local nm = b.line:match("^%s*%S+%s+(.-)%s*$")
                    if not nm or nm == "" then nm = reportName or "" end
                    rednet.send(a, {seq = b.seq, ok = nm ~= "", msg = nm ~= "" and "measuring" or "give the name: dyncal <nameplate>"}, C.P .. "status")
                    if nm ~= "" then
                        M.current = calibrate(nm, dw)
                        rednet.send(a, {seq = b.seq, done = true, ok = true, msg = "measured '" .. nm .. "'"}, C.P .. "status")
                        status(string.format("DOCKED - holding the %s until 'release' (q leaves it attached) | docks %d", nameOf(beaconId), docks))
                    end
                end
            end
            if e == "key" and a == keys.q then M.towFinished = "kept" break
            elseif e == "cl6_release" then
                letGo()
                if not C.isPowered() then M.towFinished = "fault" break end
                C.sync(1)
                local q0 = {}
                for j = 1, 6 do q0[j] = C.angles[j] and (qs[j] + sd(qs[j], C.angles[j])) or qs[j] end
                local _, f = connCentre(q0)
                local home = ctow.leave(q0, f, function(t) dw.note(t) end)
                C.good("Let go of the " .. nameOf(beaconId) .. (home and " and backed out." or " (stopped short of backing out)."))
                M.towFinished = "released"
                break
            end
        end
        M.holding = nil
    end

    -- freeze, hold, release, wait for the ship to move away
    local function dockCycle(via, dist)
        streamOff(true)
        vs = {0, 0, 0, 0, 0, 0}
        docks = docks + 1
        -- how did this approach go?
        local S = {lastTr.x, lastTr.y, lastTr.z}
        local n = unit({lastTr.dx, lastTr.dy, lastTr.dz}) or {0, -1, 0}
        local qa, haveAct = actualQ()
        local _, ax, lat, ang = alignment(haveAct and qa or qs, S, n, standoff)
        local tA = ap and (os.clock() - ap.t0) or 0
        C.good(string.format("Docked (%s)! %.1fs from arming, %d corrections, %d back-and-forths, %.1fs too far back",
            via, tA, ap and ap.retargets or 0, ap and ap.reversals or 0, ap and ap.farT or 0))
        C.say(string.format("  at the latch: %+.2f along, %.2f sideways, %.1f deg%s", ax, lat, ang,
            creep > 0 and string.format(" (crept %.1f closer)", creep) or ""))
        C.LOG("DOCKSUM n=%d via=%s t=%.1f corrections=%d reversals=%d far_s=%.1f axial=%.3f lateral=%.3f ang=%.2f creep=%.1f maxlat=%.3f maxang=%.1f",
            docks, via, tA, ap and ap.retargets or 0, ap and ap.reversals or 0, ap and ap.farT or 0, ax, lat, ang, creep,
            ap and ap.maxLat or 0, ap and ap.maxAng or 0)
        datalog.append("docks.csv", {"t_ms", "target", "conn", "via", "approach_s", "corrections", "reversals", "too_far_s",
                "axial", "lateral", "ang_deg", "creep", "max_lateral_close", "max_ang", "ship_speed", "updates_s", "gap"},
            os.epoch("utc"), nameOf(beaconId), connKey, via, tA, ap and ap.retargets, ap and ap.reversals, ap and ap.farT,
            ax, lat, ang, creep, ap and ap.maxLat, ap and ap.maxAng, vel and len(vel) or 0, rate, gap)
        dw.note(string.format("docked via=%s axial=%.3f lateral=%.3f ang=%.2f", via, ax, lat, ang))
        ap = nil
        -- latched for real: measure (or load) the arm's dynamics with this ship on the end
        if via == "reported" and not opts.nocal then
            local name = lastMsg.shipName
            if (not name or name == "") and reportName then name = reportName end
            name = name or ""
            local prof = M.loadProfile(name)
            if prof then
                C.say("Docked dynamics for '" .. name .. "' already measured - loaded.")
                M.current = prof
            else
                M.current = calibrate(name, dw)
            end
        end
        if opts.tow then
            towAndLeave(via)
            return
        end
        if opts.keep then
            keepHold(via)
            return
        end
        status(string.format("DOCKED - holding %ds | docks %d", M.HOLD, docks))
        C.LOG("DOCK docked n=%d via=%s dist=%.2f", docks, via, dist)
        sleep(M.HOLD)
        shipArm(false)
        rednet.broadcast({state = "disarm", id = "ee"}, C.P .. "dock")
        holdOff, dockP = true, {lastTr.x, lastTr.y, lastTr.z}
        mateHits, reported, unconfirmed, creep, reportName = 0, false, 0, 0, nil
        G.mode, G.g, G.traj, G.doneAt = "stage", M.STAGE, nil, nil
        M.armRelax = nil
        C.say(string.format("Released - move the ship %d+ blocks away to dock again.", M.REARM))
        C.sync(1)
        for j = 1, 6 do if C.angles[j] then qs[j] = C.angles[j] end end
        qT = copy(qs)
        lastHeard = os.clock()
        timer = os.startTimer(M.DT)
    end

    -- beacon updates, joints' actual angles, latch reports, joint faults
    -- (split out of the loop below: CC's Lua allows a function only 60 upvalues)
    local lastV2 = -100
    -- Solves yield to let the computer breathe. The usual yield waits for its own event
    -- with a filter, which throws away everything else that arrives meanwhile - while
    -- docking that was most beacon updates and the joints' actual angles (2/s instead of
    -- 20/s during a glide, and a stale mix of joint angles that looked like drift). In
    -- the dock loop, messages are handled as they come and other events kept for later.
    local EVQ = {q = {}, co = nil, fault = false, base = ik.yield}
    local onMessage
    local function dockYield()
        if coroutine.running() ~= EVQ.co then if EVQ.base then return EVQ.base() end return end
        os.queueEvent("cdock_yield")
        while true do
            local ev = table.pack(os.pullEventRaw())
            if ev[1] == "cdock_yield" then return end
            if ev[1] == "terminate" then error("Terminated", 0) end
            if ev[1] == "rednet_message" then
                if onMessage(ev[3], ev[4]) == "fault" then EVQ.fault = true end
            else EVQ.q[#EVQ.q + 1] = ev end
        end
    end
    onMessage = function(m, p)
        -- The cube (65) sends its V1 message (ik6_track: raw GPS, old connector offset)
        -- AND the V2 one (cl6_track: true centre) every update. Taking both made its
        -- position jump 1-2 blocks 20x a second (a "speed" of ~22 blocks/s for a cube
        -- sitting still), so it never glided in. V1 messages only count from a beacon
        -- that isn't sending V2 ones.
        if p == C.P .. "track" and type(m) == "table" and m.id == beaconId then lastV2 = os.clock() end
        if p == "ik6_track" and os.clock() - lastV2 < 2 then return end
        if (p == C.P .. "track" or p == "ik6_track") and type(m) == "table" and m.id == beaconId and (m.x or m.conns) then
            local now = (tonumber(m.ts) or os.epoch("utc")) / 1000
            local c0 = connByKey(m, connKey)
            if prevPos and now > prevPos.t + 0.02 then
                local dt = now - prevPos.t
                local v = {(c0.x - prevPos.x) / dt, (c0.y - prevPos.y) / dt, (c0.z - prevPos.z) / dt}
                if len(v) > 30 then v = {0, 0, 0} end            -- a GPS jump, not motion
                vel = vel and {vel[1] * 0.6 + v[1] * 0.4, vel[2] * 0.6 + v[2] * 0.4, vel[3] * 0.6 + v[3] * 0.4} or v
            end
            prevPos = {x = c0.x, y = c0.y, z = c0.z, t = now}
            ctow.noteShape(m)
            msgCount = msgCount + 1
            lastMsg, trNew, lastHeard = m, true, os.clock()
            lastTr = c0
        elseif p == C.P .. "sang" and type(m) == "table" and m.joint and m.a then
            actA[m.joint], actE[m.joint], actT[m.joint] = m.a, m.err, os.clock()
        elseif (p == C.P .. "docked" or p == "ik6_docked") and type(m) == "table" and m.docked and armed then
            reported = true
            if m.side == "arm" or m.joint == 0 then reportName = m.name end     -- our connector reads the SHIP's name
            dw.note(string.format("latch reported by %s name=%s conn=%s", tostring(m.side or m.joint), tostring(m.name), tostring(m.conn)))
            C.LOG("DOCK report from %s name=%s", tostring(m.side or m.joint), tostring(m.name))
        elseif p == C.P .. "sdone" and type(m) == "table" and streaming then
            streaming = false
            C.powerOff()
            rednet.broadcast({}, C.P .. "stop")
            C.err(string.format("J%s left streaming (%s) - master power off", tostring(m.joint), tostring(m.why)))
            return "fault"
        end
    end

    -- one row of data per tick, the update rate, and the approach metrics
    local function recordTick(dist, S, n)
        if os.clock() - rateT >= 1 then
            rate, msgCount, rateT = msgCount / (os.clock() - rateT), 0, os.clock()
        end
        if os.clock() - (lastDistLog or 0) >= 1 then
            lastDistLog = os.clock()
            C.LOG("DOCK dist=%.2f ship=%.1f,%.1f,%.1f speed=%.2f updates=%.0f/s%s", dist, S[1], S[2], S[3],
                vel and len(vel) or 0, rate, holdOff and " (released)" or (armed and " (armed)" or ""))
        end
        -- data: commanded vs actual alignment, the ship, the arm
        local d1, ax1, lat1, ang1 = alignment(qs, S, n, standoff)
        local qa, haveAct, emax = actualQ()
        local d2, ax2, lat2, ang2
        if haveAct then d2, ax2, lat2, ang2 = alignment(qa, S, n, standoff) end
        local m = lastMsg
        dw.row(os.epoch("utc"), holdOff and "released" or (mateHits >= M.MATE_HITS and "inpos" or (armed and "armed" or "track")),
            connKey, armed, mateHits, creep, d1, ax1, lat1, ang1, d2, ax2, lat2, ang2, S[1], S[2], S[3], n[1], n[2], n[3],
            vel and vel[1], vel and vel[2], vel and vel[3], m.yaw, m.pitch, m.roll, retargeted, rate,
            qs[1], qs[2], qs[3], qs[4], qs[5], qs[6], qa[1], qa[2], qa[3], qa[4], qa[5], qa[6], haveAct and emax or nil)
        retargeted = false
        if ap and not holdOff then
            local ax, lat, ang = ax2 or ax1, lat2 or lat1, ang2 or ang1
            ap.samples = ap.samples + 1
            if dist < DOCK_DIST + M.NEAR_ZONE and ax > 0.4 then ap.farT = ap.farT + M.DT end
            if ax < 1 then ap.maxLat = math.max(ap.maxLat, lat) end      -- sideways while the faces are close
            ap.maxAng = math.max(ap.maxAng, ang)
            if ap.lastAx and math.abs(ax - ap.lastAx) > 0.02 then
                local dir = ax > ap.lastAx and 1 or -1
                if ap.lastDir ~= 0 and dir ~= ap.lastDir then ap.reversals = ap.reversals + 1 end
                ap.lastDir = dir
            end
            ap.lastAx = ax
        end
        return lat1, ang1, ax2 or ax1, lat2 or lat1, ang2 or ang1
    end

    local lastTick = os.clock()
    local function controller()
    EVQ.co = coroutine.running()
    while true do
        if M.towFinished then why = M.towFinished break end
        if EVQ.fault then why = "fault" break end
        local e, a, b, c
        if #EVQ.q > 0 then local ev = table.remove(EVQ.q, 1) e, a, b, c = ev[1], ev[2], ev[3], ev[4]
        else e, a, b, c = os.pullEvent() end
        if e == "key" and a == keys.q then why = "stopped" break
        elseif e == "key" and a == keys.space then
            streaming = false
            C.powerOff()
            rednet.broadcast({}, C.P .. "stop")
            why = "emergency" break
        elseif e == "rednet_message" then
            if onMessage(b, c) == "fault" then why = "fault" break end
        elseif e == "timer" and (a == timer or os.clock() - lastTick > 0.3) then
            -- (a solver that yields can swallow our timer: any timer event late enough
            --  - the streamer's fire every 0.1 s - stands in for it, so we never freeze)
            lastTick = os.clock()
            timer = os.startTimer(M.DT)
            if os.clock() - lastHeard > M.LOST then
                status("LOST the beacon - holding still")
                qT = V.copy(qs)
            end
            local tr = lastTr
            local S = {tr.x, tr.y, tr.z}
            local n = V.unit({tr.dx, tr.dy, tr.dz}) or {0, -1, 0}
            local cc = connCentre(qs)
            local dist = V.len(V.sub(cc, S))
            local lat1, ang1, axA, latA, angA = recordTick(dist, S, n)
            local off, force, busy = glideUpdate(axA, latA, angA, vel and V.len(vel) or 0, dist)

            if holdOff then
                local away = dockP and V.len(V.sub(S, dockP)) or math.huge
                if away > M.REARM and dist > standoff + M.LATCH_SLOP then
                    holdOff, lastS = false, nil
                    C.say(string.format("Ship moved %.1f blocks - docking again", away))
                    C.LOG("DOCK rearm away=%.2f", away)
                    streamOn()
                else
                    status(string.format("RELEASED - move the ship %d+ blocks | docks %d", M.REARM, docks))
                end
            end

            if not holdOff then
                -- arm / disarm the connectors by distance
                local rx = M.armRelax or 1
                if not armed and axA < M.ARM_AT * rx and latA < M.ARM_LAT * rx and angA < M.ARM_ANG * rx then
                    approachStart(dist)
                    dw.note(string.format("armed at %.2f", dist))
                    shipArm(true)
                    rednet.broadcast({state = "arm", id = "ee"}, C.P .. "dock")
                    C.say(string.format("%.1f blocks: connectors armed", dist))
                elseif armed and dist > (standoff + 2.5) then
                    dw.note(string.format("disarmed at %.2f (pulled apart)", dist))
                    shipArm(false)
                    rednet.broadcast({state = "disarm", id = "ee"}, C.P .. "dock")
                end
                if armed and dist <= standoff + M.LATCH_SLOP then mateHits = mateHits + 1 else mateHits, unconfirmed, creep = 0, 0, 0 end

                if reported then
                    dockCycle("reported", dist)
                elseif mateHits >= M.MATE_HITS then
                    -- arrived: wait (still) a moment for the latch report, then trust arrival
                    unconfirmed = unconfirmed + 1
                    if unconfirmed == 1 then qT = V.copy(qs) end                 -- hold still...
                    if unconfirmed > M.LATCH_WAIT / M.DT then
                        dockCycle("arrived", dist)
                    elseif unconfirmed > 10 and unconfirmed % 5 == 0 and creep < M.CREEP_MAX - 1e-6 then
                        -- ...no latch after a second: the faces may be a hair too far apart - creep in
                        creep = creep + M.CREEP_STEP
                        local q = dockPose(tr, gap - creep, V.copy(qs))
                        timer = os.startTimer(M.DT)
                        if q then unwrapNear(q, qs) qT = q end
                        dw.note(string.format("creep %.1f", creep))
                        status(string.format("IN POSITION (%.1f) - no latch yet, %.1f closer", dist, creep))
                    else
                        status(string.format("IN POSITION (%.1f) - latching...", dist))
                    end
                else
                    -- retarget when the ship has moved enough
                    local speed = vel and V.len(vel) or 0
                    local near = dist < (standoff + 1) + M.NEAR_ZONE
                    -- near the ship the deadband stops the arm and the attracting connectors
                    -- dragging each other about; a ship that's genuinely drifting is followed
                    -- more closely instead of in half-block steps
                    local thresh = near and (speed > M.DRIFT and M.DRIFT_THRESH or M.NEAR_THRESH) or M.FAR_THRESH
                    local moved = not lastS or V.len(V.sub(S, lastS)) > thresh or V.dot(n, lastN) < math.cos(math.rad(2))
                    -- gap too wide (the ship drifted off within the deadband): close it.
                    -- Attraction only ever pulls the ship closer, so this can't ratchet.
                    if dist - standoff - off > 0.4 or force then moved = true end
                    if busy then moved = false end                 -- a planned glide is playing: leave it
                    if (trNew or dist - standoff - off > 0.4 or force) and moved then
                        local gEff = gap + off
                        trNew = false
                        local q, sh
                        local from = V.copy(G.branch or qs)         -- the stream keeps moving qs meanwhile
                                                                    -- (G.branch: a configuration chosen to glide straight)
                        -- moving ship: aim where it will be when the arm gets there (a shorter
                        -- lead close in, and only for real drift - never in the final latch)
                        local lead = 0
                        if speed < 6 then
                            if not near and speed > 0.2 then lead = M.LEAD
                            elseif near and speed > M.DRIFT and G.mode == "glide" then lead = M.LEAD_GLIDE
                            elseif near and speed > M.DRIFT and dist > standoff + M.LATCH_SLOP then lead = M.LEAD_NEAR end
                        end
                        if lead > 0 then
                            local t2 = {}
                            for k, v in pairs(tr) do t2[k] = v end
                            t2.x, t2.y, t2.z = tr.x + vel[1] * lead, tr.y + vel[2] * lead, tr.z + vel[3] * lead
                            tr = t2
                        end
                        if multi and not armed and (not qT or blocked > 0 or not lastS
                                or (short and os.clock() - lastChoice > M.RECHOOSE)) then
                            lastChoice = os.clock()
                            -- pick the more convenient connector: reachable first, then least joint travel
                            local best
                            for _, cn0 in ipairs(connsOf(lastMsg)) do
                                local cn = cn0
                                if lead > 0 then
                                    cn = {}
                                    for k, v in pairs(cn0) do cn[k] = v end
                                    cn.x, cn.y, cn.z = cn0.x + vel[1] * lead, cn0.y + vel[2] * lead, cn0.z + vel[3] * lead
                                end
                                local cq, csh = dockPose(cn, gEff, from)
                                if cq then
                                    unwrapNear(cq, from)
                                    local cost = ik.jointDist(from, cq) + (csh and 1000 + csh * 100 or 0) + (cn.key == connKey and -5 or 0)
                                    if not best or cost < best.cost then best = {key = cn.key, q = cq, sh = csh, cost = cost, tr = cn} end
                                end
                            end
                            if best then
                                if best.key ~= connKey then
                                    C.say((connKey and "Switching to the " or "Docking to the ") .. tostring(best.key) .. " connector"
                                        .. (connKey and best.sh == nil and " - it's in reach" or ""))
                                    C.LOG("DOCK connector %s", tostring(best.key))
                                end
                                connKey, tr, q, sh = best.key, best.tr, best.q, best.sh
                                lastTr = tr
                                S, n = {tr.x, tr.y, tr.z}, V.unit({tr.dx, tr.dy, tr.dz}) or n
                            else
                                q, sh = dockPose(tr, gEff, from)
                            end
                        else
                            q, sh = dockPose(tr, gEff, from)
                        end
                        timer = os.startTimer(M.DT)              -- the solver's yields can eat the timer
                        if q then
                            unwrapNear(q, qs)
                            local big = 0
                            for j = 1, 6 do big = math.max(big, math.abs(q[j] - qs[j])) end
                            if big > M.BIG or blocked >= 3 then
                                local direct = blocked >= 3            -- the stream got blocked: plan all the way in
                                blocked = 0
                                -- a reconfiguration: plan it as a checked move, then carry on streaming
                                status(string.format("Planned move (%.0f deg)", big))
                                C.LOG("DOCK planned big=%.0f via %s from %s to %s", big, tostring(M.lastTry),
                                    table.concat({string.format("%.0f %.0f %.0f %.0f %.0f %.0f", table.unpack(qs))}),
                                    table.concat({string.format("%.0f %.0f %.0f %.0f %.0f %.0f", table.unpack(q))}))
                                streamOff(true)
                                -- go to a pose APPROACH blocks back from the ship; streaming closes the rest
                                local qa = not direct and dockPose(tr, gEff + M.APPROACH, q)
                                if qa then unwrapNear(qa, qs) q = qa end
                                local legs = withConnector(function() return C.planLegs(qs, q, {}) end)
                                local ok = legs and true or false
                                if legs then
                                    for _, l in ipairs(legs) do
                                        local r = C.move({l[1], l[2], l[3], l[4], l[5], l[6]}, {checked = true})
                                        if not C.isPowered() or not r or next(r) == nil then ok = false break end
                                    end
                                end
                                C.sync(1)
                                for j = 1, 6 do if C.angles[j] then qs[j] = C.angles[j] end end
                                vs = {0, 0, 0, 0, 0, 0}
                                if not C.isPowered() then why = "fault" return end
                                if not ok then status("No safe way to the new pose - holding") lastS = nil
                                elseif direct then lastS, lastN, qT = S, n, V.copy(qs)
                                else lastS, qT, trNew = nil, V.copy(qs), true end   -- next tick: the real dock pose
                                lastHeard, prevPos, vel = os.clock(), nil, nil   -- beacon messages were dropped while moving
                                streamOn()
                                timer = os.startTimer(M.DT)
                            else
                                qT, lastS, lastN, short = q, S, n, sh
                                retargeted = true
                                if ap and dist < (standoff + 1) + M.NEAR_ZONE then ap.retargets = ap.retargets + 1 end
                                if sh then status(string.format("REACHING - %.1f blocks short, bring the ship closer", sh))
                                else status(string.format("%s %.1f blocks | %.0f updates/s | docks %d", armed and "ARMED, closing in:" or "TRACKING:", dist, rate, docks)) end
                            end
                        else
                            status("Can't reach the ship: " .. tostring(sh))
                            lastS = nil
                        end
                    end
                end

            end
        end
    end
    end

    M.towFinished = nil
    local saved = {ik.yield, kin.yield, M.ctowCtx and M.ctowCtx.yield}
    ik.yield, kin.yield = dockYield, dockYield
    if M.ctowCtx then M.ctowCtx.yield = dockYield end
    local okRun, errRun = pcall(parallel.waitForAny, controller, streamer)
    ik.yield, kin.yield = saved[1], saved[2]
    if M.ctowCtx then M.ctowCtx.yield = saved[3] end
    if not okRun then
        why = "error"
        C.err("Docking error: " .. tostring(errRun))
        C.LOG("DOCK error %s", tostring(errRun))
    end
    removeConnector()

    -- leave: stop streaming, unpower both connectors, leave the arm where it is
    if streaming then
        -- glide to a stop over half a second first
        for _ = 1, 5 do
            for j = 1, 6 do vs[j] = vs[j] * 0.5 qs[j] = qs[j] + vs[j] * M.DT end
            rednet.broadcast({ts = os.epoch("utc"), q = qs, v = vs}, C.P .. "sp")
            sleep(M.DT)
        end
        streamOff(true)
    end
    if why == "kept" then
        -- still holding: both connectors stay powered; `release` lets go later
        M.kept = {id = beaconId, t = os.clock()}
        C.say("Still attached to the " .. nameOf(beaconId) .. " - type release to let go.")
    else
        rednet.broadcast({state = "disarm", id = beaconId}, C.P .. "dock")
        rednet.broadcast({state = "disarm", id = "ee"}, C.P .. "dock")
    end
    C.LOG("DOCK end why=%s docks=%d", tostring(why), docks)
    dw.note(string.format("end why=%s docks=%d", tostring(why), docks))
    dw.close()
    if why == "stopped" then C.good(string.format("Docking stopped (%d dock%s). The arm stays put - type home.", docks, docks == 1 and "" or "s")) end
    C.ui.idle()
end

return M

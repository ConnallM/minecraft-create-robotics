-- est.lua: state estimate from the cc_sable pose (exact, no noise) + GPS anchor.
--
-- Frames: WORLD (Minecraft), PLOT (the drone as built; the Sable pose maps plot -> world),
-- MODEL (the schematic's axes, which the controller uses; model = plot unless the drone
-- was pasted rotated - detected from the gyro bearing's facing). Body q = qPose * Rb.
--
-- Position = the centre of mass (cc_sable's rotationPoint), velocity and body rate by
-- differencing poses one tick apart (one getLogicalPose per tick is all the budget there is).
local V = require("vec")
local E = {}

E.GPS_OFF = {0.969, 1.006, 0.026}  -- these GPS hosts read this much high (measured on the arm)
E.Rb = V.qid()
E.s = nil                            -- latest state
E.comModel = nil                     -- centre of mass, model frame, relative to the computer centre
E.anchorN = 0
E.g = 11
E.p0 = 1.2
E.TICK = 0.05                        -- s: one game tick
E.pressureAt = nil                   -- function(y) -> pressure, from a table read at boot

local prev = nil

-- rotation about +y by multiples of 90 deg that takes `from` onto `to` (both axis-aligned)
function E.yawBetween(from, to)
    for k = 0, 3 do
        local q = V.qaxis({0, 1, 0}, k * math.pi / 2)
        local r = V.qrot(q, from)
        if V.dot(r, to) > 0.99 then return q, k * 90 end
    end
    return V.qid(), 0
end

-- pose table from sublevel.getLogicalPose() -> pos (world, rotation point), q (plot->world)
function E.parsePose(pose)
    if type(pose) ~= "table" or type(pose.position) ~= "table" then return nil end
    local q = V.fromSable(pose.orientation) or V.qid()
    return V.xyz(pose.position), q, pose.rotationPoint and V.xyz(pose.rotationPoint)
end

-- tick update: pose (from the parallel read), clock in seconds (os.clock)
function E.update(pose, t)
    local pos, qp = E.parsePose(pose)
    if not pos then return E.s end
    local q = V.qmul(qp, E.Rb)
    local s = {t = t, p = pos, q = q, qp = qp}
    -- the pose advances in whole game ticks but os.clock is real time: a server hitch stamps one
    -- tick 110 ms and the next two 33 ms (read as 6.8 then 27 b/s at 13.5 - this crashed a flight).
    -- So count ticks: from the clock, and when moving, from how far it went at the last speed.
    local moved = prev and V.len(V.sub(pos, prev.p)) or 0
    local fresh = prev and t > prev.t + 1e-6
    if fresh and moved == 0 and prev.v and V.len(prev.v) > 2 then fresh = false end   -- same tick read twice
    if fresh then
        local n = math.max(1, math.floor((t - prev.t) / E.TICK + 0.5))
        local sp = prev.v and V.len(prev.v) or 0
        if sp > 2 then
            local k = math.floor(moved / (sp * E.TICK) + 0.5)
            if k >= 1 and k <= 6 then n = k end
        end
        local dt = n * E.TICK
        s.dt = dt
        s.v = V.scale(V.sub(pos, prev.p), 1 / dt)
        local dq = V.qmul(q, V.qconj(prev.q))
        s.wW = V.scale(V.qlog(dq), 1 / dt)               -- world-frame body rate
        -- light smoothing on acceleration only (used for learning, not control)
        if prev.v then
            local a = V.scale(V.sub(s.v, prev.v), 1 / dt)
            s.aRaw = a                                    -- for learning (sysid aligns the delay)
            s.a = prev.a and V.lerp(prev.a, a, 0.5) or a
        end
    elseif prev then
        s.v, s.wW, s.a, s.dt = prev.v, prev.wW, prev.a, 0
    end
    s.v = s.v or {0, 0, 0}
    s.wW = s.wW or {0, 0, 0}
    s.vb = V.qrotInv(q, s.v)                             -- body-frame velocity
    s.wb = V.qrotInv(q, s.wW)                            -- body-frame rate
    s.speed = V.len(s.v)
    s.x = V.qrot(q, {1, 0, 0})                           -- nose
    s.y = V.qrot(q, {0, 1, 0})                           -- dorsal
    s.z = V.qrot(q, {0, 0, 1})                           -- right wing
    s.pitch = math.deg(math.asin(V.clamp(s.x[2], -1, 1)))                 -- nose above horizon
    s.heading = (math.deg(math.atan2(s.x[1], -s.x[3])) + 360) % 360       -- nose compass (0 N, 90 E)
    s.belly = (math.deg(math.atan2(-s.y[1], s.y[3])) + 360) % 360         -- belly compass (in a hover)
    -- the way the belly faces at any pitch: pitched over toward the belly (wing flight) the belly
    -- itself points down and its compass is noise, but belly + nose stays level and along it
    s.track = (math.deg(math.atan2(s.x[1] - s.y[1], s.y[3] - s.x[3])) + 360) % 360
    s.pressure = E.pressureAt and E.pressureAt(pos[2]) or E.p0
    prev = s
    E.s = s
    return s
end

-- a model-frame point (computer-relative) in the world
function E.worldOf(pModel)
    local s = E.s
    if not s then return nil end
    local c = E.comModel or {0, 0, 0}
    return V.add(s.p, V.qrot(s.q, V.sub(pModel, c)))
end
function E.worldDir(dModel) return E.s and V.qrot(E.s.q, dModel) end

-- GPS fix (raw gps.locate numbers) -> refine where the computer sits relative to the COM.
-- Only used while slow: a fix taken while moving is a little off.
function E.anchor(gx, gy, gz)
    local s = E.s
    if not (s and gx) then return false end
    if s.speed > 0.3 then return false end
    -- GPS = lower corner of the computer block, + offset; block centre = +0.5 along the BODY axes
    local corner = {gx - E.GPS_OFF[1], gy - E.GPS_OFF[2], gz - E.GPS_OFF[3]}
    local centre = V.add(corner, V.qrot(s.qp, {0.5, 0.5, 0.5}))
    local c = V.qrotInv(s.q, V.sub(s.p, centre))          -- COM relative to the computer, model frame
    if E.comModel and E.anchorN > 0 then
        local w = 1 / math.min(E.anchorN + 1, 10)
        c = V.lerp(E.comModel, c, w)
    end
    E.comModel = c
    E.anchorN = E.anchorN + 1
    return true
end

function E.reset() prev = nil E.s = nil end

return E

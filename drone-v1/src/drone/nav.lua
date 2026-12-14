-- nav.lua: what the drone is doing, and the velocity it wants (for ctl).
--
-- Modes
--   PARKED      props stopped, NOT held: the boot mode, and whenever the connector isn't latched
--   DOCKED      props stopped, the belly connector latched to something (only ever set
--               from the connector's own report - never assumed)
--   PRELAUNCH   on the arm, props spun up open-loop to hover thrust; "ready" once they are
--   LAUNCH      the arm let go: fly clear of it (away from the belly, up), then the mission
--   HOLD        hover at a point (belly heading kept)
--   GOTO        to a point: short hops hover across; long ones climb, cruise the route, slow down
--   ORBIT       circle a point
--   RTH         back to the dock approach point, then DOCKHOLD
--   DOCKHOLD    hover at the dock point, belly toward the arm, stock still: the arm comes to it
--   LATCHED     the arm's connector has us: thrust ramps down open-loop, then DOCKED
--   DESCEND     straight down slowly (emergency)
--   KILL        everything off
-- Failsafes: station silent for LINK_LOST s while flying -> RTH; fuel down to the trip home
-- + reserve -> RTH (N.fuelSecs, from power.lua); something close ahead in
-- cruise -> climb (and stop if very close); too low over ground in cruise -> climb.
local V = require("vec")
local N = {}

N.P = {
    hopMax = 40,            -- blocks: shorter moves are flown in hover
    vHover = 5,             -- b/s hover translation speed
    vCruise = 12,           -- b/s (drone.cfg nav = {vCruise = ..}): past ctl V_hi (9) = fully wing-borne; the sails
                            -- lift ~1/4 of the weight at 12, so the props still carry the rest
    cruiseAltMin = 0,       -- set from cfg (absolute y)
    climbRate = 3,          -- b/s vertical
    decel = 2.5,            -- b/s^2 planned slow-down in cruise
    arrive = 0.6,           -- blocks: "there" in hover
    orbitR = 24,
    turnRate = 0.1,            -- rad/s: fastest the travel direction may swing in an orbit
    vfK = 0.08,             -- vector field: approach gain (1/blocks)
    vfInf = math.rad(60),   -- ...and the largest cut-in angle
    turnR = 20,             -- blocks: switch legs this far before the corner
    launchClear = 8,        -- blocks away from the arm after release
    linkLost = 10,          -- s
    fuelReserve = 90,       -- s of fuel kept on landing (docking, a missed approach)
    fuelLaunch = 240,       -- s of fuel needed to launch
    ttcClimb = 3.0,         -- s to contact ahead: climb
    ttcStop = 1.5,          -- s: stop and climb
    aglMin = 8,             -- blocks above ground in cruise
    dockTol = 0.25,         -- blocks / (b/s): "holding still" for the arm
    spinDown = 3.0,         -- s to ramp thrust to zero once latched
    unlatchGrace = 1.0,     -- s without a latch before DOCKED drops to PARKED
    pushBack = 0.05,        -- blocks: shoved tail-first this far on the arm during spin-up = thrust backwards
}

N.mode = "PARKED"
N.connected = nil           -- what the belly connector is latched to (hw), nil = nothing
N.unlatchT = nil
N.t0 = 0
N.goal = nil                -- {x, y, z}
N.after = nil               -- what to do on arrival: "HOLD" | "ORBIT" | "DOCKHOLD"
N.path = nil                -- list of waypoints (cruise)
N.leg = 1
N.phase = nil               -- GOTO sub-phase: "climb" | "cruise" | "approach" | "hop"
N.holdP = nil
N.holdBelly = nil
N.orbit = nil               -- {c = {x,y,z}, r, dir}
N.cfg = nil
N.ready = false             -- PRELAUNCH: props at speed / DOCKHOLD: steady
N.propsBackwards = nil      -- PRELAUNCH found props pushing the wrong way: {i, ...} (drone.lua flips their sign)
N.abortMsg = nil            -- why the last launch was stopped (telemetry, for the station)
N.status = ""
N.planVersion = 0

local log = function() end
local MAP = nil

function N.init(cfg, logger, map)
    N.cfg = cfg
    log = logger or log
    MAP = map
    for k, v in pairs(cfg.nav or {}) do N.P[k] = v end
end

local function setMode(m, why)
    if m ~= N.mode then
        log("MODE", "%s -> %s%s", N.mode, m, why and (" (" .. why .. ")") or "")
        N.mode, N.t0, N.ready = m, os.clock(), false
        -- caught by the arm (or killed): the route that got us here is done. Left set, the
        -- next launch "resumed" it (a recover's dock approach -> straight back to DOCKHOLD).
        -- A goal given while docked (flown after launch) is set after this, so it stays.
        if m == "LATCHED" or m == "KILL" then N.goal, N.path, N.phase, N.after = nil, nil, nil, nil end
    end
end
N.setMode = setMode

local function horiz(a) return {a[1], 0, a[3]} end
local function hdist(a, b) local dx, dz = b[1] - a[1], b[3] - a[3] return math.sqrt(dx * dx + dz * dz) end
local function compassOf(v) return (math.deg(math.atan2(v[1], -v[3])) + 360) % 360 end
local function compassVec(deg) local r = math.rad(deg) return {math.sin(r), 0, -math.cos(r)} end
-- A tail-sitter goes wing-borne by pitching its nose toward the way it flies. The wing sails
-- lift on their dorsal side only: with the BELLY facing the way to go, that pitch brings the
-- dorsal up; facing away, it ends upside down (the orbit crash). So anything flown fast keeps
-- the belly toward its travel direction (horizontal), else `fallback`.
local function travelBelly(d, fallback)
    if not d or math.sqrt(d[1] * d[1] + d[3] * d[3]) < 0.5 then return fallback end
    return compassOf(d)
end
N.travelBelly = travelBelly

-- Where to dock: the saved dock point, or one the arm asked for (dockat: the arm
-- couldn't reach the saved one, or a docking there failed). nil = none set.
N.dockAt = nil
function N.dockPoint()
    if N.dockAt then return N.dockAt end
    return N.cfg.home and N.cfg.home.dock
end
-- the belly connector's world pose when hovering at the dock point (from setdock), or nil
function N.dockConn()
    local h, d = N.cfg.home, N.dockPoint()
    if not (h and d and h.connOff and h.connDir) then return nil end
    return V.add(d, h.connOff), h.connDir
end

-- ------------------------------------------------------------------ commands
-- returns ok, message
function N.command(c, s)
    local cmd = c.cmd
    local here = s and s.p
    if cmd == "kill" then setMode("KILL", "command") return true, "killed" end
    if cmd == "reset" or cmd == "unkill" then
        -- out of KILL with everything still off: PARKED, or DOCKED if the connector is latched
        -- (the same as after a reboot). Then station 'dock' / 'launch' work again.
        if N.mode ~= "KILL" then return false, "not killed (" .. N.mode .. ")" end
        setMode(N.connected and "DOCKED" or "PARKED", "reset")
        return true, "reset: " .. N.mode .. " (props off)"
    end
    if cmd == "hold" or cmd == "hover" then
        if not here then return false, "no position" end
        N.holdP = c.x and {c.x, c.y or here[2], c.z} or V.copy(here)
        N.holdBelly = c.belly or (s and s.belly)
        setMode("HOLD", "command")
        return true, string.format("holding at %.0f %.0f %.0f", N.holdP[1], N.holdP[2], N.holdP[3])
    end
    if cmd == "goto" or cmd == "fly" or cmd == "orbit" then
        if not (c.x and c.z) then return false, "need x z" end
        if N.mode == "DOCKED" or N.mode == "PARKED" or N.mode == "PRELAUNCH" or N.mode == "LATCHED" then
            -- remembered: flown after launch
            N.goal = {c.x, c.y, c.z}
            N.after = cmd == "orbit" and "ORBIT" or "HOLD"
            N.orbitR = c.r
            -- the centre is the goal itself here (no position to pick the entry point from)
            N.orbitC = cmd == "orbit" and {c.x, c.y, c.z} or nil
            return true, "will go after launch"
        end
        N.goal = {c.x, c.y, c.z}
        N.after = cmd == "orbit" and "ORBIT" or "HOLD"
        N.orbitR = c.r
        N.orbitC = nil
        if cmd == "orbit" and here then
            -- fly to the nearest point on the circle, then go round
            local r = c.r or N.P.orbitR
            N.orbitC = {c.x, c.y or here[2], c.z}
            local d = V.unit(horiz(V.sub(here, N.orbitC)), {1, 0, 0})
            N.goal = {c.x + d[1] * r, c.y, c.z + d[3] * r}
        end
        N.path, N.phase = nil, nil
        setMode("GOTO", cmd)
        return true, string.format("going to %.0f %s %.0f", c.x, c.y and string.format("%.0f", c.y) or "auto", c.z)
    end
    if cmd == "rth" or cmd == "home" or cmd == "abort" or cmd == "dock" then
        local d = N.dockPoint()
        if not d then return false, "no dock point set (setdock)" end
        if N.mode == "DOCKED" then return false, "already docked" end
        if N.mode == "PARKED" then return false, "parked, not flying (dock it: station 'dock')" end
        -- come in from the side away from the arm: the approach point is in front of the
        -- belly's opposite (the arm reaches out on the belly side)
        local bv = compassVec(N.cfg.home.belly or 0)
        N.goal = {d[1] - bv[1] * 12, d[2], d[3] - bv[3] * 12}
        N.after = "DOCKHOLD"
        N.path, N.phase = nil, nil
        setMode("GOTO", cmd)
        return true, "returning to the dock point"
    end
    if cmd == "launch" then
        if N.mode ~= "DOCKED" then
            return false, N.mode == "PARKED" and "not docked: the belly connector isn't latched (station 'dock' first)"
                or ("not docked (" .. N.mode .. ")")
        end
        if N.fuelSecs and N.fuelSecs < N.P.fuelLaunch and not c.force then
            return false, string.format("fuel for %.0f s only (need %d; 'launch force' to go anyway)", N.fuelSecs, N.P.fuelLaunch)
        end
        N.launchP0 = here and V.copy(here)
        N.rotPrev, N.rotSteadyT, N.ready = nil, nil, false
        N.abortMsg = nil
        if s and s.pitch and s.pitch < 80 then
            return false, string.format("nose %.0f deg off vertical - the arm turns it up first (station launch does: arm orient)", 90 - s.pitch)
        end
        setMode("PRELAUNCH", "command")
        return true, "spinning up"
    end
    if cmd == "descend" then setMode("DESCEND", "command") return true, "descending" end
    if cmd == "setdock" then
        if not (s and here) then return false, "no position" end
        N.cfg.home = N.cfg.home or {}
        N.cfg.home.dock = c.x and {c.x, c.y, c.z} or V.copy(here)
        N.cfg.home.belly = c.belly or s.belly
        -- where the belly connector is from here (the arm plans its dock from it); kept from
        -- the last setdock when the point is typed in
        if c.connP and not c.x then
            N.cfg.home.connOff = V.sub(c.connP, N.cfg.home.dock)
            N.cfg.home.connDir = V.copy(c.connD)
        end
        N.dockAt = nil
        return true, string.format("dock point %.1f %.1f %.1f belly %.0f", N.cfg.home.dock[1], N.cfg.home.dock[2],
            N.cfg.home.dock[3], N.cfg.home.belly), "save"
    end
    if cmd == "dockat" then
        -- dock with the belly connector at x y z (the arm's choice) instead; "dockat home" = the saved point
        local h = N.cfg.home
        if c.home or not c.x then N.dockAt = nil return true, "docking at the saved dock point" end
        if not (h and h.connOff) then return false, "no connector offset: setdock while docked first" end
        N.dockAt = {c.x - h.connOff[1], c.y - h.connOff[2], c.z - h.connOff[3]}
        return true, string.format("docking with the connector at %.1f %.1f %.1f (hover %.1f %.1f %.1f)", c.x, c.y, c.z,
            N.dockAt[1], N.dockAt[2], N.dockAt[3])
    end
    if cmd == "docked" then
        if not N.connected then return false, "the connector isn't latched - not docked" end
        setMode("DOCKED", "told") return true, "docked (connector " .. tostring(N.connected) .. ")"
    end
    return false, "unknown command " .. tostring(cmd)
end

-- ------------------------------------------------------------------ guidance helpers
local function hoverTo(s, target, belly, vmax)
    local d = V.sub(target, s.p)
    local dist = V.len(d)
    -- slow down in time: v = sqrt(2 a d), and proportional near the end
    local v = math.min(vmax or N.P.vHover, math.sqrt(2 * 2.0 * dist), 0.9 * dist)
    local vc = dist > 1e-3 and V.scale(d, v / dist) or {0, 0, 0}
    vc[2] = V.clamp(vc[2], -N.P.climbRate, N.P.climbRate)
    return {vcmd = vc, belly = belly, hold = dist < 3, target = target}
end

-- straight leg a -> b at cruise: vector field + altitude hold + speed for the slow-down
local function legField(s, a, b, alt, vmax)
    local t = horiz(V.sub(b, a))
    local L = V.len(t)
    if L < 1e-3 then return {0, 0, 0}, 0 end
    t = V.scale(t, 1 / L)
    local n = {-t[3], 0, t[1]}                        -- left of the track
    local r = horiz(V.sub(s.p, a))
    local along = V.dot(r, t)
    local e = V.dot(r, n)                             -- + = left of track
    local chi = -N.P.vfInf * (2 / math.pi) * math.atan(N.P.vfK * e)
    local dir = V.add(V.scale(t, math.cos(chi)), V.scale(n, math.sin(chi)))
    local vy = V.clamp(0.5 * (alt - s.p[2]), -N.P.climbRate, N.P.climbRate)
    return {dir[1] * vmax, vy, dir[3] * vmax}, L - along
end

-- forward look (cruise): optical sensors -> time to contact; returns extra climb, speed cap
local function lookAhead(s, sens)
    if not sens or s.speed < 3 then return 0, nil end
    local nearest = nil
    for _, k in ipairs({"fwd_left", "fwd_nose", "fwd_right"}) do
        local d = sens[k]
        if d and (not nearest or d < nearest) then nearest = d end
    end
    local climb, cap = 0, nil
    if nearest then
        local ttc = nearest / math.max(s.speed, 1)
        if ttc < N.P.ttcStop then climb, cap = N.P.climbRate, 0
        elseif ttc < N.P.ttcClimb then climb, cap = N.P.climbRate, N.P.vCruise * 0.6 end
        if climb > 0 then N.status = string.format("obstacle %.0f ahead (%.1fs)", nearest, ttc) end
    end
    local dn = sens.down
    if dn and dn < N.P.aglMin and s.pitch < 45 then
        climb = math.max(climb, N.P.climbRate)
        N.status = string.format("low: %.0f above ground", dn)
    end
    return climb, cap
end

-- ------------------------------------------------------------------ the step
-- s = est state, sens = optical distances by role (false = clear), hwS = hw.state,
-- returns ref (closed loop) or nil, open = {rpm, el} (open loop) and planChanged
function N.step(s, sens, hwS, rpmHover)
    local P = N.P
    local m = N.mode
    local connected = hwS and hwS.connected
    N.connected = connected
    N.status = ""

    -- docked = the connector says so: PARKED <-> DOCKED follow the latch (both props off)
    if m == "PARKED" and connected then
        log("LATCH", "connector holds %s", tostring(connected))
        setMode("DOCKED", "connector latched") m = N.mode
    elseif m == "DOCKED" then
        if connected then N.unlatchT = nil
        else
            N.unlatchT = N.unlatchT or os.clock()
            if os.clock() - N.unlatchT > P.unlatchGrace then
                N.unlatchT = nil
                setMode("PARKED", "connector let go") m = N.mode
            end
        end
    end

    -- failsafe: lost the station while flying
    local flying = (m == "LAUNCH" or m == "HOLD" or m == "GOTO" or m == "ORBIT" or m == "DESCEND")
    if flying and N.linkAge and N.linkAge > P.linkLost and N.after ~= "DOCKHOLD" and N.dockPoint() then
        log("FAILSAFE", "station silent %.0fs - returning", N.linkAge)
        N.command({cmd = "rth"}, s)
        m = N.mode
    end
    -- failsafe: fuel for the way home (cruise at 60% of vCruise) + reserve
    N.fuelNeed = nil
    local dp = N.dockPoint()
    if s and N.fuelSecs and dp then
        N.fuelNeed = hdist(s.p, dp) / (P.vCruise * 0.6) + math.abs(s.p[2] - dp[2]) / P.climbRate + P.fuelReserve
        if flying and N.after ~= "DOCKHOLD" and N.fuelSecs < N.fuelNeed * 1.2 then
            log("FAILSAFE", "fuel %.0fs left, %.0fs needed to get home - returning", N.fuelSecs, N.fuelNeed)
            N.command({cmd = "rth"}, s)
            m = N.mode
        end
    end

    if m == "DOCKED" or m == "PARKED" or m == "KILL" then return nil, {rpm = {0, 0}, el = {0, 0}, off = true} end

    if m == "PRELAUNCH" then
        -- the arm holds us nose-up: spin to hover thrust open-loop, report ready
        local el = os.clock() - N.t0
        local frac = V.clamp(el / 3, 0, 1)
        local r = rpmHover * frac
        -- thrust the wrong way? The arm holds us but gives a little, so props pushing backwards
        -- shove us tail-first; the gyro may also say so per prop. Checked before "ready",
        -- since the station lets go on ready.
        if frac >= 0.5 then
            local rev = {}
            for i = 1, 2 do if hwS and hwS.props[i].thrustBack then rev[#rev + 1] = i end end
            local push = (s and N.launchP0) and V.dot(V.sub(s.p, N.launchP0), s.x) or 0
            if #rev == 0 and push < -P.pushBack then rev = {1, 2} end
            if #rev > 0 then
                N.propsBackwards = rev
                N.abortMsg = string.format("prop %s thrust backwards (pushed %.2f tail-first): sign flipped, launch again",
                    table.concat(rev, "+"), -push)
                log("LAUNCH", "%s", N.abortMsg)
                setMode(connected and "DOCKED" or "PARKED", "thrust backwards")
                return nil, {rpm = {0, 0}, el = {0, 0}, off = true}
            end
        end
        -- ready = full command sent and both props have stopped speeding up. The gyro's
        -- getRotationSpeed is not the shaft rpm (in game it reads 0.3x the RSC's speed), so
        -- compare it with itself, not with r.
        local rot1 = math.abs(hwS and hwS.props[1].rpm or r)
        local rot2 = math.abs(hwS and hwS.props[2].rpm or r)
        local now = os.clock()
        local pr = N.rotPrev
        if not pr or math.abs(rot1 - pr[1]) > 0.3 or math.abs(rot2 - pr[2]) > 0.3 then
            N.rotPrev = {rot1, rot2} N.rotSteadyT = now
        end
        local turning = rot1 > 0.05 * r and rot2 > 0.05 * r and math.abs(rot1 - rot2) < 0.1 * math.max(rot1, rot2)
        local was = N.ready
        N.ready = frac >= 1 and turning and now - (N.rotSteadyT or now) >= 0.5
        if N.ready and not was then
            log("LAUNCH", "props steady: cmd %.0f rpm, gyro reads %.1f / %.1f (x%.2f)", r, rot1, rot2, (rot1 + rot2) / (2 * r))
        end
        N.status = N.ready and "ready - release me" or string.format("spinning up %.0f%%", frac * 100)
        if not connected and el > 1 and s then
            log("LAUNCH", "released at %.1f %.1f %.1f", s.p[1], s.p[2], s.p[3])
            N.launchFrom = V.copy(s.p)
            N.launchAway = V.scale(V.unit(horiz(V.scale(s.y, 1)), {0, 0, 0}), 1)   -- dorsal = away from the arm
            setMode("LAUNCH", "released")
        else
            return nil, {rpm = {r, r}, el = {0, 0}}
        end
        m = N.mode
    end

    if m == "LATCHED" then
        local f = 1 - V.clamp((os.clock() - N.t0) / P.spinDown, 0, 1)
        if f <= 0 then setMode(connected and "DOCKED" or "PARKED", "spun down") return nil, {rpm = {0, 0}, el = {0, 0}, off = true} end
        N.status = string.format("latched, thrust %.0f%%", f * 100)
        return nil, {rpm = {rpmHover * f, rpmHover * f}, el = {0, 0}}
    end

    if not s then return nil, {rpm = {0, 0}, el = {0, 0}} end

    -- latched by the arm while hovering for it
    if connected and (m == "DOCKHOLD" or m == "HOLD") then
        log("LATCH", "connector holds %s", tostring(connected))
        setMode("LATCHED", "connector")
        return nil, {rpm = {rpmHover, rpmHover}, el = {0, 0}}
    end

    if m == "LAUNCH" then
        local tgt = V.add(V.add(N.launchFrom, V.scale(N.launchAway, P.launchClear)), {0, 4, 0})
        local ref = hoverTo(s, tgt, s.belly, 3)
        if V.dist(s.p, tgt) < 1.0 then
            if N.goal then N.path, N.phase = nil, nil setMode("GOTO", "launched")
            else N.holdP, N.holdBelly = V.copy(s.p), s.belly setMode("HOLD", "launched") end
        end
        N.status = "clearing the arm"
        return ref
    end

    if m == "HOLD" then
        N.holdP = N.holdP or V.copy(s.p)
        local ref = hoverTo(s, N.holdP, N.holdBelly)
        N.status = string.format("hold %.1f off", V.dist(s.p, N.holdP))
        return ref
    end

    if m == "DESCEND" then
        N.status = "descending"
        return {vcmd = {0, -1.0, 0}, belly = s.belly}
    end

    if m == "DOCKHOLD" then
        local d = N.dockPoint()
        local ref = hoverTo(s, d, N.cfg.home.belly, 2)
        ref.amax = 3
        local off = V.dist(s.p, d)
        N.ready = off < P.dockTol and s.speed < P.dockTol
        N.status = string.format("dock hold %.2f off %.2f b/s%s", off, s.speed, N.ready and " - steady" or "")
        return ref
    end

    if m == "ORBIT" then
        local o = N.orbit
        local r = horiz(V.sub(s.p, o.c))
        local rl = V.len(r)
        local radial = rl > 1e-3 and V.scale(r, 1 / rl) or {1, 0, 0}
        local tang = {-radial[3] * o.dir, 0, radial[1] * o.dir}
        -- ~4 b/s^2 sideways, and no faster round than the belly can follow (turning about the
        -- nose is slow: ~7 deg/s in game), or the wing-borne drone ends up flying sideways
        local spd = math.min(P.vCruise, math.sqrt(4 * o.r), P.turnRate * o.r)
        local corr = V.clamp((o.r - rl) * 0.15, -0.8, 0.8)
        local dir = V.unit(V.add(tang, V.scale(radial, corr)))
        local vy = V.clamp(0.5 * (o.c[2] - s.p[2]), -P.climbRate, P.climbRate)
        local climb, cap = lookAhead(s, sens)
        if cap then spd = math.min(spd, cap) end
        N.status = string.format("orbit r=%.0f (%.0f)", o.r, rl)
        return {vcmd = {dir[1] * spd, vy + climb, dir[3] * spd}, belly = travelBelly(dir, s.belly),
                aff = V.scale(radial, -spd * spd / math.max(o.r, 1))}
    end

    if m == "GOTO" then
        local g = N.goal
        local gy = g[2]
        local dist = hdist(s.p, g)
        local changed = false
        if not N.phase then
            if dist < P.hopMax then
                N.phase = "hop"
            else
                local alt = MAP and MAP.cruiseAlt(s.p, g, math.max(P.cruiseAltMin, s.p[2], gy or -1e9)) or math.max(P.cruiseAltMin, s.p[2])
                local path, how = nil, "direct"
                if MAP then path, how = MAP.route(s.p, g, alt) end
                if not path then
                    log("PLAN", "%s - climbing 16 and going straight", tostring(how))
                    alt = alt + 16
                    path = {{g[1], alt, g[3]}}
                end
                N.path, N.leg, N.alt = path, 1, alt
                N.legFrom = {s.p[1], alt, s.p[3]}
                N.phase = "climb"
                changed = true
                N.planVersion = N.planVersion + 1
                log("PLAN", "%s alt=%.0f legs=%d dist=%.0f", how, alt, #path, dist)
            end
        end
        if N.phase == "hop" then
            local tgt = {g[1], gy or s.p[2], g[3]}
            local ref = hoverTo(s, tgt, s.belly, P.vHover)
            if V.dist(s.p, tgt) < P.arrive and s.speed < 0.5 then N.arrived(s, tgt) end
            N.status = string.format("hop %.0f to go", V.dist(s.p, tgt))
            return ref, nil, changed
        end
        if N.phase == "climb" then
            local tgt = {s.p[1], N.alt, s.p[3]}
            N.climbFrom = N.climbFrom or V.copy(s.p)
            -- turn the belly toward the first leg while climbing: cruise starts lined up
            local ref = hoverTo(s, {N.climbFrom[1], N.alt, N.climbFrom[3]},
                travelBelly(V.sub(N.path[1], s.p), s.belly), P.climbRate)
            if math.abs(s.p[2] - N.alt) < 2 then N.phase, N.climbFrom = "cruise", nil N.legFrom = {s.p[1], N.alt, s.p[3]} end
            N.status = string.format("climbing to %.0f", N.alt)
            return ref, nil, changed
        end
        if N.phase == "cruise" then
            local a = N.leg == 1 and N.legFrom or N.path[N.leg - 1]
            local b = N.path[N.leg]
            local last = N.leg == #N.path
            local endY = last and (gy or N.alt) or N.alt
            -- remaining distance to the goal along the route
            local rem = hdist(s.p, b)
            for i = N.leg + 1, #N.path do rem = rem + hdist(N.path[i - 1], N.path[i]) end
            local vmax = P.vCruise
            local stopD = rem - 6
            vmax = math.min(vmax, math.sqrt(2 * P.decel * math.max(stopD, 0)) + 2)
            local climb, cap = lookAhead(s, sens)
            if cap then vmax = math.min(vmax, cap) end
            if climb > 0 then N.alt = math.max(N.alt, s.p[2] + 4) end
            local vc, toGo = legField(s, a, b, N.alt, vmax)
            vc[2] = vc[2] + climb
            if not last and toGo < P.turnR then N.leg = N.leg + 1 end
            if last and (rem < 8 or (vmax < 4 and rem < 20)) then
                N.phase = "approach"
                -- a tail-sitter slows down belly-first: keep the belly where it is pointing now
                N.apBelly = s.speed > 2 and compassOf(s.v) or s.belly
            end
            N.status = string.format("cruise leg %d/%d, %.0f to go at %.0f", N.leg, #N.path, rem, vmax)
            return {vcmd = vc, belly = travelBelly(V.sub(b, a), s.belly)}, nil, changed
        end
        if N.phase == "approach" then
            local tgt = {g[1], gy or N.alt, g[3]}
            local nearEnd = V.dist(s.p, tgt) < 6 and s.speed < 3
            local belly = (N.after == "DOCKHOLD" and nearEnd) and N.cfg.home.belly or (N.apBelly or s.belly)
            local ref = hoverTo(s, tgt, belly, P.vHover)
            if V.dist(s.p, tgt) < P.arrive and s.speed < 0.5 then N.arrived(s, tgt) end
            N.status = string.format("approach %.1f to go", V.dist(s.p, tgt))
            return ref, nil, changed
        end
    end
    return {vcmd = {0, 0, 0}, belly = s.belly}
end

function N.arrived(s, at)
    log("ARRIVE", "%.1f %.1f %.1f next=%s", at[1], at[2], at[3], tostring(N.after))
    if N.after == "ORBIT" then
        local c = N.orbitC or at
        N.orbit = {c = {c[1], at[2], c[3]}, r = N.orbitR or N.P.orbitR, dir = 1}
        setMode("ORBIT", "arrived")
    elseif N.after == "DOCKHOLD" then
        setMode("DOCKHOLD", "arrived")
    else
        N.holdP, N.holdBelly = V.copy(at), s.belly
        setMode("HOLD", "arrived")
    end
    N.path, N.phase = nil, nil
end

return N

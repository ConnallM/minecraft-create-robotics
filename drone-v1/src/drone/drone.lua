-- drone.lua: the flight computer.   drone [setup | bench props | bench elevons]
--
-- Every game tick: one sublevel.getLogicalPose() (a main-thread call, so it costs the tick)
-- runs side by side with every actuator write queued last tick - they all land in the same
-- tick. Then: estimate -> nav -> controller -> queue the writes -> learn -> radio -> log.
-- Commands come from the station (dr_cmd) or the keyboard; both go through runCommand.
package.path = "/?.lua;/?/init.lua;" .. package.path
local V = require("vec")
local WING_TURN_LEAD = 25     -- deg: belly asked this far ahead of where it is while turning to the travel direction
local WING_LINEUP_DEG = 30    -- deg: belly within this of the travel direction before speeding up to wing flight
local WING_LINEUP_V = 0.3     -- b/s horizontal while lining up (turn on the spot: in game a 180 took 25 s)
local WING_LOST_DEG = 60      -- deg: wing-borne belly this far off the travel direction -> slow down, line up again
local HOVER_VMAX = 3.5      -- b/s horizontal, below ctl V_lo (4): no wing blend unless cfg.wingFlight
local hw = require("hw")
local A = require("aero")
local E = require("est")
local C = require("ctl")
local N = require("nav")
local MAP = require("map")
local K = require("link")
local G = require("log")
local SID = require("sysid")
local PW = require("power")

local CFG_FILE = "drone.cfg"
local D = {running = true, cfg = nil, model = nil, tick = 0, learn = true, last = {}, screen = {},
           tele = 0, obsT = 0, saveT = 0, dockArm = false, latched = nil, fw = nil, lastMode = nil,
           msgs = {}, late = 0}

local function ev(kind, fmt, ...) return G.ev(kind, fmt, ...) end
-- props stopped and not flying: parked (not held) or docked (connector latched)
local function idle() return N.mode == "DOCKED" or N.mode == "PARKED" end
local function say(fmt, ...)
    local t = select("#", ...) > 0 and string.format(fmt, ...) or fmt
    table.insert(D.msgs, t)
    if #D.msgs > 6 then table.remove(D.msgs, 1) end
end

-- ------------------------------------------------------------------ config
local function loadCfg()
    if not fs.exists(CFG_FILE) then return {} end
    local h = fs.open(CFG_FILE, "r")
    local t = textutils.unserialise(h.readAll() or "")
    h.close()
    return type(t) == "table" and t or {}
end
local function saveCfg()
    local c = D.cfg
    c.params = {kT = A.params.kT, kA = A.params.kA, kv = A.params.kv, kD = A.params.kD, learned = true}
    c.comModel = E.comModel
    local h = fs.open(CFG_FILE, "w")
    h.write(textutils.serialise(c))
    h.close()
    ev("CFG", "saved kT=%.3f kA=%.3f", A.params.kT, A.params.kA)
end
D.saveCfg = saveCfg

-- elevon zero from the model: the bearing angle that lays each elevon's sails flat (normal
-- along +-dorsal), so a flat-built elevon has zero 0 and a forward-facing one +-90
local function elevonZeros(model)
    local z = {0, 0}
    for _, srf in ipairs(model.surfaces or {}) do
        local side = srf.hinge[3] < 0 and 1 or 2
        local n
        for _, s in ipairs(model.sails) do if s.body == srf.name then n = s.n break end end
        if n then
            local best, bestA = -1, 0
            for a = -180, 180, 5 do
                local r = V.qrot(V.qaxis(srf.axis, math.rad(a)), n)
                -- flat (normal on the dorsal axis) and the sails trailing (behind the hinge)
                local trail = 0
                for _, s in ipairs(model.sails) do
                    if s.body == srf.name then
                        local rel = V.qrot(V.qaxis(srf.axis, math.rad(a)), V.sub(s.pos, srf.hinge))
                        trail = trail + (rel[1] < -0.1 and 1 or 0)
                    end
                end
                local score = math.abs(r[2]) * 10 + trail - math.abs(a) / 1000
                if score > best then best, bestA = score, a end
            end
            z[side] = bestA
        end
    end
    return z
end

-- ------------------------------------------------------------------ boot
local function boot()
    D.cfg = loadCfg()
    local ok, model = pcall(dofile, "model.lua")
    if not ok then error("model.lua missing - copy it from drone-v1/src/drone (tools/dronemodel.py makes it)") end
    D.model = model
    if D.cfg.params then for k, v in pairs(D.cfg.params) do A.params[k] = v end end
    A.build(model, D.cfg.comModel or model.com, D.cfg.mass or model.mass, model.inertia, D.cfg.elevons)
    E.comModel = D.cfg.comModel or model.com
    C.elZero = D.cfg.elZero or elevonZeros(model)
    hw.init(D.cfg, function(fmt, ...) ev("HW", fmt, ...) end)
    for i = 1, 2 do hw.axes[i] = A.props[i] and A.props[i].axis end
    -- every peripheral drone.cfg names must be on the network: a part replaced since the
    -- setup gets a new name, and writes to the old one do nothing (no error, no motion)
    local missing = {}
    local function walk(t)
        for _, v in pairs(t) do
            if type(v) == "table" then walk(v)
            elseif type(v) == "string" and v:match("_%d+$") and not hw.p(v) then missing[#missing + 1] = v end
        end
    end
    walk(D.cfg)
    if #missing > 0 then ev("HW", "MISSING (in drone.cfg, not on the network - rerun drone setup): %s", table.concat(missing, " ")) end
    if (D.cfg.gyroTilt or 1) < 0 then ev("HW", "gyro tilt reversed (cfg gyroTilt = -1)") end
    PW.init(D.cfg, model, ev)
    hw.power = PW
    -- built rotated? the gyro faces the model's nose
    local gn = hw.gyroNormal()
    if gn and model.gyroFacing then
        local q, deg = E.yawBetween(model.gyroFacing, gn)
        E.Rb, hw.Rb = V.qconj(q), q
        if deg ~= 0 then ev("FRAME", "built turned %d deg from the schematic", deg) end
    end
    E.pressureAt = function(y)
        -- Sable's pressure curve, from aero.getAirPressure where cc_sable has it
        if aero and aero.getAirPressure then
            local okp, p = pcall(aero.getAirPressure, y)
            if okp and type(p) == "number" then return p end
        end
        return V.clamp(1.5 - 0.004 * (y - 40), 0.3, 1.6)
    end
    -- mass from the physics engine where available (a main-thread call, once)
    if sublevel and sublevel.getMass then
        local okm, m = pcall(sublevel.getMass)
        if okm and type(m) == "number" and m > 1 then
            ev("MASS", "sublevel mass %.2f (model %.2f)", m, model.mass)
            A.mass = m
        end
    end
    N.init(D.cfg, ev, MAP)
    for k, v in pairs(D.cfg.ctl or {}) do C.P[k] = v end   -- drone.cfg ctl = {...}: controller tuning
    MAP.load()
    if not K.open() then ev("WARN", "no wireless/ender modem - no radio, no GPS") end
    G.send = function(kind, text) K.event(kind, text) end
    G.quiet = {HW = true}
    SID.reset()
    ev("BOOT", "id=%d mass=%.2f elZero=%s,%s map=%d cells", os.getComputerID(), A.mass, tostring(C.elZero[1]),
        tostring(C.elZero[2]), MAP.count)
    local miss = hw.missing()
    if #miss > 0 then say("Missing: %s - run 'drone setup'", table.concat(miss, ", ")) end
end

-- ------------------------------------------------------------------ commands
local function parse(line)
    local w = {}
    for t in line:gmatch("%S+") do w[#w + 1] = t end
    local c = {cmd = w[1]}
    local n = function(i) return tonumber(w[i]) end
    if c.cmd == "goto" then c.x, c.y, c.z = n(2), n(3), n(4)
        if c.x and c.y and not c.z then c.x, c.y, c.z = n(2), nil, n(3) end
    elseif c.cmd == "fly" then c.x, c.z, c.y = n(2), n(3), n(4)
    elseif c.cmd == "orbit" then c.x, c.z, c.r, c.y = n(2), n(3), n(4), n(5)
    elseif c.cmd == "hold" or c.cmd == "hover" then c.x, c.y, c.z = n(2), n(3), n(4)
    elseif c.cmd == "setdock" then c.x, c.y, c.z, c.belly = n(2), n(3), n(4), n(5)
    elseif c.cmd == "dockat" then c.x, c.y, c.z, c.home = n(2), n(3), n(4), w[2] == "home"
    elseif c.cmd == "restart" then c.all = w[2] == "all"
    elseif c.cmd == "learn" then c.on = w[2] ~= "off"
    elseif c.cmd == "bench" or c.cmd == "balance" or c.cmd == "conn" then c.what = w[2]
    elseif c.cmd == "launch" then c.force = w[2] == "force"
    end
    return c
end
D.parse = parse

local connectorWorld                         -- (below) the belly connector's world pose

local function runCommand(c, from)
    local cmd = c.cmd
    ev("CMD", "%s from %s", textutils.serialise(c, {compact = true}), from)
    if cmd == "ping" then return true, "pong" end
    if cmd == "status" then return true, string.format("%s %s", N.mode, N.status) end
    if cmd == "learn" then D.learn = c.on return true, "learning " .. (c.on and "on" or "off") end
    if cmd == "balance" then
        -- the real centre of mass (from GPS fixes while still) against the targets from the
        -- flight sim: x at the lifting sails' centroid (to 0.15 behind it), y on the prop axles
        local m = D.model
        local cm = E.anchorN > 0 and E.comModel
        if not cm then return false, "no GPS fix yet (needs GPS in range and the drone still)" end
        local sx, n = 0, 0
        for _, sl in ipairs(m.sails or {}) do if sl.kind == "wind" and sl.body == "wing" then sx, n = sx + sl.pos[1], n + 1 end end
        local cx = n > 0 and sx / n or 0
        local py = 0
        for _, pr in ipairs(m.props or {}) do py = py + pr.hub[2] / #m.props end
        local dx, dy = cm[1] - cx, cm[2] - py
        local okx, oky = dx <= 0.05 and dx >= -0.25, math.abs(dy) <= 0.1
        ev("BALANCE", "COM %.2f %.2f %.2f (model %.2f %.2f) from %d fixes; sail centroid x %.2f, prop axles y %.2f",
            cm[1], cm[2], cm[3], m.com[1], m.com[2], E.anchorN, cx, py)
        if c.what == "save" then
            D.cfg.comModel = {cm[1], cm[2], cm[3]}
            saveCfg()
            A.build(m, D.cfg.comModel, A.mass, m.inertia, D.cfg.elevons)
            return true, "measured COM saved and in use"
        end
        return okx and oky, string.format("x %+.2f vs %.2f: %s | y %+.2f vs %.2f: %s%s", cm[1], cx,
            okx and "ok" or (dx > 0 and string.format("move %.2f aft", dx) or string.format("move %.2f forward", -dx - 0.25)),
            cm[2], py, oky and "ok" or string.format("move %.2f %s", math.abs(dy), dy < 0 and "up" or "down"),
            "  (balance save = use it)")
    end
    if cmd == "save" then saveCfg() return true, "saved" end
    if cmd == "conn" then
        -- the belly connector's relay: on / off by hand (testing), auto = the dock logic
        local w = c.what
        if w ~= "on" and w ~= "off" and w ~= "auto" then
            -- found/MISSING: a cfg name that isn't on the network (rebuilt drone, setup not rerun)
            -- does nothing, silently - the list shows what the network has
            local function there(n) return n and (hw.p(n) and "found" or "MISSING") or "-" end
            return true, string.format("connector %s (%s), relay %s (%s) %s, power %s, latched to %s; network has connectors %s, relays %s",
                tostring(D.cfg.connector or "none"), there(D.cfg.connector), tostring(D.cfg.connRelay or "none"), there(D.cfg.connRelay),
                D.connHand or "auto", tostring(D.connOn), tostring(hw.state.connected),
                table.concat(hw.found.connector or {}, " "), table.concat(hw.found.relay or {}, " "))
        end
        if not D.cfg.connRelay then return false, "no connector relay in drone.cfg (drone setup, step 4)" end
        D.connHand = w ~= "auto" and w or nil
        return true, "connector relay " .. w
    end
    if cmd == "power" then
        local st, fu = PW.state, PW.fuel
        return true, string.format("load %.0f / cap %.0f SU (budget %.0f%s), props max %.0f rpm, k prop %.0f/%.0f elev %.0f/%.0f%s; fuel %s",
            st.load, st.cap, st.budget, PW.capLearned and string.format(", learned %.0f", PW.capLearned) or "", st.propMax,
            PW.kProp[1], PW.kProp[2], PW.kElev[1], PW.kElev[2], st.over and " OVERSTRESSED" or "",
            fu.secs and string.format("%.0f%%, %.0f s read (%.0f s with the engines' estimate), %d items, %s/%d engines lit",
                (fu.frac or 0) * 100, fu.secs, fu.secsAll or fu.secs, fu.items, tostring(fu.lit or "?"), PW.engines) or "unknown")
    end
    if cmd == "restart" then
        -- reload drone.lua (new code): a reboot, so startup.lua runs it again. Docked, the
        -- connector stays latched through it. Never while flying.
        if not idle() and N.mode ~= "KILL" then return false, "not while flying (" .. N.mode .. ")" end
        if c.all then K.send({from = os.getComputerID(), by = "drone"}, "dr_restart") end
        D.restart, D.running = true, false
        return true, "restarting"
    end
    if cmd == "quit" then
        if not idle() and N.mode ~= "KILL" then return false, "not while flying (kill first)" end
        D.running = false return true, "bye"
    end
    if cmd == "bench" then
        if N.mode ~= "DOCKED" then return false, "bench tests only while docked on the arm (" .. N.mode .. ")" end
        D.bench = c.what or "props"
        return true, "bench " .. D.bench .. " queued"
    end
    if cmd == "launch" then
        local miss = hw.missing()
        if #miss > 0 then return false, "missing: " .. table.concat(miss, ", ") end
        if not E.s then return false, "no pose (is the drone assembled? cc_sable sublevel)" end
        PW.capLearned = nil            -- refuelled on the arm: trust the engine count again
        D.connHand = nil               -- the dock logic owns the connector from here
        hw.armed = true
    end
    if cmd == "setdock" and E.s and not c.x then
        local cp, cd = connectorWorld(E.s)        -- where the belly connector is: the arm plans from it
        c.connP, c.connD = cp, cd
    end
    local ok, msg, extra = N.command(c, E.s)
    if extra == "save" then saveCfg() end
    if cmd == "kill" then hw.safe() end
    return ok, msg
end
D.runCommand = runCommand

-- ------------------------------------------------------------------ one control tick
local function sensorsToMap(s, sens)
    local m = D.model
    for _, sd in ipairs(m.sensors or {}) do          -- model.sensors is a list of {role, pos, dir}
        local d = sens[sd.role]
        if d and type(d) == "number" and d > 0.3 then
            local p = E.worldOf(sd.pos)
            local dir = E.worldDir(sd.dir)
            if p and dir then MAP.hit(V.madd(p, dir, d + 0.5)) end
        end
    end
end

connectorWorld = function(s)
    local c = D.model.connector
    if not c then return nil end
    return E.worldOf(c.pos), E.worldDir(c.dir)
end

local function rpmHover()
    return A.rpmFor(A.mass * 11 / 2, 0, (E.s and E.s.pressure) or 1.3)
end

local function handleRadio(s)
    for _, it in ipairs(K.poll()) do
        local m, p = it.msg, it.proto
        if p == "dr_cmd" and type(m) == "table" then
            if m.cmd == "ping" then K.heard()
            else
                local c = m.line and parse(m.line) or m
                local okc, ok, msg = pcall(runCommand, c, "station")
                if not okc then ok, msg = false, "command failed: " .. tostring(ok) ev("ERROR", "command %s: %s", tostring(m.line or m.cmd), tostring(msg)) end
                K.ack(m.seq, ok, msg)
            end
        elseif p == "dr_restart" and type(m) == "table" then
            -- the arm or the station is restarting everything: follow unless flying
            if os.clock() - (D.startT or 0) > 10 then
                local ok, msg = runCommand({cmd = "restart"}, string.format("%s %s", tostring(m.by), tostring(it.from)))
                ev("RESTART", "asked by %s %s: %s", tostring(m.by), tostring(it.from), ok and "restarting" or ("refused, " .. msg))
            end
        elseif p == "cl6_dock" and type(m) == "table" and (m.id == nil or m.id == K.ID) then
            if m.state == "arm" and m.id == K.ID then
                D.dockArm = true
                ev("DOCKARM", "arm asked for the belly connector")
            elseif m.state == "disarm" and m.id == K.ID then
                D.dockArm = false
                ev("DOCKARM", "disarm")
            end
        end
    end
end

local function applyOpen(open)
    if open.off then
        if hw.armed then hw.safe() ev("SAFE", "props off") end
        return
    end
    for i = 1, 2 do hw.setProp(i, open.rpm[i] or 0, A.props[i] and A.props[i].axis or {1, 0, 0}) end
    for i = 1, 2 do hw.setElevon(i, open.el and open.el[i] or 0) end
end

local function applyCmd(cmd)
    for i = 1, 2 do hw.setProp(i, cmd.rpm[i], cmd.dir[i]) end
    for i = 1, 2 do hw.setElevon(i, cmd.el[i]) end
end

local function logRow(s, cmd, dbg, hs, sens)
    if not D.fw then
        D.fw = G.csv("flight", G.FLIGHT_HEADER)
        ev("DATA", "%s", D.fw.path)
    end
    local u = dbg and dbg.u or {}
    local vc = D.lastRef and D.lastRef.vcmd or {}
    D.fw.row(os.epoch("utc"), N.mode, s.p[1], s.p[2], s.p[3], s.v[1], s.v[2], s.v[3], s.q[1], s.q[2], s.q[3], s.q[4],
        s.wb[1], s.wb[2], s.wb[3], s.speed, s.pitch, s.heading, s.belly, s.pressure,
        vc[1], vc[2], vc[3], dbg and dbg.a[1], dbg and dbg.a[2], dbg and dbg.a[3],
        dbg and dbg.xd[1], dbg and dbg.xd[2], dbg and dbg.xd[3], dbg and dbg.attErr, dbg and dbg.wc, dbg and dbg.Treq,
        u[1], u[2], cmd and cmd.rpm[1], cmd and cmd.rpm[2], hs.props[1].rpm, hs.props[2].rpm, u[3], u[4], u[5], u[6], u[7], u[8],
        hs.elevons[1].angle, hs.elevons[2].angle, hs.props[1].tilt, hs.props[2].tilt, hs.props[1].thrustRead, hs.props[2].thrustRead,
        A.params.kT, A.params.kA, SID.est.cT, SID.est.cA,
        sens.fwd_left, sens.fwd_nose, sens.fwd_right, sens.down, hs.connected and 1 or 0, D.tickMs, D.late)
end

local function telemetry(s, dbg, cmd, hs, sens)
    local t = {mode = N.mode, status = N.status, ready = N.ready, abort = N.abortMsg, goal = N.goal, after = N.after,
        link = K.stationAge(), learn = D.learn, cT = SID.est.cT, cA = SID.est.cA, kT = A.params.kT, kA = A.params.kA,
        conn = hs.connected, dockArm = D.dockArm, connOn = D.connOn, connRelay = D.cfg.connRelay ~= nil, sens = sens, tickMs = D.tickMs, late = D.late,
        plan = N.planVersion, msgs = D.msgs, home = N.cfg.home, phase = N.phase, dockAt = N.dockAt,
        vcmd = D.lastRef and D.lastRef.vcmd, amax = D.lastRef and D.lastRef.amax,
        fuel = PW.fuel.secs, fuelAll = PW.fuel.secsAll, fuelItems = PW.fuel.items, fuelFrac = PW.fuel.frac,
        lit = PW.state.lit or PW.fuel.lit, engines = PW.engines,
        stress = {load = PW.state.gaugeLoad or PW.state.load, cap = PW.state.cap, capMax = PW.state.capMax,
                  gen = PW.state.genFrac, use = PW.state.useFrac, over = PW.state.over, propMax = PW.state.propMax}}
    -- the orbit flown now, or the one waiting at the end of this GOTO (the station map draws it)
    if N.mode == "ORBIT" and N.orbit then t.orbit = {c = N.orbit.c, r = N.orbit.r, dir = N.orbit.dir}
    elseif N.after == "ORBIT" and N.mode ~= "HOLD" then
        local c = N.orbitC or N.goal
        if c then t.orbit = {c = c, r = N.orbitR or N.P.orbitR, dir = 1} end
    end
    local dcp, dcd = N.dockConn()
    if dcp then t.dockConn = {dcp[1], dcp[2], dcp[3], dcd[1], dcd[2], dcd[3]} end   -- connector pose at the dock point
    if s then
        t.p, t.v, t.q, t.speed, t.pitch, t.heading, t.belly = s.p, s.v, s.q, s.speed, s.pitch, s.heading, s.belly
        local cp, cd = connectorWorld(s)
        t.connP, t.connD = cp, cd
    end
    if dbg then t.att = dbg.attErr t.wc = dbg.wc t.xd = dbg.xd t.Treq = dbg.Treq end
    if cmd then t.rpm = cmd.rpm t.el = cmd.el end
    t.rot = {hs.props[1].rpm, hs.props[2].rpm}
    t.elm = {hs.elevons[1].angle, hs.elevons[2].angle}
    K.tele(t)
end

local function controlTick()
    local t0 = os.clock()
    -- 1. pose + last tick's writes, all in this tick
    local pose
    local fns = {function()
        if sublevel then local ok, p = pcall(sublevel.getLogicalPose) pose = ok and p or nil end
    end}
    for _, j in ipairs(hw.jobs()) do fns[#fns + 1] = function() pcall(j) end end
    parallel.waitForAll(table.unpack(fns))
    if not pose then sleep(0.05) end
    D.tick = D.tick + 1
    -- 2. read + estimate
    local hs = hw.read()
    local pst = PW.update(hs, os.clock())
    C.P.rpm_max = pst.propMax              -- the controller plans within the stress budget
    local s = E.update(pose, os.clock())
    local sens = {}
    for k, v in pairs(hs.sensors) do sens[k] = v end
    if s and not idle() then sensorsToMap(s, sens) end
    -- 3. radio + nav
    handleRadio(s)
    N.linkAge = K.stationAge()
    local ref, open, planChanged = N.step(s, sens, hs, rpmHover())
    -- hover-only until wing-borne flight is proven: the controller blends into wing flight
    -- (banking the lift into turns) from ctl V_lo = 4 b/s, and the first time it did (an
    -- 8 b/s orbit) it rolled the one-sided sails the wrong way and fell. cfg.wingFlight = true
    -- lifts the cap.
    -- wing flight (cfg.wingFlight): only speed up past hover speed once the belly faces the
    -- way to go (nav turns it there), so pitching over brings the lift side (dorsal) up.
    -- Checked below wing speed only: once wing-borne the dorsal faces up, not backwards.
    local lineUp = false
    local wing = s and ref and ref.vcmd and D.cfg and D.cfg.wingFlight   -- s nil: no pose (not assembled)
    local sh = s and math.sqrt(s.v[1] ^ 2 + s.v[3] ^ 2) or 0      -- horizontal: a climb isn't wing speed
    local wantBelly = wing and ref.belly
    if wing and ref.belly and not D.wingGo then
        -- turning in a hover (about the nose) is slow (~5 deg/s in the sim): ask for at most
        -- WING_TURN_LEAD past where the belly is, not a 180 at once
        local d = ((ref.belly - s.track + 540) % 360) - 180
        ref.belly = (s.track + math.max(-WING_TURN_LEAD, math.min(WING_TURN_LEAD, d)) + 360) % 360
    end
    -- latched: cleared only once lined up, and only re-armed back at hover speed (wing-borne,
    -- the dorsal faces up and this test means nothing)
    -- reset once nav no longer asks for speed and the drone is back at hover speed (not just
    -- because it is still slow the tick after lining up), or if the belly falls well behind
    -- the travel direction (a turn tighter than it can roll: slow down and line up again)
    local vh = wing and math.sqrt(ref.vcmd[1] ^ 2 + ref.vcmd[3] ^ 2) or 0
    if not wing or (sh < 3 and vh <= HOVER_VMAX) then D.wingGo = false end
    if D.wingGo and wantBelly and math.abs(((wantBelly - s.track + 540) % 360) - 180) > WING_LOST_DEG then
        D.wingGo = false
        ev("WING", "belly %.0f deg off the travel direction: back to hover speed", math.abs(((wantBelly - s.track + 540) % 360) - 180))
    end
    if wing and not D.wingGo then
        if vh > HOVER_VMAX and wantBelly then
            -- the belly nav wants (the leg / orbit direction, steady) vs where it points
            local off = math.abs(((wantBelly - s.track + 540) % 360) - 180)
            local fwd = -math.cos(math.rad(off))                                    -- dorsal . travel
            lineUp = off > WING_LINEUP_DEG
            if not lineUp then D.wingGo = true end
            if lineUp ~= D.lineUp then ev("WING", "%s (dorsal.travel %.2f)", lineUp and "lining up: hover speed until the belly faces the way to go" or "lined up: speeding up", fwd) end
        end
    end
    D.lineUp = lineUp
    if ref and ref.vcmd and (lineUp or not (D.cfg and D.cfg.wingFlight)) then
        ref.wcMax = 0
        local vh = math.sqrt(ref.vcmd[1] ^ 2 + ref.vcmd[3] ^ 2)
        local vcap = lineUp and WING_LINEUP_V or HOVER_VMAX                       -- creep while turning
        if vh > vcap then
            local k = vcap / vh
            ref.vcmd = {ref.vcmd[1] * k, ref.vcmd[2], ref.vcmd[3] * k}
            if ref.aff then ref.aff = {ref.aff[1] * k * k, ref.aff[2] * k * k, ref.aff[3] * k * k} end
        end
    end
    if N.propsBackwards then
        -- spin-up on the arm found thrust the wrong way: flip those props for good
        for _, i in ipairs(N.propsBackwards) do
            local pr = D.cfg.props and D.cfg.props[i]
            if pr then pr.sign = -(pr.sign or 1) ev("PROP", "prop %d sign -> %d (thrust was backwards)", i, pr.sign) end
        end
        N.propsBackwards = nil
        hw.safe()
        saveCfg()
        say("%s", N.abortMsg or "props backwards - flipped")
    end
    -- the belly connector is powered while it holds us or should be ready to: docked, the
    -- arm asked (cl6_dock), hovering for the arm, or by hand (conn on|off). Unpowering a
    -- latched connector lets go, so DOCKED keeps it on through a reboot.
    local cm = N.mode
    if cm == "LAUNCH" then D.dockArm = false end      -- let go: don't fly off with it powered
    local connOn = D.dockArm or cm == "DOCKED" or cm == "LATCHED" or cm == "PRELAUNCH" or cm == "DOCKHOLD"
        or (cm == "KILL" and N.connected ~= nil)     -- killed on the arm: stay held
    if D.connHand then connOn = D.connHand == "on" end
    D.connOn = connOn
    hw.setConnector(connOn)
    D.lastRef = ref
    -- the station wants to see the plan
    if N.planVersion ~= D.sentPlan then
        D.sentPlan = N.planVersion
        K.plan({path = N.path, goal = N.goal, from = N.legFrom, alt = N.alt, mode = N.mode})
    end
    -- 4. control
    local cmd, dbg
    if N.mode == "KILL" then hw.safe()
    elseif ref and s and s.dt and s.dt > 0 then
        cmd, dbg = C.update(s, ref, s.dt)
        applyCmd(cmd)
        if D.learn then
            SID.update(s, dbg.u, C.elZero, s.dt)
            SID.apply(s.dt)
        end
    elseif open then
        applyOpen(open)
        C.reset()                       -- start the closed loop fresh when it takes over
        if not open.off and open.rpm then C.initAct(open.rpm[1], open.rpm[2]) end
    end
    -- latch report for the arm
    if hs.connected and not D.latched then
        D.latched = hs.connected
        K.docked(hs.connected)
        ev("LATCHED", "connector to %s", tostring(hs.connected))
    elseif not hs.connected and D.latched then
        ev("UNLATCHED", "was %s", tostring(D.latched))
        D.latched = nil
    end
    -- 5. beacon every tick, telemetry 5 Hz, obstacles 1 Hz
    if s then
        local cp, cd = connectorWorld(s)
        -- the shape for the arm's collision checks: origin every tick, the boxes twice a second
        local shape = {o = E.worldOf({0, 0, 0}), boxes = (D.tick % 10 == 0) and D.model.hull or nil}
        K.track(s, cp, cd, s.x, A.mass, shape)
    end
    if D.tick % 4 == 0 then telemetry(s, dbg, cmd, hs, sens) end
    if os.clock() - D.obsT > 1 then D.obsT = os.clock() K.obs(MAP.takeFresh()) end
    if os.clock() - D.saveT > 30 then D.saveT = os.clock() MAP.save() end
    -- 6. log
    -- (killed: 30 s of log for the crash, then stop - a KILL left overnight filled the disk)
    local quiet = idle() or (N.mode == "KILL" and os.clock() - (D.modeT or 0) > 30)
    if s and not quiet then logRow(s, cmd, dbg, hs, sens)
    elseif D.fw and quiet then D.fw.close() D.fw = nil end
    if N.mode ~= D.lastMode then
        if N.mode == "DOCKED" and D.lastMode and D.learn and SID.est.n > 100 then saveCfg() end
        if N.mode == "LAUNCH" and D.lastMode == "PRELAUNCH" and E.s and D.cfg.dockAtLaunch ~= false then
            -- just let go by the arm: dock back where it launched from (the arm's launch pose,
            -- known good) - the same as a setdock here. drone.cfg dockAtLaunch = false keeps the old point.
            local cp, cd = connectorWorld(E.s)
            local ok, msg = N.command({cmd = "setdock", connP = cp, connD = cd}, E.s)
            if ok then saveCfg() ev("DOCK", "dock point = launch point: %s", msg) end
        end
        D.lastMode, D.modeT = N.mode, os.clock()
    end
    D.tickMs = math.floor((os.clock() - t0) * 1000)
    if D.tickMs > 60 then D.late = D.late + 1 end
end

-- ------------------------------------------------------------------ screen + keyboard
local function draw()
    local w, h = term.getSize()
    local cx, cy = term.getCursorPos()
    term.setCursorPos(1, 1)
    term.setBackgroundColor(colors.black)
    local s = E.s
    local lines = {
        string.format("DRONE %d  %s  %s", os.getComputerID(), N.mode, N.ready and "READY" or ""),
        N.status,
        s and string.format("pos %.1f %.1f %.1f  spd %.1f", s.p[1], s.p[2], s.p[3], s.speed) or "no pose",
        s and string.format("pitch %.0f hdg %.0f belly %.0f", s.pitch, s.heading, s.belly) or "",
        string.format("kT %.2f kA %.2f  learn %s", A.params.kT, A.params.kA, D.learn and "on" or "off"),
        string.format("link %s  tick %sms late %d", K.stationAge() and string.format("%.0fs", K.stationAge()) or "-",
            tostring(D.tickMs), D.late),
        string.format("fuel %s  stress %.0f/%.0f%s", PW.fuel.frac and string.format("%.0f%% %.0fs", PW.fuel.frac * 100, PW.fuel.secs) or "?",
            PW.state.gaugeLoad or PW.state.load, PW.state.cap, PW.state.over and " OVERSTRESSED" or ""),
        hw.state.connected and ("latched: " .. tostring(hw.state.connected)) or "",
    }
    for i, m in ipairs(D.msgs) do lines[#lines + 1] = m end
    for i = 1, h - 1 do
        term.setCursorPos(1, i)
        term.clearLine()
        if lines[i] then term.write(lines[i]:sub(1, w)) end
    end
    term.setCursorPos(cx, cy)
end

local function ui()
    while D.running do
        draw()
        local _, h = term.getSize()
        term.setCursorPos(1, h)
        term.clearLine()
        term.write("> ")
        local line = read()
        if line and line:match("%S") then
            local c = parse(line)
            local okc, ok, msg = pcall(runCommand, c, "keyboard")
            if not okc then ok, msg = false, "command failed: " .. tostring(ok) ev("ERROR", "command %s: %s", line, tostring(msg)) end
            say("%s %s", ok and "ok:" or "no:", tostring(msg))
        end
    end
end

local function redraw()
    while D.running do sleep(0.5) draw() end
end

local function gpsLoop()
    while D.running do
        if K.modem and E.s and E.s.speed < 0.3 then
            local x, y, z = gps.locate(1)
            if x and E.anchor(x, y, z) then
                if E.anchorN == 1 or E.anchorN % 20 == 0 then
                    ev("ANCHOR", "com (model) %s n=%d", V.fmt(E.comModel, 2), E.anchorN)
                end
            end
        end
        sleep(2)
    end
end

-- fuel: the barrels/depots (and engines, if wired) every 5 s - inventory reads are main-thread
-- calls, so this runs beside the control loop, not in it
local function fuelLoop()
    local warned = {}
    while D.running do
        local inv, eng = hw.fuelPeripherals()
        if next(inv) or next(eng) then
            local f = PW.readFuel(inv, eng, os.clock())
            N.fuelSecs = f.secs
            for name, n in pairs(f.unknown) do
                if not warned[name] then warned[name] = true ev("FUEL", "%d x %s: not a fuel I know (not counted)", n, name) end
            end
            local band = f.secs < 60 and 1 or f.secs < 300 and 2 or 3
            if band ~= D.fuelBand then
                D.fuelBand = band
                ev("FUEL", "%.0f s left (%d items, %s engines burning)", f.secs, f.items, tostring(f.lit or PW.engines))
            end
        end
        sleep(5)
    end
end

local function controlLoop()
    local bj = hw.bootJobs(64)
    if #bj > 0 then parallel.waitForAll(table.unpack(bj)) end
    while D.running do
        local ok, e = pcall(controlTick)
        if not ok then
            ev("ERROR", "%s", tostring(e))
            say("ERROR %s", tostring(e))
            -- a broken tick in flight: keep the props at hover and level - better than off
            if not idle() and N.mode ~= "KILL" then
                pcall(function() for i = 1, 2 do hw.setProp(i, rpmHover(), {1, 0, 0}) end end)
            end
            sleep(0.05)
        end
        if D.bench then
            local what = D.bench
            D.bench = nil
            local bw = G.csv("bench_" .. what, {"note"})
            local step = function(secs) local t = os.clock() + secs while os.clock() < t do
                parallel.waitForAll(table.unpack((function() local f = {} for _, j in ipairs(hw.jobs()) do f[#f + 1] = function() pcall(j) end end f[#f + 1] = function() sleep(0.05) end return f end)())) end end
            local blog = function(fmt, ...) local t = string.format(fmt, ...) ev("BENCH", "%s", t) bw.note(t) say("%s", t) end
            hw.armed = true
            local okb, res = pcall(what == "elevons" and SID.benchElevons or what == "springs" and SID.benchSprings or SID.benchProps, hw, step, blog)
            hw.safe()
            if okb and res then
                if res.props then for i, r in pairs(res.props) do D.cfg.props[i].sign = r.sign end end
                if res.elevons then for i, r in pairs(res.elevons) do D.cfg.elevons[i].sign = r.sign end end
                if res.springs then for i, sp in pairs(res.springs) do D.cfg.elevons[i].spring = sp end blog("BENCH springs saved: elevon 1 %s, elevon 2 %s", res.springs[1], res.springs[2]) end
                saveCfg()
            else blog("bench failed: %s", tostring(res)) end
            bw.close()
        end
    end
end

-- ------------------------------------------------------------------ setup wizard
local function setup()
    local setupW = require("setup")
    D.cfg = loadCfg()
    hw.init(D.cfg, function(fmt, ...) print(string.format(fmt, ...)) end)
    local cfg = setupW.run(hw, D.cfg, dofile("model.lua"))
    D.cfg = cfg
    local h = fs.open(CFG_FILE, "w") h.write(textutils.serialise(cfg)) h.close()
    print("Saved " .. CFG_FILE)
end

-- ------------------------------------------------------------------ main
local args = {...}
if args[1] == "setup" then setup() return end
boot()
if args[1] == "bench" then D.bench = args[2] or "props" end
term.clear()
ev("START", "mode %s", N.mode)
D.startT = os.clock()
local ok, err = pcall(parallel.waitForAny, controlLoop, K.listen, ui, redraw, gpsLoop, fuelLoop)
hw.safe()
pcall(function() parallel.waitForAll(table.unpack((function() local f = {} for _, j in ipairs(hw.jobs()) do f[#f + 1] = function() pcall(j) end end return f end)())) end)
MAP.save()
if not ok then ev("FATAL", "%s", tostring(err)) G.flush() error(err, 0) end
ev("EXIT", D.restart and "restart" or "")
G.close()
if ok and D.restart then sleep(0.5) os.reboot() end

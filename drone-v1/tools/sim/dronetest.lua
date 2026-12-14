-- dronetest.lua: the real drone.lua in the CC stub, flying the flight sim through fake
-- peripherals (RSCs, clutch relays, gyro bearings, torsion springs, elevon bearings,
-- stressometer, fuel barrels, connector). Closed loop, as in game:
--   boot docked on the arm -> setdock -> launch (spin-up, arm lets go) -> hold -> goto ->
--   engines drop to 3 (the stressometer shows it) -> fuel runs low -> RTH -> dock hold ->
--   the arm latches -> spin-down -> DOCKED.
--   Both props are built "backwards" (cfg sign +1 pushes tail-first, as in game after a setup):
--   the first spin-up must catch it on the arm, flip the signs, and the second launch fly.
--   python -I runlua.py dronetest.lua [v]
local say = print
local CC = dofile(SIMDIR .. "ccstub.lua")
package.path = SIMDIR .. "../../../6dof-v2/src/master/?.lua;" .. package.path
local verbose = arg and arg[1] == "v"
-- plant flags (any arg): swap = the cfg's prop 1 is really the right wing; tiltrev = the gyros
-- push opposite to their tilt; cfgtilt = drone.cfg says gyroTilt = -1
local FLAG = {}
for _, a in ipairs(arg or {}) do
    local k, v = a:match("^(%u+)=(.+)$")      -- VC=30 (vCruise), KA=0.38 (sails, truth + cfg), LEG=800
    if k then FLAG[k] = tonumber(v) else FLAG[a] = true end
end
local V = require("vec")
local FS = require("flightsim")

local model = dofile(SRCDIR .. "model.lua")
local realDofile = dofile
dofile = function(p) if p == "model.lua" then return realDofile(SRCDIR .. "model.lua") end return realDofile(p) end

CC.id = 130
CC.addModem()
local NOSE_UP = V.qaxis({0, 0, 1}, math.pi / 2)
local HOME = {0, 80, 0}
local ENGINE_SU = 64 * 32

-- ---------------------------------------------------------------- the physics + the hardware state
local hwst = {rsc = {0, 0, 0, 0}, free = {false, false, false, false}, lim = {0, 0}, dir = {{1, 0, 0}, {1, 0, 0}},
              held = true, conn = "", coal = 64, connPow = false,
              asm = {true, false}, bmode = {"rotate_place", "rotate_place"},
              hand = {-1, -1}}        -- blade handedness: thrust is forward when sign(rsc) * hand > 0
local function thrustSign(i) return V.sign(hwst.rsc[i]) * hwst.hand[i] end
local sim
sim = FS.new{srcdir = SRCDIR, model = model, elZero = {0, 0}, pos = HOME, q = NOSE_UP,
             capacity = (tonumber(model.engines) or 7) * ENGINE_SU, ground = 40,
             truthParams = (FLAG.KA or FLAG.KT or FLAG.TKA or FLAG.TKT or FLAG.TKL) and {kA = FLAG.TKA or FLAG.KA, kT = FLAG.TKT or FLAG.KT, kL = FLAG.TKL or FLAG.KL, kN = FLAG.TKN or FLAG.KN} or FLAG.kA25 and {kA = 0.25} or FLAG.weaksails and {kA = 0.6} or nil,    -- in game the sails gave ~0.64x the mod's numbers
             elevRpm = function(i, err) return sim.cmd.erpm and sim.cmd.erpm[i] or 0 end}   -- same tick as the props

local function simCmd()
    -- props: RSC 1/2 through clutch relays 1/2; elevons: RSC 3/4 (spring limit = how far)
    local c = {rpm = {}, dir = {}, el = {}, erpm = {}}
    for i = 1, 2 do
        local j = FLAG.swap and 3 - i or i            -- physical prop i is driven by cfg prop j
        c.rpm[i] = hwst.free[j] and 0 or math.abs(hwst.rsc[j])
        local d = hwst.dir[j]
        if FLAG.tiltrev then d = {d[1], -d[2], -d[3]} end
        c.dir[i] = d
        local r = hwst.rsc[2 + i]
        c.el[i] = (hwst.free[2 + i] or math.abs(r) <= 1) and 0 or V.sign(r) * hwst.lim[i]
        c.erpm[i] = hwst.free[2 + i] and 0 or math.abs(r)
    end
    return c
end

local stats = {maxLoadFrac = 0, overTicks = 0, minY = 1e9, maxAttDeg = 0, minPush = 0, maxVh = 0, maxWc = 0,
    minDorsalUp = 1, wingSecs = 0, wingMinY = 1e9, minNoseUp = 1, orbitMinY = 1e9, orbitMaxWc = 0}
sublevel = {
    getLogicalPose = function()
        sleep(0.05)                                   -- a main-thread call: one game tick
        local pose = sim:tick(simCmd())
        if hwst.held then                             -- on the arm: rigidly held at the dock
            -- the arm gives a little: thrust shoves the drone along its nose (~0.2 blocks at hover)
            local push = 0
            for i = 1, 2 do push = push + thrustSign(i) * (sim.rpm[i] or 0) * 0.003 end
            sim.p = V.madd(hwst.heldAt or HOME, V.qrot(NOSE_UP, {1, 0, 0}), push)
            sim.v, sim.w, sim.q = {0, 0, 0}, {0, 0, 0}, NOSE_UP
            if push < stats.minPush then stats.minPush = push end
            pose = sim:pose()
        end
        if sim.load and sim.capacity then stats.maxLoadFrac = math.max(stats.maxLoadFrac, sim.load / sim.capacity) end
        stats.overTicks = sim.overTicks
        if sim.p[2] < stats.minY then stats.minY, stats.minYt = sim.p[2], sim.t end
        return pose
    end,
    getMass = function() return model.mass end,
}
gps = {locate = function() return nil end}

-- ---------------------------------------------------------------- fake peripherals
local function add(name, ty, obj) CC.periph[name] = {type = ty, obj = obj} end
local function rsc(i)
    return {setTargetSpeed = function(r) hwst.rsc[i] = r end, getTargetSpeed = function() return hwst.rsc[i] end,
            getStressImpact = function() return 0 end, isOverstressed = function() return sim.over end}
end
local function relay(i)
    return {setOutput = function(side, on) hwst.free[i] = on end, getInput = function() return false end,
            getOutput = function() return hwst.free[i] end}
end
for i = 1, 4 do add("rsc_" .. i, "Create_RotationSpeedController", rsc(i)) add("relay_" .. i, "redstone_relay", relay(i)) end
for i = 1, 2 do
    add("gyro_" .. i, "gyroscopic_propeller_bearing", {
        setManualTarget = function(t) hwst.dir[i] = V.unit({t[1], t[2], t[3]}, {1, 0, 0}) end,
        getRotationSpeed = function() return 0.3 * sim.rpm[i] end,     -- in game the gyro reads 0.3x the shaft rpm getThrust = function() return sim.thrust and sim.thrust[i] or 0 end,
        getTiltAngle = function() return 0 end, getBlockNormal = function() return {1, 0, 0} end,
        getThrustVector = function() return {1, 0, 0} end,     -- along the facing whichever way it spins
        getStressImpact = function() return 2 * (model.props[i].sails or 8) end, isOverstressed = function() return sim.over end,
        getSpeed = function() return sim.rpm[i] end})
    add("spring_" .. i, "torsion_spring", {setLimit = function(l) hwst.lim[i] = l end, isRunning = function() return true end,
        getStressImpact = function() return 16 end, isOverstressed = function() return sim.over end})
    add("bearing_" .. i, "mechanical_bearing", {getAngle = function() return sim.el[i] end,
        assemble = function() hwst.asm[i] = true end, isAssembled = function() return hwst.asm[i] end,
        getRotationMode = function() return hwst.bmode[i] end, setRotationMode = function(m) hwst.bmode[i] = m end,
        getStressImpact = function() return 4 end, isOverstressed = function() return sim.over end})
end
add("stressometer_0", "Create_Stressometer", {getStress = function() return sim.load or 0 end,
    getStressCapacity = function() return sim.capacity end})
add("connector_0", "docking_connector", {getConnectedName = function() return hwst.conn end})
add("relay_c", "redstone_relay", {setOutput = function(_, on) hwst.connPow = on end})
local function barrel() return {size = function() return 27 end,
    list = function() return hwst.coal > 0 and {[1] = {name = "minecraft:coal", count = hwst.coal}} or {} end} end
add("barrel_0", "minecraft:barrel", barrel())
add("barrel_1", "minecraft:barrel", {size = function() return 27 end, list = function() return {} end})

-- drone.cfg as `drone setup` would write it
CC.files["drone.cfg"] = textutils.serialise({
    props = {{motor = "rsc_1", gyro = "gyro_1", sign = 1, relay = "relay_1"}, {motor = "rsc_2", gyro = "gyro_2", sign = 1, relay = "relay_2"}},
    elevons = {{motor = "rsc_3", spring = "spring_1", bearing = "bearing_1", relay = "relay_3", sign = 1},
               {motor = "rsc_4", spring = "spring_2", bearing = "bearing_2", relay = "relay_4", sign = 1}},
    connector = "connector_0", connRelay = "relay_c", sensors = {}, gyroTilt = FLAG.cfgtilt and -1 or nil,
    wingFlight = FLAG.wing or nil, params = (FLAG.KA or FLAG.KT or FLAG.KL) and {kA = FLAG.KA, kT = FLAG.KT, kL = FLAG.KL, kN = FLAG.KN} or FLAG.kA25 and {kA = 0.25} or nil,
    nav = FLAG.VC and {vCruise = FLAG.VC} or FLAG.v25 and {vCruise = 25} or FLAG.v22 and {vCruise = 22} or FLAG.vmax and {vCruise = 60} or FLAG.fast and {vCruise = 30} or FLAG.mid and {vCruise = 20} or nil,
    ctl = (function()
        local c = {}
        if FLAG.twist then c.hoverTwist = {use = 0.6, wmax = 0.6} end
        if FLAG.nodob then c.dMax = 0 end
        if FLAG.yawA then c.Kq = {1.5, 1.5, 2.5} c.Kw = {3, 6, 4} end
        if FLAG.yawB then c.Kq = {1.5, 2.5, 2.5} c.Kw = {3, 8, 4} end
        if FLAG.yawC then c.Kq = {1.5, 1.0, 2.5} c.Kw = {3, 4, 4} end
        return next(c) and c or nil
    end)()})

-- ---------------------------------------------------------------- the station + the arm (scripted)
local ST = 200
local seq = 0
local acks, events = {}, {}
local function cmd(line) seq = seq + 1 CC.deliver(ST, {line = line, seq = seq}, "dr_cmd") return seq end
CC.net = function(to, m, proto)
    if proto == "dr_ack" then acks[m.seq] = m
        if verbose then say(string.format("%6.2f ack %s %s %s", CC.T, tostring(m.seq), tostring(m.ok), tostring(m.msg))) end
    elseif proto == "dr_event" then
        events[#events + 1] = string.format("%6.2f %s %s", CC.T, tostring(m.kind), tostring(m.text))
        if verbose then say(events[#events]) end
    end
end

local N = nil
local phase = "boot"
local marks = {}
local function mark(k) if not marks[k] then marks[k] = CC.T if verbose then say(string.format("%6.2f == %s", CC.T, k)) end end end
local ping = 0
CC.tick = function(T)
    N = N or package.loaded["nav"]
    if T - ping >= 1 then ping = T CC.deliver(ST, {cmd = "ping"}, "dr_cmd") end
    if not N then return end
    if N.mode == "GOTO" or N.mode == "ORBIT" then
        local C = package.loaded["ctl"]
        local vhNow = math.sqrt(sim.v[1] ^ 2 + sim.v[3] ^ 2)
        stats.maxVh = math.max(stats.maxVh, vhNow)
        stats.maxRpm = math.max(stats.maxRpm or 0, math.abs(hwst.rsc[1]), math.abs(hwst.rsc[2]))
        if vhNow > (stats.maxVh2 or 0) - 0.5 and vhNow > 8 then     -- the nose at (near) top speed
            stats.maxVh2 = math.max(stats.maxVh2 or 0, vhNow)
            stats.noseAtTop = math.deg(math.asin(math.max(-1, math.min(1, V.qrot(sim.q, {1, 0, 0})[2]))))
            stats.altAtTop = sim.p[2]
        end
        local wcNow = (C and C.dbg and C.dbg.wc) or 0
        stats.maxWc = math.max(stats.maxWc, wcNow)
        -- wing-borne: the sails lift toward the dorsal (+y) only, so it must face up
        if wcNow > 0.3 then
            -- only once tilted over (nose.up < 0.9): near vertical the dorsal is horizontal and a
            -- braking lean reads ~-0.25 with the sails carrying almost nothing
            local du = V.qrot(sim.q, {0, 1, 0})[2]
            if du < stats.minDorsalUp and V.qrot(sim.q, {1, 0, 0})[2] < 0.9 then
                stats.minDorsalUp = du
                stats.minDorsalAt = string.format("t %.1f wc %.2f vh %.1f vy %+.1f nose.up %+.2f phase %s", T, wcNow,
                    math.sqrt(sim.v[1] ^ 2 + sim.v[3] ^ 2), sim.v[2], V.qrot(sim.q, {1, 0, 0})[2], tostring(phase))
            end
            stats.wingSecs = stats.wingSecs + 0.05
            if phase == "wingout" or phase == "wingback" then stats.wingMinY = math.min(stats.wingMinY, sim.p[2]) end
            stats.minNoseUp = math.min(stats.minNoseUp, V.qrot(sim.q, {1, 0, 0})[2])
        end
        if phase == "wingorbit" and N.mode == "ORBIT" then
            stats.orbitMinY = math.min(stats.orbitMinY, sim.p[2])
            stats.orbitMaxWc = math.max(stats.orbitMaxWc, wcNow)
        end
    end
    -- boots unlatched: PARKED, launch refused; the arm latches it -> DOCKED, connector powered
    if phase == "boot" and T > 0.5 then
        if N.mode == "PARKED" then mark("parked at boot") end
        marks.refusedSeq = cmd("launch") phase = "refuse"
    end
    if phase == "refuse" and acks[marks.refusedSeq] then
        if acks[marks.refusedSeq].ok == false then mark("launch refused unlatched") end
        hwst.conn = "arm_conn" phase = "latching"
    end
    if phase == "latching" and N.mode == "DOCKED" then
        mark("docked on latch") phase = "boot2" marks.dT = T
    end
    if phase == "boot2" and T > marks.dT + 0.5 then
        if hwst.connPow then mark("connector powered docked") end
        marks.cq = cmd("conn") marks.coff = cmd("conn off") phase = "connoff" marks.cT = T
    end
    if phase == "connoff" and T > marks.cT + 0.5 then
        local q, o = acks[marks.cq], acks[marks.coff]
        if q and q.ok and tostring(q.msg):find("relay_c") and o and o.ok and not hwst.connPow then mark("conn query + conn off") end
        marks.cauto = cmd("conn auto") phase = "connauto" marks.cT = T
    end
    if phase == "connauto" and T > marks.cT + 0.5 then
        if acks[marks.cauto] and acks[marks.cauto].ok and hwst.connPow then mark("conn auto") end
        cmd("setdock") phase = "setdock" marks.sdT = T
    end
    if phase == "setdock" and T > marks.sdT + 0.5 then
        -- setdock recorded where the connector is; dockat moves the dock point with it
        local h = N.cfg.home
        if h and h.connOff and h.connDir then mark("setdock recorded the connector") end
        local cp = N.dockConn()
        if cp then marks.cp = cp cmd(string.format("dockat %.3f %.3f %.3f", cp[1], cp[2] + 1, cp[3])) end
        phase = "dockat" marks.daT = T
    end
    if phase == "dockat" and T > marks.daT + 0.5 then
        local dp, h = N.dockPoint(), N.cfg.home
        if N.dockAt and math.abs(dp[2] - h.dock[2] - 1) < 0.01 and math.abs(dp[1] - h.dock[1]) < 0.01 then mark("dockat moved the dock point") end
        cmd("dockat home") phase = "dockhome" marks.daT = T
    end
    if phase == "dockhome" and T > marks.daT + 0.5 then
        if N.dockAt == nil then mark("dockat home") end
        cmd("launch") phase = "launching"
    end
    if phase == "launching" and N.mode == "DOCKED" and N.abortMsg and not marks.backwards then
        -- the spin-up caught the backwards props: signs flipped and saved, launch again
        mark("backwards caught")
        local saved = textutils.unserialise(CC.files["drone.cfg"] or "") or {}
        local sp = saved.props or {}
        if sp[1] and sp[1].sign == -1 and sp[2] and sp[2].sign == -1 then mark("flipped signs saved") end
        marks.pushAtCatch = stats.minPush
        cmd("launch")
    end
    if phase == "launching" and N.mode == "PRELAUNCH" and N.ready then
        mark("ready") hwst.held, hwst.conn = false, "" phase = "flying"            -- the arm lets go
        if thrustSign(1) > 0 and thrustSign(2) > 0 then mark("released pushing forward") end
    end
    if phase == "flying" and N.mode == "HOLD" then mark("hold") phase = "hold" marks.holdT = T end
    if phase == "hold" and T > marks.holdT + 1 and not marks.flyRestart then
        marks.flyRestart = T CC.deliver(89, {from = 89, by = "clarm"}, "dr_restart") end      -- refused: flying
    if FLAG.wing then
        -- hover -> wing -> hover: a long goto (cruise) straight out on the DORSAL side (the
        -- worst start: belly facing away from the way to go), then back, then the usual RTH
        if phase == "hold" and T > marks.holdT + 4 then
            local E = package.loaded["est"]
            local b = (E and E.s and E.s.belly) or 0
            local cv = {math.sin(math.rad(b)), 0, -math.cos(math.rad(b))}
            local L = FLAG.LEG or FLAG.long and 500 or 90
            marks.out = {sim.p[1] - L * cv[1], 90, sim.p[3] - L * cv[3]}
            cmd(string.format("goto %.0f %.0f %.0f", marks.out[1], marks.out[2], marks.out[3])) phase = "wingout"
        end
        if phase == "wingout" and N.mode == "HOLD" and N.goal then mark("arrived out") phase = "wingturn" marks.arrT = T end
        if phase == "wingturn" and T > marks.arrT + 3 then
            if FLAG.orbit and not marks.orbited then
                -- an orbit in wing mode around a point 30 blocks on: turning while wing-borne
                marks.orbited = true
                local r = FLAG.hugeorbit and 150 or FLAG.bigorbit and 90 or 24
                -- edge: centre r to the side so it starts on the circle (as flown in game)
                local cx, cz = marks.out[1], marks.out[3]
                if FLAG.edge then local E = package.loaded["est"] local b = math.rad(E.s.track or E.s.belly)
                    cx, cz = sim.p[1] + r * math.cos(b), sim.p[3] + r * math.sin(b) end
                cmd(string.format("orbit %.0f %.0f %d 90", cx, cz, r)) phase = "wingorbit" marks.orT = T
            else cmd("goto 10 90 10") phase = "wingback" end
        end
        if phase == "wingorbit" and T > marks.orT + ((FLAG.bigorbit or FLAG.hugeorbit) and 80 or 40) then mark("orbit done") marks.arrT = T - 3 phase = "wingturn" end
        if phase == "wingback" and N.mode == "HOLD" and N.goal then mark("arrived back") marks.arrT = T - 2 phase = "arrived2" end
    elseif phase == "hold" and T > marks.holdT + 4 then cmd("goto 14 84 6") phase = "goto" end
    if phase == "goto" and N.mode == "HOLD" and N.goal then mark("arrived") phase = "arrived" marks.arrT = T end
    if phase == "arrived" and T > marks.arrT + 2 then cmd("orbit 14 6 16 84") phase = "orbit" end
    if phase == "orbit" and N.mode == "ORBIT" and not marks.orbitT then mark("orbiting") marks.orbitT = T end
    if phase == "orbit" and marks.orbitT and T > marks.orbitT + 10 then cmd("hold") phase = "orbitdone" marks.odT = T end
    if phase == "orbitdone" and T > marks.odT + 8 then marks.arrT = T - 2 phase = "arrived2" end
    if phase == "arrived2" then sim.capacity = math.max(3, (tonumber(require("model").engines) or 7) - 4) * ENGINE_SU mark("4 engines out") phase = "lowpower" marks.lpT = T end
    if phase == "lowpower" and T > marks.lpT + 4 then hwst.coal = 3 mark("fuel drained") phase = "lowfuel" end
    if phase == "lowfuel" and N.after == "DOCKHOLD" then mark("rth") phase = "rth" end
    if phase == "rth" and N.mode == "DOCKHOLD" and N.ready then
        mark("steady at dock") hwst.conn = "arm_conn" hwst.heldAt = V.copy(sim.p) hwst.held = true phase = "latched"
    end
    if phase == "latched" and N.mode == "DOCKED" then mark("docked") phase = "done" end
    -- docked: the arm restarts everything -> the drone reboots (os.reboot) to load new code
    if phase == "done" and not marks.quitSent then marks.quitSent = true CC.deliver(89, {from = 89, by = "clarm"}, "dr_restart") end
end

-- strict globals: record reads of names nobody defined (typos like cfg for D.cfg)
undefGlobals = {}
local OPTIONAL = {sublevel = true, ship = true, aero = true, cc_sable = true, jit = true}
setmetatable(_G, {__index = function(_, k)
    if not OPTIONAL[k] then undefGlobals[k] = (undefGlobals[k] or 0) + 1 end
end})
local rebooted = false
os.reboot = function() rebooted = true end
local ok, err = CC.run(function() dofile(SRCDIR .. "drone.lua") end, FLAG.wing and 420 or 240)
setmetatable(_G, nil)
say(string.format("run ended: %s %s at T=%.1f", tostring(ok), tostring(err), CC.T))

if FLAG.dump then                                     -- write the flight logs out (analysis)
    for k, v in pairs(CC.files) do
        if k:find("flight") then local h = io.open(SIMDIR .. "dump_" .. k:gsub("[/\\]", "_"), "w") h:write(v) h:close() end
    end
end
-- ---------------------------------------------------------------- checks
local errs = {}
for _, e in ipairs(events) do if e:find("ERROR") or e:find("FATAL") then errs[#errs + 1] = e end end
local files = {}
for k in pairs(CC.files) do files[#files + 1] = k end
table.sort(files)
local function check(name, cond, extra) say(string.format("%-34s %s %s", name, cond and "PASS" or "FAIL", extra or "")) return cond end
local all = true
all = check("drone.lua ran and quit cleanly", ok, ok and "" or tostring(err)) and all
all = check("no ERROR/FATAL events", #errs == 0, errs[1] or "") and all
all = check("elevon bearings never place + assembled", hwst.bmode[1] == "rotate_never_place" and hwst.bmode[2] == "rotate_never_place"
    and hwst.asm[1] and hwst.asm[2], tostring(hwst.bmode[1]) .. " " .. tostring(hwst.bmode[2])) and all
all = check("boots PARKED (not latched)", marks["parked at boot"] ~= nil) and all
all = check("launch refused while unlatched", marks["launch refused unlatched"] ~= nil) and all
all = check("latch -> DOCKED", marks["docked on latch"] ~= nil) and all
all = check("connector relay on while docked", marks["connector powered docked"] ~= nil) and all
all = check("conn / conn off (relay off)", marks["conn query + conn off"] ~= nil) and all
all = check("conn auto (docked: relay on again)", marks["conn auto"] ~= nil) and all
all = check("no undefined globals read", next(undefGlobals) == nil, (function() local t = {} for k in pairs(undefGlobals) do t[#t + 1] = k end return table.concat(t, " ") end)()) and all
all = check("setdock records the connector pose", marks["setdock recorded the connector"] ~= nil) and all
all = check("dockat moves / restores the dock point", marks["dockat moved the dock point"] ~= nil and marks["dockat home"] ~= nil) and all
all = check("backwards props caught on the arm", marks["backwards caught"] ~= nil and (marks.ready or 0) > marks["backwards caught"],
    marks.pushAtCatch and string.format("pushed %.2f tail-first", -marks.pushAtCatch) or "") and all
all = check("flipped signs saved to drone.cfg", marks["flipped signs saved"] ~= nil) and all
all = check("released only with thrust forward", marks["released pushing forward"] ~= nil) and all
all = check("launched (spin-up ready, released)", marks.ready ~= nil, marks.ready and string.format("ready at %.1fs", marks.ready) or "") and all
all = check("hold after launch", marks.hold ~= nil) and all
if FLAG.wing then
all = check("wing: kept height wing-borne (cruise alt 90, max 5 below)", stats.wingMinY > 85, string.format("min y %.1f", stats.wingMinY)) and all
if FLAG.orbit then all = check("wing: orbit wing-borne, height kept", stats.orbitMaxWc > 0.9 and stats.orbitMinY > 85,
    string.format("orbit wc max %.2f min y %.1f", stats.orbitMaxWc, stats.orbitMinY)) and all end
say(string.format("top speed %.1f b/s: nose %.0f deg above horizontal, y %.1f; max prop rpm %.0f", stats.maxVh2 or 0,
    stats.noseAtTop or 0, stats.altAtTop or 0, stats.maxRpm or 0))
say(string.format("flattest nose while wing-borne: %.0f deg above horizontal", math.deg(math.asin(math.max(-1, math.min(1, stats.minNoseUp))))))
all = check("wing: out and back", marks["arrived out"] ~= nil and marks["arrived back"] ~= nil) and all
all = check("wing: fully wing-borne (wc 1)", stats.maxWc > 0.95, string.format("wc max %.2f, %.0f s over 0.3, top speed %.1f b/s",
    stats.maxWc, stats.wingSecs, stats.maxVh)) and all
all = check("wing: never upside down (dorsal not down) wing-borne", stats.minDorsalUp > -0.2,
    string.format("min dorsal.up %.2f%s", stats.minDorsalUp, stats.minDorsalAt and (" at " .. stats.minDorsalAt) or "")) and all
else
all = check("goto arrived", marks.arrived ~= nil) and all
all = check("orbit flown", marks.orbiting ~= nil) and all
all = check("hover-only: no wing blend (no cfg.wingFlight)", stats.maxWc == 0,
    string.format("wc %.2f, top speed %.1f b/s", stats.maxWc, stats.maxVh)) and all
end
all = check("never overstressed", stats.overTicks == 0, string.format("max load %.0f%% of capacity", stats.maxLoadFrac * 100)) and all
all = check("low fuel -> RTH", marks.rth ~= nil) and all
all = check("dock hold steady + latched", marks["steady at dock"] ~= nil) and all
all = check("spun down to DOCKED", marks.docked ~= nil) and all
local function evHas(pat) for _, e in ipairs(events) do if e:find(pat) then return true end end return false end
all = check("restart refused while flying", evHas("RESTART asked by clarm 89: refused, not while flying")) and all
all = check("restart while docked -> reboot", rebooted and evHas("RESTART asked by clarm 89: restarting")) and all
all = check("never fell", stats.minY > HOME[2] - 3, string.format("min y %.1f at t %.1f", stats.minY, stats.minYt or -1)) and all
all = check("flight log written", (function() for _, f in ipairs(files) do if f:find("flight") then return true end end end)(), table.concat(files, " ")) and all
if not all or verbose or FLAG.events then for _, e in ipairs(events) do if verbose or e:find("STRESS") or e:find("FUEL") or e:find("FAILSAFE") or e:find("MODE") or e:find("WING") or e:find("ERROR") then say("  " .. e) end end end
say(all and "ALL PASS" or "SOME FAILED")

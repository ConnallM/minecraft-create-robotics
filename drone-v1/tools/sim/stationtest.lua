-- stationtest.lua: the station against a scripted drone and arm (no physics):
-- a dock by hand (drone PARKED, arm `dock drone keep`), launch, a goto, recovery, then a
-- replay of the recording.
--   python -I runlua.py stationtest.lua [show]     (show = print every monitor page)
--   python -I runlua.py stationtest.lua remote     the same flight from a remote.cmd script,
--                                                  then a second script that must stop at a refusal
--   python -I runlua.py stationtest.lua restart    restart: refused while flying, then typed and from the arm
local say = print
local CC = dofile(SIMDIR .. "ccstub.lua")
package.path = SIMDIR .. "../../../6dof-v2/src/master/?.lua;" .. package.path
local show = arg and arg[1] == "show"
local remote = arg and arg[1] == "remote"
local restart = arg and arg[1] == "restart"

CC.addModem()
local mon = CC.addMonitor(100, 52)

local DRONE, ARM, ST = 130, 89, 200
-- ---------------------------------------------------------------- fake drone
local d = {mode = "PARKED", p = {10, 70, 10}, v = {0, 0, 0}, conn = false, ready = false, t0 = 0,
    home = {dock = {10, 70, 10}, belly = 90}, plan = 0, rot = {0, 0}, pitch = 60}     -- docked 30 deg off vertical
local function setMode(m) d.mode, d.t0, d.ready = m, CC.T, false CC.deliver(DRONE, {kind = "MODE", text = m}, "dr_event") end
local function goal(g, after)
    d.goal, d.after = g, after
    d.plan = d.plan + 1
    CC.deliver(DRONE, {path = {{(d.p[1] + g[1]) / 2, g[2], (d.p[3] + g[3]) / 2}}, goal = g, from = {d.p[1], d.p[2], d.p[3]},
        alt = g[2], mode = "GOTO", id = DRONE}, "dr_plan")
    setMode("GOTO")
end
local function droneCmd(m, from)
    if m.cmd == "ping" then d.lastPing = CC.T return end
    local w = {}
    for a in (m.line or m.cmd or ""):gmatch("%S+") do w[#w + 1] = a end
    local c, ok, msg = w[1], true, "ok"
    if c == "kill" then setMode("KILL")
    elseif c == "launch" then if d.mode == "DOCKED" then setMode("PRELAUNCH") else ok, msg = false, "not docked" end
    elseif c == "goto" then goal({tonumber(w[2]), tonumber(w[3]), tonumber(w[4])}, "HOLD")
    elseif c == "rth" then local h = d.dockPt or d.home.dock goal({h[1] - 12, h[2], h[3]}, "DOCKHOLD")
    elseif c == "dockat" then d.dockPt = {tonumber(w[2]) - 1, tonumber(w[3]), tonumber(w[4])} d.dockats = (d.dockats or 0) + 1
    else ok, msg = false, "?" end
    if m.seq then CC.deliver(DRONE, {seq = m.seq, ok = ok, msg = msg, id = DRONE}, "dr_ack") end
end
local function droneTick(T, dt)
    local m = d.mode
    if m == "PRELAUNCH" then
        d.rot = {math.min(60, (T - d.t0) * 20), math.min(60, (T - d.t0) * 20)}
        d.ready = T - d.t0 > 3
        if not d.conn then setMode("LAUNCH") end
    elseif m == "LAUNCH" then
        d.v = {0, 3, 0}
        if T - d.t0 > 3 then setMode("HOLD") d.v = {0, 0, 0} end
    elseif m == "GOTO" or m == "DOCKHOLD" then
        local g = m == "GOTO" and d.goal or (d.dockPt or d.home.dock)
        local dx, dy, dz = g[1] - d.p[1], g[2] - d.p[2], g[3] - d.p[3]
        local L = math.sqrt(dx * dx + dy * dy + dz * dz)
        local sp = m == "GOTO" and math.min(12, L) or math.min(1, L)
        d.v = L > 1e-3 and {dx / L * sp, dy / L * sp, dz / L * sp} or {0, 0, 0}
        if m == "GOTO" and L < 1 then
            if d.after == "DOCKHOLD" then setMode("DOCKHOLD") else setMode("HOLD") d.v = {0, 0, 0} end
        end
        if m == "DOCKHOLD" then d.ready = L < 0.25 end
        if d.p[2] > 72 and math.random() < 0.2 then
            CC.deliver(DRONE, {pts = {{d.p[1] + 20, 64 + math.random(0, 10), d.p[3] + math.random(-10, 10)}}, id = DRONE}, "dr_obs")
        end
    elseif m == "LATCHED" then
        d.v = {0, 0, 0}
        d.rot = {math.max(0, d.rot[1] - 20 * dt), math.max(0, d.rot[2] - 20 * dt)}
        if T - d.t0 > 3 then setMode("DOCKED") end
    end
    if m == "DOCKHOLD" and d.conn then setMode("LATCHED") end
    if m == "PARKED" and d.conn then setMode("DOCKED") end
    if m == "DOCKED" and not d.conn then setMode("PARKED") end
    for i = 1, 3 do d.p[i] = d.p[i] + d.v[i] * dt end
end
local nextTele = 0
local function droneTele(T)
    if T < nextTele then return end
    nextTele = T + 0.2
    local sp = math.sqrt(d.v[1] ^ 2 + d.v[2] ^ 2 + d.v[3] ^ 2)
    CC.deliver(DRONE, {id = DRONE, mode = d.mode, status = "fake", ready = d.ready, p = {d.p[1], d.p[2], d.p[3]},
        v = {d.v[1], d.v[2], d.v[3]}, speed = sp, pitch = d.pitch, att = d.att, heading = 0, belly = 90, conn = d.conn, connRelay = true, home = d.home,
        connP = {d.p[1] + 1, d.p[2], d.p[3]},
        dockConn = (function() local h = d.dockPt or d.home.dock return {h[1] + 1, h[2], h[3], 1, 0, 0} end)(),
        rot = d.rot, rpm = d.rot, el = {0, 0}, elm = {1, -1}, link = d.lastPing and (T - d.lastPing),
        vcmd = {d.v[1], d.v[2], d.v[3]}, amax = 6, sens = {down = 12, fwd_nose = nil}, tickMs = 30, late = 0,
        kT = 4.5, kA = 1, fuel = 945, fuelAll = 5665, fuelItems = 0, fuelFrac = 0.187, lit = 8, engines = 11, stress = {load = 9000, cap = 16384, capMax = 22528, gen = 16384/22528, use = 9000/16384, propMax = 140}, cT = 1, cA = 1, plan = d.plan, goal = d.goal, after = d.after, ts = os.epoch()}, "dr_tele")
end

-- ---------------------------------------------------------------- fake arm
local arm = {busy = false, holding = nil, job = nil}
local function armCmd(m, from)
    local c = m.line:match("^%s*(%S+)")
    local function reply(t) t.seq = m.seq CC.deliver(ARM, t, "cl6_status") end
    if c == "release" then
        if arm.holding then
            reply({ok = true, msg = "releasing"})
            arm.holding, arm.busy = nil, false
            d.conn = false
            reply({done = true, ok = true, msg = "done"})
        else reply({ok = true, msg = "running"}) d.conn = false reply({done = true, ok = true, msg = "done"}) end
    elseif c == "stop" then reply({ok = true, msg = "stopping"}) arm.busy = false arm.job = nil
    elseif c == "launchpose" then
        -- with a spot saved (remote run): the drone ends nose-up there in 2 s; without: refused
        arm.launchposes = (arm.launchposes or 0) + 1
        if arm.spot then reply({ok = true, msg = "moving"}) arm.orientSeq, arm.orientT, arm.lpMsg = m.seq, CC.T, "at the launch spot, nose 0.2 deg from vertical"
        else reply({ok = true, msg = "moving"}) reply({done = true, ok = false, msg = "no launch spot saved (launchpose find)"}) end
    elseif c == "orient" then
        -- the arm turns the held drone nose-up (2 s); handled in its hold loop, busy or not
        reply({ok = true, msg = "turning"})
        arm.orientSeq, arm.orientT = m.seq, CC.T
        arm.orients = (arm.orients or 0) + 1
    elseif arm.busy then reply({ok = false, msg = "busy"})
    elseif c == "dockplan" then
        -- the first plan moves the spot up a block; a re-plan (avoid) moves it once more
        arm.plans = (arm.plans or 0) + 1
        arm.planLines = arm.planLines or {}
        arm.planLines[#arm.planLines + 1] = m.line
        local x, y, z = m.line:match("^dockplan ([-%d.]+) ([-%d.]+) ([-%d.]+)")
        reply({ok = true, msg = "running"})
        reply({done = true, ok = true, msg = string.format("move %.2f %.2f %.2f", tonumber(x), tonumber(y) + 1, tonumber(z))})
    elseif m.line:match("^dock drone") then
        reply({ok = true, msg = "running"})
        arm.docks = (arm.docks or 0) + 1
        arm.busy, arm.job, arm.jt = true, "dock", CC.T
        arm.target = m.drone
        arm.failThis = arm.failNext
        arm.failNext = false
        arm.seq = m.seq
    end
end
local nextBeat = 0
local function armTick(T)
    if arm.orientSeq and T - arm.orientT > 2 then
        d.pitch = 89.7
        CC.deliver(ARM, {seq = arm.orientSeq, done = true, ok = true, msg = arm.lpMsg or "nose 0.3 deg from vertical"}, "cl6_status")
        arm.orientSeq, arm.lpMsg = nil, nil
    end
    if T >= 40 and not arm.failArmed then arm.failArmed, arm.failNext = true, true end   -- recover's first try fails
    if arm.job == "dock" and arm.failThis and T - arm.jt > 6 then
        -- this try never latches: the arm gives up
        arm.job, arm.busy = nil, false
        CC.deliver(ARM, {seq = arm.seq, done = true, ok = true, msg = "stopped"}, "cl6_status")
    end
    if arm.job == "dock" and T - arm.jt > 6 then
        arm.job = nil
        d.conn = true
        arm.holding = arm.target or "?"
    end
    if T >= nextBeat then
        nextBeat = T + 1
        CC.deliver(ARM, {beat = true, busy = arm.busy, holding = arm.holding, powered = true}, "cl6_status")
    end
end
-- start parked and not held: the first job is a dock by hand

-- ---------------------------------------------------------------- wiring
local sent = {}
CC.net = function(to, m, proto)
    sent[#sent + 1] = string.format("t=%.1f %s->%s %s", CC.T, proto, tostring(to), m.line or m.cmd or "")
    if proto == "dr_cmd" and (to == nil or to == DRONE) then droneCmd(m, ST) end
    if proto == "cl6_cmd" and (to == nil or to == ARM) then armCmd(m, ST) end
end
local lastT = 0
local pages = {}
CC.tick = function(T)
    droneTick(T, T - lastT)
    lastT = T
    armTick(T)
    droneTele(T)
end
CC.lines = {
    {1, "help"},
    {2, "launch"},                -- refused: PARKED, nobody holding it
    {3, "dock"},
    {13, "launch"},
    {26, "goto 60 80 -40"},
    {34, "page profile"}, {35, "page flight"}, {36, "page map"},
    {40, "recover"},
    {110, "page dock"},
    {150, "status"},
    {153, "quit"},
}
-- snapshots of the monitor, and of the terminal's header line
local headAt = {{2.5, "parked"}, {5, "latched, arm not holding yet"}, {12, "docked"}}
local snapAt = {{33.5, "map (cruise)"}, {34.6, "profile"}, {35.6, "flight"}, {110.6, "dock"}}
local heads = {}
local oldTick = CC.tick
CC.tick = function(T)
    oldTick(T)
    if headAt[1] and T >= headAt[1][1] then
        heads[#heads + 1] = CC.windows[1].dump():match("^[^\n]*")
        table.remove(headAt, 1)
    end
    if snapAt[1] and T >= snapAt[1][1] then
        pages[#pages + 1] = {snapAt[1][2], mon.dump()}
        table.remove(snapAt, 1)
    end
end

if remote then
    arm.spot = true
    CC.lines = {{1, "help"}, {165, "quit"}}
    local stage = 0
    local tumbleAt
    local t2 = CC.tick
    CC.tick = function(T)
        t2(T)
        local log = CC.files["station.log"] or ""
        if stage == 0 and T >= 2 then
            stage = 1
            CC.files["remote.cmd"] = "# mission\ndock\nlaunch\n\ngoto 60 80 -40\nwaitfor HOLD 60\nwait 2\nrecover\n"
        elseif stage == 1 and log:find("RDONE") then
            stage = 2
            CC.files["remote.cmd"] = "status\nlaunch\n"
        elseif stage == 2 and log:find("RERR line 1") then
            -- the drone tumbles during a wait: the script must stop before recover
            stage = 3
            CC.files["remote.cmd"] = "goto 60 80 -40\nwait 30\nrecover\n"
            tumbleAt = T + 4
        elseif stage == 3 and tumbleAt and T >= tumbleAt then
            d.att, tumbleAt = 95, nil
        end
    end
end

-- restart: typed while the drone flies (refused), typed while parked (broadcast + re-run),
-- then the re-run station gets dr_restart from the arm (too soon: ignored; later: restarts)
local shellRuns = {}
shell = {run = function(p) shellRuns[#shellRuns + 1] = p return true end,
    getRunningProgram = function() return "station.lua" end}
if restart then
    CC.lines = {{1, "help"}, {3, "restart"}, {6, "restart"}}
    local t2 = CC.tick
    CC.tick = function(T)
        t2(T)
        if T >= 2 and T < 4 and d.mode ~= "HOLD" then setMode("HOLD") end
        if T >= 4 and d.mode == "HOLD" then setMode("PARKED") end
    end
end

local undef = {}
setmetatable(_G, {__index = function(_, k) undef[k] = true end})
local ok, err = CC.run(function() dofile(SRCDIR .. "../station/station.lua") end, 170)
setmetatable(_G, nil)
say("run:", ok, err)
local radio1 = table.concat(sent, "\n")
if restart then
    -- the station runs again (as shell.run would): an arm dr_restart 3 s in is ignored, at 13 s obeyed
    CC.T, CC.queue, CC.timers = 0, {}, {}
    CC.lines = {}
    local t3 = CC.tick
    CC.tick = function(T)
        t3(T)
        if T >= 3 and T < 3.1 then CC.deliver(ARM, {from = ARM, by = "clarm"}, "dr_restart") end
        if T >= 13 and T < 13.1 then CC.deliver(ARM, {from = ARM, by = "clarm"}, "dr_restart") end
    end
    local o2, e2 = CC.run(function() dofile(SRCDIR .. "../station/station.lua") end, 40)
    say("rerun:", o2, e2)
end

-- ---------------------------------------------------------------- results
local log = CC.files["station.log"] or ""
local function has(pat) return log:find(pat) ~= nil end
local function count(pat) return select(2, log:gsub(pat, "")) end
local checks = restart and {
    {"refused while flying", has("RESTART refused %(typed%): the drone is flying %(HOLD%)")},
    {"typed restart broadcast once", select(2, radio1:gsub("dr_restart", "")) == 1},
    {"station re-ran itself", #shellRuns >= 1 and shellRuns[1] == "station.lua"},
    {"dr_restart right after start ignored", count("RESTART clarm") == 1},
    {"dr_restart from the arm restarts it", has("RESTART clarm 89") and #shellRuns == 2},
    {"no echo of the arm's restart", select(2, table.concat(sent, "\n"):gsub("dr_restart", "")) == 1},
} or remote and {
    {"script read", has("RCMD script: 6 lines")},
    {"dock done (remote)", has("JOB dock done")},
    {"launch done (remote)", has("JOB launch done")},
    {"goto waited for launch", (function() local a, b = log:find("JOB launch done"), log:find("drone #%d+: goto") return a and b and a < b end)()},
    {"recover only after HOLD + wait", (function() local a, b = log:find("RCMD 5/6 wait 2"), log:find("JOB recover started") return a and b and a < b and has("RCMD 4/6 waitfor HOLD") end)()},
    {"recover done (remote)", has("JOB recover done")},
    {"first script finished", has("RDONE script finished")},
    {"refusal ends the script", has("RERR line 1 'status': drone refused")},
    {"nothing after the refusal", select(2, log:gsub("drone #%d+: launch", "")) == 1},
    {"launch went to the launch spot, no orient", has("launch: at the launch spot") and (arm.orients or 0) == 0},
    {"tumble ends the script", has("RERR line 2 'wait 30': drone lost attitude")},
    {"no recover after the tumble", select(2, log:gsub("JOB recover started", "")) == 1},
} or {
    {"launch refused while parked", has("launch failed at 'checks': drone is PARKED")},
    {"dock by hand done", has("JOB dock done: docked")},
    {"header PARKED > not yet > DOCKED", false},
    {"launch done", has("JOB launch done")},
    {"no spot: launchpose refused -> orient fallback", has("no launch spot saved") and (arm.launchposes or 0) >= 1},
    {"launch turned it nose-up before spinning", (function()
        local a, b = log:find("arm #%d+: orient"), log:find("drone #%d+: launch")
        return a and b and a < b and has("drone nose%-up") end)()},
    {"arm released during launch", has("arm #%d+: release")},
    {"goto sent", has("drone #%d+: goto 60 80 %-40")},
    {"recover done", has("JOB recover done")},
    {"planned with the arm ahead (pre)", false},
    {"drone sent to the arm's spot (dockat)", false},
    {"failed try -> re-plan (avoid) -> docked", has("re%-planning %(try 2%)") and has("after 2 tries")},
    {"arm docked with keep", has("arm #%d+: dock drone keep")},
    {"no other job failures", select(2, log:gsub("failed at", "")) == 1 and not has("JOB dock failed")},
    {"telemetry csv", false},
    {"recording", false},
}
local recFile
local function checkNamed(name, v) for _, c in ipairs(checks) do if c[1] == name then c[2] = v end end end
for i, c in ipairs(checks) do
    if c[1] == "planned with the arm ahead (pre)" then c[2] = arm.planLines ~= nil and arm.planLines[1]:find(" pre$") ~= nil
    elseif c[1] == "drone sent to the arm's spot (dockat)" then c[2] = (d.dockats or 0) >= 2
    elseif c[1]:find("avoid") then c[2] = c[2] and arm.planLines ~= nil and #arm.planLines >= 2 and arm.planLines[2]:find("avoid") ~= nil end
end
local function hm(i) return ((heads[i] or ""):gsub("_", " ")):match("^ drone %S+ (%S+)") or "" end
if not remote and not restart then checks[3][2] = hm(1) == "PARKED" and hm(2) ~= "DOCKED" and hm(3) == "DOCKED"
if not checks[3][2] then for i = 1, 3 do say("header " .. i .. ": " .. tostring(heads[i])) end end end
for k, v in pairs(CC.files) do
    if k:match("_tele%.csv$") then checkNamed("telemetry csv", select(2, v:gsub("\n", "")) > 50) end
    if k:match("_rec%.csv$") then checkNamed("recording", select(2, v:gsub("\n", "")) > 50) recFile = k end
end
for _, l in ipairs(sent) do if show then say(l) end end
say("--- station.log")
for l in log:gmatch("[^\n]+") do say(l:sub(12)) end
if show then
    for _, p in ipairs(pages) do say("=== monitor: " .. p[1]) say(p[2]) end
end
do local t = {} for k in pairs(undef) do t[#t + 1] = k end
   checks[#checks + 1] = {"no undefined globals read " .. table.concat(t, " "), #t == 0} end
local bad = 0
for _, c in ipairs(checks) do say(string.format("%-28s %s", c[1], c[2] and "PASS" or "FAIL")) if not c[2] then bad = bad + 1 end end

-- replay the recording (fresh station state, same files) at 8x
if recFile then
    CC.T, CC.queue, CC.timers = 0, {}, {}
    CC.files["station.log"] = ""
    CC.tick = nil
    CC.net = function() end
    CC.lines = {{0.5, "replay " .. recFile .. " 8"}, {25, "quit"}}
    snapAt = {}
    local ok2, err2 = CC.run(function() dofile(SRCDIR .. "../station/station.lua") end, 40)
    local rlog = CC.files["station.log"] or ""
    local r = rlog:find("JOB replay done") ~= nil and rlog:find("JOB launch") == nil
    say(string.format("%-28s %s", "replay", r and "PASS" or "FAIL"), ok2, err2)
    if not r then bad = bad + 1 for l in rlog:gmatch("[^\n]+") do say("  " .. l:sub(12)) end end
    if show then say("=== monitor after replay") say(mon.dump()) end
end
say(bad == 0 and "ALL PASS" or (bad .. " FAILED"))

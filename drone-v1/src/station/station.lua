-- station.lua: the drone station (master terminal + advanced monitor).
--
-- Talks to the drone (dr_cmd / dr_ack / dr_tele / dr_plan / dr_obs / dr_event) and
-- to the arm master (cl6_cmd -> cl6_status), draws the monitor (view.lua), runs the
-- launch / recovery sequences, pings the drone once a second (the drone flies home
-- if it stops hearing us), and records everything it receives so a flight can be
-- replayed on the monitor later.
--
-- Files on this computer:
--   station.log            events "<epoch ms> S <KIND> <text>" (log.lua, rotated at 200 kB)
--   data/*_tele.csv        telemetry, 5 Hz, plus prediction error
--   data/*_rec.csv         every message received: t_ms,proto,serialised table (for replay)
--   station.cfg            optional {drone = <id>, arm = <id>} to pin the computer ids
--
-- Commands (terminal; type help):
--   goto x [y] z | fly x z [alt] | orbit x z [r] [alt] | hold | rth | descend | kill
--   setdock | learn on|off | bench props|elevons | conn on|off|auto | save | status  -> the drone
--   dock              dock by hand: props off, you move the drone into the arm's reach, the
--                     arm tracks it (dock drone keep) and holds it once both connectors latch
--   launch            the arm takes the drone to its launch spot (arm launchpose; `arm launchpose
--                     find` once to pick one), it spins up there, the arm lets go when it is ready
--   (DOCKED is shown only when the drone's connector is latched AND the arm says it holds it)
--   recover           drone flies home and hovers, the arm docks it and keeps hold
--   release           the arm lets go (no checks)        arm <line>  any arm command
--   stop              stop the running sequence and the arm's task (drone keeps flying)
--   page map|profile|flight|dock   zoom <blocks per px>   center [x z]   clear trail|map
--   mark <text>       note in the logs                   replay <file> [speed]
--   quit
--
-- Remote scripts: write commands, one per line, to remote.cmd on this computer (on the PC:
-- computercraft/computer/<station id>/remote.cmd). The station reads and deletes the file and
-- runs the lines in order, exactly as if typed, waiting for each one to finish first:
--   drone commands wait for the drone's ack, arm lines for the arm to say done, launch /
--   recover / dock for the whole sequence. A refusal or a failed sequence ends the script.
-- Script-only lines:  wait <s>   waitfor <MODE> [timeout s]   (e.g. waitfor ORBIT 120)
--   # comment lines and blank lines are skipped. The drone tumbling (attitude error > 60 deg for
--   1.5 s) or going to KILL also ends it. Typing stop or kill ends a running script;
--   a new remote.cmd replaces it. Logged in station.log as RCMD / RDONE / RERR.
local G = require("log")
local view = require("view")

G.FILE, G.WHO = "station.log", "S"

local S = {
    tele = nil, teleT = nil, teleAge = nil, droneId = nil,
    plan = nil, planVersion = 0, trail = {}, obs = {}, events = {}, home = nil,
    pred = nil, predErr = nil, predHist = {}, dockHist = {},
    arm = {}, armId = nil, acks = {}, seq = 0,
    job = nil, replay = false, quit = false,
    lastJob = nil,                 -- {name, ok, msg} of the last sequence that ended
    scriptGen = 0,                 -- bumped by stop / kill: a running remote script ends
}
local cfg = {}
local TRAIL_MAX = 1500
local LAUNCH_PITCH = 80      -- deg: nose at least this far up before the props spin (else the arm turns it)
local modem

-- ---------------------------------------------------------------- terminal
local tw, th = term.getSize()
local top = term.current()
local head = window.create(top, 1, 1, tw, 1)
local logw = window.create(top, 1, 2, tw, th - 2)
local inw = window.create(top, 1, th, tw, 1)

local COL = {ERR = colors.red, KILL = colors.red, WARN = colors.orange, JOB = colors.lightBlue, DRONE = colors.white,
    ARM = colors.yellow, ACK = colors.lightGray, CMD = colors.cyan}
local function say(kind, text)
    logw.setTextColor(COL[kind] or colors.lightGray)
    local w = tw
    local line = string.format("%s %s", kind, text)
    while #line > 0 do
        logw.scroll(1)
        logw.setCursorPos(1, th - 2)
        logw.write(line:sub(1, w))
        line = line:sub(w + 1)
    end
    inw.restoreCursor()
end
G.echo = function(kind, text) say(kind, text) end
local function ev(kind, fmt, ...) G.ev(kind, fmt, ...) end

local function event(text)
    S.events[#S.events + 1] = text
    if #S.events > 50 then table.remove(S.events, 1) end
end

-- docked = BOTH sides say so: the drone's connector reports a latch and the arm's
-- heartbeat says it is holding (dock ... keep). Anything less is shown as what it is.
local function armHolding()
    local a = S.arm
    return a.holding ~= nil and a.holding ~= false and a.t ~= nil and os.clock() - a.t < 3
end
local function bothDocked()
    return S.tele ~= nil and (S.teleAge or 99) < 2 and S.tele.conn and S.tele.mode == "DOCKED" and armHolding()
end
local function modeLabel(t)
    if (S.teleAge or 99) > 2 then return "NO LINK" end
    local m = t.mode or "?"
    if m == "DOCKED" and not armHolding() then return "LATCHED-arm not holding" end
    if m == "PARKED" and armHolding() then return "PARKED-arm holding, no latch" end
    return m
end

local function header()
    local t = S.tele or {}
    head.setBackgroundColor(colors.gray)
    head.clear()
    head.setCursorPos(1, 1)
    head.setTextColor(colors.white)
    local a = S.arm
    head.write(string.format(" drone %s %s | %s | fuel %s%s | arm %s%s | %s",
        tostring(S.droneId or "?"), modeLabel(t),
        t.p and string.format("%.0f %.0f %.0f %.1fb/s", t.p[1], t.p[2], t.p[3], t.speed or 0) or "-",
        t.fuelFrac and string.format("%.0f%%", t.fuelFrac * 100) or t.fuel and string.format("%.0fs", t.fuel) or "?", (t.stress and t.stress.over) and " OVERSTRESS" or "",
        a.t and (os.clock() - a.t < 3 and (a.busy and "busy" or "idle") or "LOST") or "?",
        a.holding and " holding" or "", S.job and (S.job.name .. ":" .. (S.job.step or "")) or (S.replay and "REPLAY" or "")):sub(1, tw))
    inw.restoreCursor()
end

-- ---------------------------------------------------------------- recording
local datalog
do local ok, d = pcall(require, "datalog") if ok then datalog = d end end
local rec, telew
local function ser(m)
    local ok, s = pcall(textutils.serialize, m, {compact = true})
    if not ok then s = textutils.serialize(m) end
    return (s:gsub("[\r\n]", " "))
end
local function record(proto, m)
    if S.replay or not datalog then return end
    if not rec then rec = datalog.open("rec", {"t_ms", "proto", "msg"}) end
    rec.row(os.epoch("utc"), proto, ser(m))
end

-- ---------------------------------------------------------------- prediction
-- Where will the drone be in the next 10 s? Kinematic: velocity steers toward the
-- planned route (or the commanded velocity) with the drone's acceleration limit,
-- slowing for the goal. Every prediction is kept; 3 s later the gap between what
-- was predicted and where the drone really is goes to the log (model error).
local function predict(t)
    if not (t.p and t.v) then return nil end
    local p = {t.p[1], t.p[2], t.p[3]}
    local v = {t.v[1], t.v[2], t.v[3]}
    local amax = t.amax or 6
    local pts = {}
    if S.plan and S.plan.goal and (t.mode == "GOTO") then
        for _, q in ipairs(S.plan.path or {}) do pts[#pts + 1] = q end
        pts[#pts + 1] = S.plan.goal
    end
    local vc = t.vcmd or {0, 0, 0}
    local cruise = math.max(2, math.sqrt(vc[1] ^ 2 + vc[2] ^ 2 + vc[3] ^ 2))
    local out, idx, dt = {{p[1], p[2], p[3]}}, 1, 0.25
    for k = 1, 40 do
        local want
        if #pts > 0 then
            while idx < #pts do
                local q = pts[idx]
                if (q[1] - p[1]) ^ 2 + ((q[2] or p[2]) - p[2]) ^ 2 + (q[3] - p[3]) ^ 2 < 9 then idx = idx + 1 else break end
            end
            local q = pts[idx]
            local d = {q[1] - p[1], (q[2] or p[2]) - p[2], q[3] - p[3]}
            local L = math.sqrt(d[1] ^ 2 + d[2] ^ 2 + d[3] ^ 2)
            local sp = cruise
            if idx == #pts then sp = math.min(sp, math.sqrt(2 * 0.5 * amax * L)) end
            want = L > 1e-3 and {d[1] / L * sp, d[2] / L * sp, d[3] / L * sp} or {0, 0, 0}
        else
            want = vc
        end
        local dv = {want[1] - v[1], want[2] - v[2], want[3] - v[3]}
        local L = math.sqrt(dv[1] ^ 2 + dv[2] ^ 2 + dv[3] ^ 2)
        local lim = amax * dt
        if L > lim then for i = 1, 3 do dv[i] = dv[i] * lim / L end end
        for i = 1, 3 do v[i] = v[i] + dv[i] p[i] = p[i] + v[i] * dt end
        if k % 2 == 0 then out[#out + 1] = {p[1], p[2], p[3]} end
    end
    return out
end

local function predCheck(t)
    if not t.p then return end
    local now = os.clock()
    -- the prediction made ~3 s ago: its point for "now" is index 1 + 3 s / 0.5 s
    while S.predHist[1] and now - S.predHist[1].t > 3.2 do
        local h = table.remove(S.predHist, 1)
        if now - h.t < 3.6 and h.pts[7] then
            local q = h.pts[7]
            S.predErr = math.sqrt((q[1] - t.p[1]) ^ 2 + (q[2] - t.p[2]) ^ 2 + (q[3] - t.p[3]) ^ 2)
        end
    end
end

-- ---------------------------------------------------------------- messages
local lastTeleRow, lastPred = 0, 0
local function onTele(m, from)
    S.droneId = S.droneId or from
    local prevMode = S.tele and S.tele.mode
    S.tele, S.teleT = m, os.clock()
    if m.home then S.home = m.home end
    if m.mode ~= prevMode and prevMode then event(string.format("mode %s -> %s", prevMode, m.mode)) end
    if m.p then
        local last = S.trail[#S.trail]
        if not last or (last[1] - m.p[1]) ^ 2 + (last[2] - m.p[2]) ^ 2 + (last[3] - m.p[3]) ^ 2 > 0.25 then
            S.trail[#S.trail + 1] = {m.p[1], m.p[2], m.p[3], m = m.mode, leg = S.planVersion}
            if #S.trail > TRAIL_MAX then table.remove(S.trail, 1) end
        end
        local d = m.home and m.home.dock
        if d then
            S.dockHist[#S.dockHist + 1] = {os.clock(), math.sqrt((m.p[1] - d[1]) ^ 2 + (m.p[2] - d[2]) ^ 2 + (m.p[3] - d[3]) ^ 2)}
            while S.dockHist[1] and os.clock() - S.dockHist[1][1] > 30 do table.remove(S.dockHist, 1) end
        end
    end
    predCheck(m)
    if os.clock() - lastPred >= 0.5 then
        lastPred = os.clock()
        S.pred = predict(m)
        if S.pred then S.predHist[#S.predHist + 1] = {t = os.clock(), pts = S.pred} end
    end
    if not S.replay and datalog and os.clock() - lastTeleRow >= 0.19 then
        lastTeleRow = os.clock()
        if not telew then
            telew = datalog.open("tele", {"t_ms", "mode", "phase", "x", "y", "z", "vx", "vy", "vz", "speed", "pitch", "heading",
                "belly", "rot1", "rot2", "rpm1", "rpm2", "el1", "el2", "elm1", "elm2", "att", "ready", "conn", "link",
                "tick_ms", "late", "kT", "kA", "cT", "cA", "pred_err", "arm_busy", "arm_holding", "job"})
        end
        local p, v = m.p or {}, m.v or {}
        local r, c, e, em = m.rot or {}, m.rpm or {}, m.el or {}, m.elm or {}
        telew.row(os.epoch("utc"), m.mode, m.phase, p[1], p[2], p[3], v[1], v[2], v[3], m.speed, m.pitch, m.heading,
            m.belly, r[1], r[2], c[1], c[2], e[1], e[2], em[1], em[2], m.att, m.ready, m.conn, m.link,
            m.tickMs, m.late, m.kT, m.kA, m.cT, m.cA, S.predErr, S.arm.busy, S.arm.holding,
            S.job and (S.job.name .. ":" .. (S.job.step or "")))
    end
end

-- restart all three (clarm 89, the drone, this station) to pick up new code: whichever gets
-- `restart` broadcasts dr_restart once and restarts itself; the others restart without passing
-- it on. Each one checks its own safety (the drone never while flying, the arm never mid-move).
local START_T = os.clock()
local FLYING_MODES = {LAUNCH = true, HOLD = true, GOTO = true, ORBIT = true, DESCEND = true, DOCKHOLD = true}
local RESTART_QUIET = 10            -- s after starting: ignore dr_restart (no echo loops)
local function restartRefusal()
    if S.job then return "busy with " .. S.job.name end
    local md = S.tele and (S.teleAge or 99) < 3 and S.tele.mode
    if md and FLYING_MODES[md] then return "the drone is flying (" .. md .. ")" end
end
local function restartAll(by)
    local why = restartRefusal()
    if why then say("WARN", "restart refused: " .. why) ev("RESTART", "refused (%s): %s", by, why) return false end
    if by == "typed" then
        rednet.broadcast({from = os.getComputerID(), by = "station"}, "dr_restart")
        say("OK", "restart: told the arm and the drone, restarting the station")
    else say("OK", "restart asked by " .. by .. ": restarting the station") end
    ev("RESTART", "%s", by)
    S.restart, S.quit = true, true
    return true
end

local function handle(proto, m, from)
    if type(m) ~= "table" then return end
    if proto == "dr_restart" then
        if from ~= os.getComputerID() and not S.restart and os.clock() - START_T > RESTART_QUIET then
            restartAll(string.format("%s %s", tostring(m.by or "?"), tostring(from)))
        end
        return
    end
    if cfg.drone and proto:sub(1, 3) == "dr_" and from ~= cfg.drone then return end
    if proto == "dr_tele" then onTele(m, from)
    elseif proto == "dr_plan" then
        S.plan = m
        S.planVersion = S.planVersion + 1
        ev("PLAN", "%s goal %s, %d waypoints", tostring(m.mode),
            m.goal and string.format("%.0f %.0f %.0f", m.goal[1], m.goal[2] or 0, m.goal[3]) or "-", m.path and #m.path or 0)
    elseif proto == "dr_obs" then
        for _, p in ipairs(m.pts or {}) do
            local k = math.floor(p[1] / 2) .. "," .. math.floor(p[3] / 2)
            local o = S.obs[k]
            if not o or p[2] > o[2] then S.obs[k] = {p[1], p[2], p[3]} end
        end
    elseif proto == "dr_event" then
        ev("DRONE", "%s %s", tostring(m.kind), tostring(m.text))
        event(string.format("%s %s", tostring(m.kind), tostring(m.text)))
    elseif proto == "dr_ack" then
        S.acks[m.seq or -1] = {ok = m.ok, msg = m.msg, t = os.clock(), from = "drone"}
        ev("ACK", "drone #%s %s %s", tostring(m.seq), m.ok and "ok" or "NO", tostring(m.msg))
    elseif proto == "cl6_status" then
        if cfg.arm and from ~= cfg.arm then return end
        S.armId = S.armId or from
        local a = S.arm
        a.t = os.clock()
        if m.beat then a.busy, a.holding, a.powered = m.busy, m.holding, m.powered
        else
            if m.busy ~= nil then a.busy = m.busy end
            if m.seq then
                local prev = S.acks[m.seq]
                S.acks[m.seq] = {ok = m.ok, msg = m.msg, done = m.done or (prev and prev.done), t = os.clock(), from = "arm"}
                ev("ARM", "#%s %s%s %s", tostring(m.seq), m.done and "done " or "", m.ok and "ok" or "NO", tostring(m.msg))
                if m.done then event("arm: " .. tostring(m.msg)) end
            end
        end
    elseif proto == "cl6_docked" then
        if m.side == "drone" then ev("DOCKED", "drone reports latched") event("drone latched") end
    else return end
    record(proto, m)
end

-- ---------------------------------------------------------------- sending
local function nextSeq() S.seq = S.seq + 1 return S.seq end

local function toDrone(line, quiet)
    if S.replay then say("WARN", "replaying - not sending") return nil end
    local seq = nextSeq()
    local m = {line = line, seq = seq}
    local id = cfg.drone or S.droneId
    if id then rednet.send(id, m, "dr_cmd") else rednet.broadcast(m, "dr_cmd") end
    if not quiet then ev("CMD", "drone #%d: %s", seq, line) end
    return seq
end

local function toArm(line)
    if S.replay then say("WARN", "replaying - not sending") return nil end
    local seq = nextSeq()
    local m = {line = line, seq = seq, drone = cfg.drone or S.droneId}
    local id = cfg.arm or S.armId
    if id then rednet.send(id, m, "cl6_cmd") else rednet.broadcast(m, "cl6_cmd") end
    ev("CMD", "arm #%d: %s", seq, line)
    return seq
end

local function kill(why)
    ev("KILL", "kill sent (%s)", why)
    event("KILL (" .. why .. ")")
    for _ = 1, 3 do rednet.broadcast({cmd = "kill", seq = nextSeq()}, "dr_cmd") end
end

-- ---------------------------------------------------------------- sequences
-- A job is a coroutine run by jobLoop; it polls S (tele, arm, acks). Steps are
-- logged so the log tells exactly where a launch or recovery stopped.
local function step(name)
    S.job.step = name
    ev("JOB", "%s: %s", S.job.name, name)
end
local function fail(msg) error({jobfail = msg}, 0) end
local function waitFor(what, timeout, pred, abortIf)
    local t0 = os.clock()
    while true do
        local r = pred()
        if r then return r end
        if abortIf then local why = abortIf() if why then fail(what .. ": " .. why) end end
        if os.clock() - t0 > timeout then fail(what .. ": timed out after " .. timeout .. " s") end
        sleep(0.1)
    end
end
local function fresh() return S.tele and (S.teleAge or 99) < 2 end
local function mode() return S.tele and S.tele.mode end
-- wait for the drone's ack, then for telemetry sent after it (the drone acks in
-- the same tick it acts, so that telemetry shows the new mode)
local function ack(seq, timeout, what)
    local a = waitFor(what or "reply", timeout or 5, function() return S.acks[seq] end)
    if not a.ok then fail((what or "command") .. " refused: " .. tostring(a.msg)) end
    local t = a.t
    waitFor("telemetry after " .. (what or "command"), 3, function() return S.teleT and S.teleT > t end)
    return a
end
local function lostDrone() if not fresh() then return "lost the drone's telemetry" end end

local JOBS = {}
function JOBS.launch()
    step("checks")
    if not fresh() then fail("no telemetry from the drone") end
    if mode() ~= "DOCKED" then fail("drone is " .. tostring(mode()) .. ", not DOCKED (dock first)") end
    if not S.tele.conn then fail("drone's connector isn't latched to anything") end
    if not (S.arm.t and os.clock() - S.arm.t < 3) then fail("arm master not heard (is clarm running?)") end
    if not armHolding() and S.tele.conn then
        -- latched, but clarm restarted since and forgot: tell it
        step("arm: still holding?")
        local seq = toArm("held drone")
        pcall(waitFor, "arm", 8, function() return armHolding() or (S.acks[seq] and S.acks[seq].done) end)
        -- its done reply can beat the next cl6_status beat (once a second) that says holding
        if S.acks[seq] and S.acks[seq].ok and S.acks[seq].done then pcall(waitFor, "arm beat", 2.5, armHolding) end
    end
    if not armHolding() then fail("the arm isn't holding the drone (dock first)") end
    local function armStillHolds()
        if not armHolding() then return "the arm isn't holding the drone any more" end
        if mode() ~= "DOCKED" then return "drone is " .. tostring(mode()) end
        return lostDrone()
    end
    -- the arm takes it to the launch spot (in front of the arm, nose straight up, room to
    -- climb), wherever it was docked; no spot saved there yet: turned nose-up where it is
    step("moving to the launch spot")
    do
        local seq = toArm("launchpose")
        local r = waitFor("arm moving the drone", 120, function() local a = S.acks[seq] return a and a.done and a end,
            function() local a = S.acks[seq] if a and a.ok == false then return "arm: " .. tostring(a.msg) end return armStillHolds() end)
        local msg = tostring(r.msg):gsub("^fail ", "")
        if msg:match("no launch spot saved") then
            event("no launch spot saved on the arm (arm launchpose find) - turning it where it is")
        elseif r.ok == false or tostring(r.msg):match("^fail") then
            fail("the arm can't take the drone to the launch spot: " .. msg)
        else
            ev("JOB", "launch: %s", msg)
            -- telemetry from after the move
            pcall(waitFor, "drone nose-up", 3, function() return (S.tele.pitch or 0) >= LAUNCH_PITCH end)
        end
    end
    -- docked any way round: the arm turns it nose-up before the props spin
    local pitch = S.tele.pitch or 0
    if pitch < LAUNCH_PITCH then
        step(string.format("turning nose-up (%.0f deg off vertical)", 90 - pitch))
        local seq = toArm("orient")
        local r = waitFor("arm turning the drone", 120, function() local a = S.acks[seq] return a and a.done and a end,
            function()
                local a = S.acks[seq]
                if a and a.ok == false then return "arm: " .. tostring(a.msg) end
                return armStillHolds()
            end)
        if r.ok == false or tostring(r.msg):match("^fail") then fail("the arm can't turn the drone nose-up: " .. tostring(r.msg):gsub("^fail ", "")) end
        waitFor("drone nose-up", 5, function() return (S.tele.pitch or 0) >= LAUNCH_PITCH end)
        ev("JOB", "launch: drone nose-up (%.1f deg off vertical)", 90 - (S.tele.pitch or 0))
        event(string.format("drone nose-up (%.1f deg off vertical)", 90 - (S.tele.pitch or 0)))
    end
    step("spin up")
    ack(toDrone("launch"), 5, "launch")
    local ok, err = pcall(waitFor, "props at speed", 25,
        function() return mode() == "PRELAUNCH" and S.tele.ready end,
        function() if mode() ~= "PRELAUNCH" then return "drone left PRELAUNCH (" .. tostring(mode()) .. ")" end return lostDrone() end)
    if not ok then
        -- the drone stopped its own spin-up (props backwards: it flips them) - still held, no kill
        if mode() == "DOCKED" and S.tele.abort then error("drone stopped: " .. S.tele.abort, 0) end
        kill("launch: not ready") error(err, 0)
    end
    step("release")
    toArm("release")
    ok, err = pcall(waitFor, "let go", 12, function() return mode() ~= "PRELAUNCH" and mode() ~= "DOCKED" end, lostDrone)
    if not ok then kill("launch: the arm didn't let go") error(err, 0) end
    step("climbing")
    waitFor("clear of the arm", 20, function() return mode() ~= "LAUNCH" end,
        function() if mode() == "KILL" then return "drone killed itself" end return lostDrone() end)
    return "launched, drone " .. tostring(mode())
end

function JOBS.recover()
    step("checks")
    if not fresh() then fail("no telemetry from the drone") end
    local m = mode()
    if m == "DOCKED" or m == "LATCHED" or m == "KILL" or m == "PRELAUNCH" then fail("drone is " .. m) end
    if m == "PARKED" then fail("drone is PARKED (props off, not flying): use dock to dock it by hand") end
    if not (S.tele.home and S.tele.home.dock) then fail("drone has no dock point (setdock)") end
    if not (S.arm.t and os.clock() - S.arm.t < 3) then fail("arm master not heard") end
    if S.arm.busy then fail("arm is busy (stop it first)") end
    if mode() ~= "DOCKHOLD" then
        step("flying home")
        ack(toDrone("rth"), 5, "rth")
    end
    -- how far the drone is from where its connector will be at the dock point
    local function offDock()
        local t, dc = S.tele, S.tele.dockConn
        if not (dc and t.connP) then return 99 end
        local dx, dy, dz = t.connP[1] - dc[1], t.connP[2] - dc[2], t.connP[3] - dc[3]
        return math.sqrt(dx * dx + dy * dy + dz * dz)
    end
    local tries, avoid, lastErr = 0, false, nil
    while true do
        tries = tries + 1
        -- 1. agree the spot with the arm while the drone is still away: the arm checks it can
        --    reach it AND glide straight in, else picks the nearest spot it can (the drone
        --    goes there instead), and moves to its approach pose for it ahead of time
        local dc = S.tele.dockConn
        if dc then
            step(tries == 1 and "planning the dock with the arm" or ("re-planning (try " .. tries .. ")"))
            local pre = offDock() > 6 and " pre" or ""             -- never move the arm next to the drone
            local seq = toArm(string.format("dockplan %.3f %.3f %.3f %.4f %.4f %.4f%s%s", dc[1], dc[2], dc[3], dc[4], dc[5], dc[6],
                pre, avoid and " avoid" or ""))
            local r = waitFor("the arm's dock plan", 240, function() local a = S.acks[seq] return a and (a.done or a.ok == false) and a end,
                lostDrone)
            local msg = tostring(r.msg)
            if not r.ok or msg:match("^fail") then fail("arm can't dock the drone near its dock point: " .. msg) end
            local x, y, z = msg:match("^move ([-%d.]+) ([-%d.]+) ([-%d.]+)")
            if x then
                event("arm: dock with the connector at " .. x .. " " .. y .. " " .. z)
                ack(toDrone(string.format("dockat %s %s %s", x, y, z)), 5, "dockat")
            end
        elseif tries == 1 then
            event("no connector pose from the drone (setdock while docked records it) - not planning ahead")
        end
        -- 2. the drone holds still at the spot
        step("settling at the dock point")
        waitFor("steady at the dock point", 300, function() return mode() == "DOCKHOLD" and S.tele.ready end,
            function() local mm = mode() if mm ~= "GOTO" and mm ~= "DOCKHOLD" then return "drone switched to " .. tostring(mm) end return lostDrone() end)
        -- 3. the arm docks it
        step(tries == 1 and "arm docking" or ("arm docking (try " .. tries .. ")"))
        local seq = toArm("dock drone keep")
        local a = waitFor("arm reply", 5, function() return S.acks[seq] end)
        if not a.ok then fail("arm: " .. tostring(a.msg)) end
        local ok, err = pcall(waitFor, "latch", 90, function() return mode() == "LATCHED" or mode() == "DOCKED" end,
            function()
                local r = S.acks[seq]
                if r and r.done then return "arm dock ended: " .. tostring(r.msg) end
                if mode() ~= "DOCKHOLD" then return "drone left DOCKHOLD (" .. tostring(mode()) .. ")" end
                return lostDrone()
            end)
        if ok then break end
        toArm("stop")
        lastErr = type(err) == "table" and err.jobfail or tostring(err)
        if tries >= 3 or not dc or mode() ~= "DOCKHOLD" then error(err, 0) end
        -- 4. didn't latch: the drone backs out to its approach point, the arm picks another spot
        event(string.format("dock try %d failed (%s) - trying another spot", tries, lastErr))
        step("backing out for another try")
        waitFor("arm stopped", 20, function() return not S.arm.busy end, lostDrone)
        ack(toDrone("rth"), 5, "rth")
        waitFor("drone clear of the arm", 60, function() return offDock() > 6 end, lostDrone)
        avoid = true
    end
    step("spinning down")
    waitFor("props off", 15, function() return mode() == "DOCKED" end, lostDrone)
    step("arm confirms")
    waitFor("arm holding", 5, armHolding, lostDrone)
    return "recovered: drone latched and the arm holding it (launch to fly again)" .. (tries > 1 and (" - after " .. tries .. " tries") or "")
end

-- manual dock: the drone sits with its props off (PARKED) and you move it by hand to
-- within the arm's reach, belly connector toward the arm; the arm tracks its beacon like
-- any ship (`dock drone keep`), arms both connectors when lined up, and keeps hold.
-- Done when the drone reports its connector latched AND the arm reports holding.
function JOBS.dock()
    step("checks")
    if not fresh() then fail("no telemetry from the drone") end
    local m = mode()
    if bothDocked() then return "already docked (drone latched, arm holding)" end
    if m == "KILL" then
        -- killed (props already off): clear it, then dock by hand as usual
        step("clearing KILL")
        ack(toDrone("reset"), 5, "reset")
        waitFor("drone out of KILL", 5, function() return mode() ~= "KILL" end, lostDrone)
        m = mode()
    end
    if m ~= "PARKED" and m ~= "DOCKED" then fail("drone is " .. tostring(m) .. " - dock by hand only with the props off") end
    if S.tele.connRelay == false then
        fail("the drone has no connector relay in drone.cfg (run 'drone setup', step 4): its connector can't lock")
    end
    if not (S.arm.t and os.clock() - S.arm.t < 3) then fail("arm master not heard (is clarm running?)") end
    if S.arm.busy and not armHolding() then fail("arm is busy (stop it first)") end
    step("arm tracking - move the drone within reach")
    event("dock: move the drone within the arm's reach, belly toward the arm")
    local seq = toArm("dock drone keep")
    local a = waitFor("arm reply", 5, function() return S.acks[seq] end)
    if not a.ok then fail("arm: " .. tostring(a.msg)) end
    local ok, err = pcall(waitFor, "latch", 900, function() return S.tele.conn and armHolding() end,
        function()
            local r = S.acks[seq]
            if r and r.done and not armHolding() then return "arm dock ended: " .. tostring(r.msg) end
            local mm = mode()
            if mm ~= "PARKED" and mm ~= "DOCKED" then return "drone switched to " .. tostring(mm) end
            return lostDrone()
        end)
    if not ok then toArm("stop") error(err, 0) end
    step("drone confirms")
    waitFor("drone DOCKED", 5, function() return mode() == "DOCKED" end, lostDrone)
    return "docked: drone latched and the arm holding it (launch to fly)"
end

-- replay a recording onto the monitor
function JOBS.replay(file, speed)
    speed = speed or 1
    local h = fs.open(file, "r")
    if not h then fail("can't open " .. file) end
    S.replay = true
    S.trail, S.obs, S.plan, S.tele = {}, {}, nil, nil
    step("playing " .. file)
    local t0, w0
    h.readLine()
    while true do
        local line = h.readLine()
        if not line then break end
        local ts, proto, body = line:match("^(%d+),([%w_]+),(.*)$")
        if ts then
            ts = tonumber(ts)
            if not t0 then t0, w0 = ts, os.clock() end
            local due = w0 + (ts - t0) / 1000 / speed
            if due > os.clock() then sleep(due - os.clock()) end
            local m = textutils.unserialize(body)
            if m then handle(proto, m, m.id) end
            if proto == "dr_tele" then S.teleT = os.clock() end
        end
    end
    h.close()
    S.replay = false
    return "replay finished"
end

local function startJob(name, ...)
    if S.job then say("WARN", "busy with " .. S.job.name .. " (stop first)") return end
    local args = table.pack(...)
    S.job = {name = name, step = "start", t0 = os.clock()}
    S.job.co = coroutine.create(function() return JOBS[name](table.unpack(args, 1, args.n)) end)
    ev("JOB", "%s started", name)
    os.queueEvent("st_job")
end

-- ---------------------------------------------------------------- commands
local DRONE = {["goto"] = 1, fly = 1, orbit = 1, hold = 1, hover = 1, rth = 1, home = 1, descend = 1, setdock = 1,
    learn = 1, bench = 1, save = 1, status = 1, abort = 1, power = 1, balance = 1, conn = 1, dockat = 1, reset = 1, unkill = 1}

local HELP = {
    "goto x [y] z | fly x z [alt] | orbit x z [r] [alt]",
    "reset: clear KILL (props stay off) - dock does it too",
    "hold | rth | descend | kill | setdock | learn on|off | power | balance",
    "bench props|elevons | conn [on|off|auto] | save | status   (-> drone)",
    "dock (by hand) | launch | recover | release | stop | arm <line>",
    "page map|profile|flight|dock | zoom n | center [x z]",
    "clear trail|map | mark <text> | replay <file> [x] | quit",
    "restart: reload clarm, the drone and the station (not while flying)",
    "script: write lines to remote.cmd (+ wait s | waitfor MODE [s])",
}

local function runLine(line)
    local w = {}
    for a in line:gmatch("%S+") do w[#w + 1] = a end
    local c = (w[1] or ""):lower()
    if c == "" then return end
    -- returns what was started, so a remote script can wait for it:
    --   {drone = seq} | {arm = seq, stop = bool} | {job = name} | nil
    if c == "help" or c == "?" then for _, l in ipairs(HELP) do say("HELP", l) end
    elseif c == "kill" then S.scriptGen = S.scriptGen + 1 kill("typed")
    elseif DRONE[c] then return {drone = toDrone(line)}
    elseif c == "launch" or c == "recover" or c == "dock" then
        if S.job then say("WARN", "busy with " .. S.job.name .. " (stop first)") return {busy = S.job.name} end
        startJob(c) return {job = c}
    elseif c == "release" then return {arm = toArm("release")}
    elseif c == "arm" then
        local rest = line:match("^%s*%S+%s+(.*)$") or ""
        return {arm = toArm(rest), stop = rest:match("^%s*stop") ~= nil}
    elseif c == "stop" then
        S.scriptGen = S.scriptGen + 1
        if S.job then ev("JOB", "%s stopped by hand", S.job.name) S.job = nil S.lastJob = {name = "?", ok = false, msg = "stopped"} end
        toArm("stop")
    elseif c == "page" and w[2] then view.page = w[2]:lower()
    elseif c == "zoom" and tonumber(w[2]) then view.zoom = tonumber(w[2])
    elseif c == "center" then view.center = (tonumber(w[2]) and tonumber(w[3])) and {tonumber(w[2]), tonumber(w[3])} or nil
    elseif c == "clear" and w[2] == "trail" then S.trail = {}
    elseif c == "clear" and w[2] == "map" then S.obs = {}
    elseif c == "mark" then ev("MARK", "%s", line:match("^%s*%S+%s+(.*)$") or "")
    elseif c == "replay" and w[2] then startJob("replay", w[2], tonumber(w[3]))
    elseif c == "restart" then restartAll("typed")
    elseif c == "quit" or c == "exit" then S.quit = true
    else say("WARN", "unknown command (help)") end
end

-- ---------------------------------------------------------------- loops
local function radioLoop()
    while true do
        local e, from, m, proto = os.pullEvent("rednet_message")
        if type(proto) == "string" and not S.replay then handle(proto, m, from) end
    end
end

local function pingLoop()
    while true do
        if not S.replay then
            local id = cfg.drone or S.droneId
            local m = {cmd = "ping", seq = 0}
            if id then rednet.send(id, m, "dr_cmd") else rednet.broadcast(m, "dr_cmd") end
        end
        sleep(1)
    end
end

local function drawLoop(mon)
    local lastLink = true
    while true do
        S.teleAge = S.teleT and (os.clock() - S.teleT) or nil
        local link = (S.teleAge or 99) < 3
        if link ~= lastLink and S.droneId then
            ev(link and "LINK" or "WARN", link and "drone telemetry back" or "drone telemetry lost")
            lastLink = link
        end
        header()
        if mon then pcall(view.draw, S) end
        sleep(0.5)
    end
end

local function touchLoop()
    while true do
        local _, side, x, y = os.pullEvent("monitor_touch")
        local a = view.touch(S, x, y)
        if a and a.cmd then
            if a.cmd == "kill" then kill("monitor") else ev("CMD", "monitor: %s", a.cmd) runLine(a.cmd) end
        end
        os.queueEvent("st_redraw")
    end
end

local function jobLoop()
    local filter
    while true do
        local ev_ = table.pack(os.pullEventRaw())
        local j = S.job
        if j and j.co and (filter == nil or filter == ev_[1] or ev_[1] == "st_job") then
            local r = table.pack(coroutine.resume(j.co, table.unpack(ev_, 1, ev_.n)))
            if not r[1] then
                local e = r[2]
                local msg = type(e) == "table" and e.jobfail or tostring(e)
                ev("ERR", "%s failed at '%s': %s", j.name, tostring(j.step), msg)
                event(j.name .. " FAILED: " .. msg)
                S.lastJob = {name = j.name, ok = false, msg = msg}
                S.job, filter = nil, nil
                S.replay = false
            elseif coroutine.status(j.co) == "dead" then
                ev("JOB", "%s done: %s", j.name, tostring(r[2]))
                event(j.name .. ": " .. tostring(r[2]))
                S.lastJob = {name = j.name, ok = true, msg = tostring(r[2])}
                S.job, filter = nil, nil
            else
                filter = r[2]
            end
        elseif not j then filter = nil end
    end
end

-- ---------------------------------------------------------------- remote scripts
local REMOTE_FILE = "remote.cmd"
local SCRIPT_ATT_MAX = 60     -- deg attitude error held 1.5 s while flying: the script stops
local FLYING = FLYING_MODES
local function readRemote()
    if not fs.exists(REMOTE_FILE) then return nil end
    local h = fs.open(REMOTE_FILE, "r")
    local text = h and h.readAll() or ""
    if h then h.close() end
    fs.delete(REMOTE_FILE)
    local lines = {}
    for l in text:gmatch("[^\r\n]+") do
        if l:match("%S") and not l:match("^%s*#") then lines[#lines + 1] = l:match("^%s*(.-)%s*$") end
    end
    return lines
end

local function remoteLoop()
    local queue = nil
    while true do
        while not queue do
            sleep(0.5)
            queue = readRemote()
            if queue then ev("RCMD", "script: %d lines", #queue) end
        end
        local gen = S.scriptGen
        local nextQ = nil
        local badT, killOK = nil, false
        -- wait until pred() is true; ends the script on stop/kill, a new file or the timeout
        local function rwait(what, timeout, pred)
            local t0 = os.clock()
            while true do
                local r = pred()
                if r then return r end
                if S.scriptGen ~= gen then error({rfail = "stopped by hand"}, 0) end
                -- the drone in trouble ends the script: nothing after it should run on a
                -- drone that is tumbling or has been killed
                local m, att = mode(), S.tele and S.tele.att
                if FLYING[m] and att and att > SCRIPT_ATT_MAX then
                    badT = badT or os.clock()
                    if os.clock() - badT > 1.5 then error({rfail = string.format("drone lost attitude (%.0f deg off)", att)}, 0) end
                else badT = nil end
                if m == "KILL" and not killOK then error({rfail = "drone is in KILL"}, 0) end
                local q = readRemote()
                if q then nextQ = q error({rfail = "replaced by a new remote.cmd"}, 0) end
                if timeout and os.clock() - t0 > timeout then error({rfail = what .. ": timed out after " .. timeout .. " s"}, 0) end
                sleep(0.25)
            end
        end
        local function run(line)
            local w = {}
            for a in line:gmatch("%S+") do w[#w + 1] = a end
            local c = (w[1] or ""):lower()
            if c == "wait" then
                local secs = tonumber(w[2]) or error({rfail = "wait needs seconds"}, 0)
                local t0 = os.clock()
                rwait("wait", nil, function() return os.clock() - t0 >= secs end)
                return
            end
            if c == "waitfor" then
                local want = (w[2] or ""):upper()
                if want == "" then error({rfail = "waitfor needs a mode"}, 0) end
                rwait("waitfor " .. want, tonumber(w[3]) or 300, function()
                    local m = mode()
                    if m == "KILL" and want ~= "KILL" then error({rfail = "drone is in KILL"}, 0) end
                    return m == want
                end)
                return
            end
            S.lastJob = nil
            if c == "kill" then killOK = true end
            local r = runLine(line)
            if not r then return end
            if r.busy then error({rfail = "busy with " .. r.busy}, 0) end
            if r.drone then
                local a = rwait("drone reply", 5, function() return S.acks[r.drone] end)
                if not a.ok then error({rfail = "drone refused: " .. tostring(a.msg)}, 0) end
            elseif r.arm then
                local a = rwait("arm reply", 5, function() return S.acks[r.arm] end)
                if a.ok == false then error({rfail = "arm refused: " .. tostring(a.msg)}, 0) end
                if not r.stop then
                    a = rwait("arm done", 900, function() local x = S.acks[r.arm] return x.done and x end)
                    if a.ok == false or tostring(a.msg):match("^fail") then error({rfail = "arm: " .. tostring(a.msg)}, 0) end
                end
            elseif r.job then
                local j = rwait(r.job, nil, function() return not S.job and S.lastJob end)
                if not j.ok then error({rfail = r.job .. " failed: " .. tostring(j.msg)}, 0) end
            end
        end
        for i, line in ipairs(queue) do
            S.script = {lines = queue, i = i}          -- the map draws the moves still to come
            ev("RCMD", "%d/%d %s", i, #queue, line)
            local ok, e = pcall(run, line)
            if not ok then
                local msg = type(e) == "table" and e.rfail or tostring(e)
                ev("RERR", "line %d '%s': %s - script ended", i, line, msg)
                event("script ended: " .. msg)
                break
            end
            if i == #queue then ev("RDONE", "script finished") event("script finished") end
        end
        S.script = nil
        queue = nextQ
        if queue then ev("RCMD", "script: %d lines", #queue) end
    end
end

-- S.quit set by a remote / radio restart: end even while read() waits for a key
local function quitLoop()
    while not S.quit do sleep(0.2) end
end

local function inputLoop()
    local hist = {}
    while not S.quit do
        inw.setBackgroundColor(colors.black)
        inw.clear()
        inw.setCursorPos(1, 1)
        inw.setTextColor(colors.yellow)
        inw.write("> ")
        inw.setTextColor(colors.white)
        local old = term.redirect(inw)
        local line = read(nil, hist)
        term.redirect(old)
        if line and line:match("%S") then
            hist[#hist + 1] = line
            ev("CMD", "typed: %s", line)
            local ok, e = pcall(runLine, line)
            if not ok then say("ERR", tostring(e)) end
        end
    end
end

-- ---------------------------------------------------------------- start
if fs.exists("station.cfg") then
    local h = fs.open("station.cfg", "r")
    local t = textutils.unserialize(h.readAll() or "")
    h.close()
    if type(t) == "table" then cfg = t end
end
modem = peripheral.find("modem", function(_, p) return p.isWireless and p.isWireless() end)
term.clear()
if not modem then print("No wireless/ender modem on the station.") return end
rednet.open(peripheral.getName(modem))
local mon = peripheral.find("monitor")
if mon then view.init(mon) end
logw.setBackgroundColor(colors.black) logw.clear()
ev("START", "station %d, monitor %s, drone %s, arm %s", os.getComputerID(), mon and peripheral.getName(mon) or "none",
    tostring(cfg.drone or "auto"), tostring(cfg.arm or "auto"))
say("HELP", "type help for commands")
local ok, err = pcall(parallel.waitForAny, inputLoop, radioLoop, pingLoop, function() drawLoop(mon) end, touchLoop, jobLoop, remoteLoop, quitLoop)
G.flush()
if rec then rec.close() end
if telew then telew.close() end
term.redirect(top)
term.setCursorPos(1, th)
if not ok then printError(err) G.ev("FATAL", "%s", tostring(err)) G.flush() end
print("station stopped")
if ok and S.restart then return shell.run(shell.getRunningProgram()) end

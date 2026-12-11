-- Clutch-arm joint servo (prototype arm, computers 83-88, master 89, EE 90).
-- Closed loop on the swivel bearing reading instead of a sequenced gearshift:
--   RSC sets speed AND direction (+/-1..256), the clutch starts/stops the joint,
--   the bearing's float angle decides when to stop.
-- Fast approach, 1 RPM finish, cut the clutch one tick early, then up to two
-- 1 RPM correction passes. Talks cl6_* only, so the old arm (ik6_*) is untouched.
-- The same file runs on every joint; the joint number comes from the computer id.

-- FIRST THING: hold the clutch off (powered) before anything that could error.
-- Every free side and every redstone relay side is powered; see "clutch outputs".
for _, s in ipairs({"top", "bottom", "left", "right", "front", "back"}) do
    redstone.setOutput(s, true)   -- every side, peripheral or not: powered clutch = no stress
end
for _, n in ipairs(peripheral.getNames()) do
    if peripheral.getType(n) == "redstone_relay" then
        local r = peripheral.wrap(n)
        for _, s in ipairs({"top", "bottom", "left", "right", "front", "back"}) do r.setOutput(s, true) end
    end
end

local JOINT_OF       = {[83]=1, [84]=2, [85]=3, [86]=4, [87]=5, [88]=6}
local INVERT_READ_OF = {}          -- e.g. {[3]=true} if a joint's + direction is mirrored
local RSC_NAME, BEARING_NAME = nil, nil   -- pin peripheral names here if auto-detect finds several

local P               = "cl6_"
local POLL            = 0.05  -- one game tick
-- (bearing degrees per tick come from prof.dpt(MY_JOINT): 0.3 per RPM at GEAR 1)
local SLOW_RPM        = 1
-- Speed limit and degrees-per-tick depend on this joint's gearing: see prof.capRsc / prof.dpt.
local prof = dofile("profile.lua")   -- shared motion profile (same file on the master)
-- Landing tolerance: prof.tol(MY_JOINT) (just over one slowest-speed tick, smaller when geared).
local MAX_PASSES      = 3     -- 1 main pass + 2 correction passes
local SETTLE          = prof.SETTLE   -- s after cutting the clutch before reading the final angle
local curRamp         = prof.RAMP_T   -- ramp length for the current move (sent by the master)
local STALL_TIME      = 1.5   -- s with no bearing movement while engaged = stall
local MOVE_TIMEOUT    = 120   -- s hard cap per pass
local WRONG_WAY       = 0.5   -- deg moved away from target = saved drive direction is wrong -> flip it
local LEAK_DEG        = 0.5   -- deg of movement while held that counts as a clutch leak

local MY_JOINT = JOINT_OF[os.getComputerID()]
if not MY_JOINT then error("computer " .. os.getComputerID() .. " is not in JOINT_OF") end
local INVERT_READ = INVERT_READ_OF[MY_JOINT] or false

-- ---------- logging (same format as the old arm: "epoch_ms Jn EVENT k=v") ----------
local LOG_MAX = 200 * 1024
local logH, logBytes
local function openLog()
    if fs.exists("log.txt") and fs.getSize("log.txt") > LOG_MAX then
        if fs.exists("log.old") then fs.delete("log.old") end
        fs.move("log.txt", "log.old")
    end
    logBytes = fs.exists("log.txt") and fs.getSize("log.txt") or 0
    logH = fs.open("log.txt", "a")
end
local function LOG(fmt, ...)
    if not logH then return end
    local ok, line = pcall(string.format, fmt, ...)
    if not ok then line = fmt end
    logH.writeLine(string.format("%d J%d ", os.epoch("utc"), MY_JOINT) .. line)
    logH.flush()
    logBytes = logBytes + #line + 20
    if logBytes > LOG_MAX then logH.close() openLog() end
end
pcall(openLog)

-- ---------- peripherals (local sides or wired network) ----------
local rscs, bearings, relays, modem = {}, {}, {}, nil
for _, n in ipairs(peripheral.getNames()) do
    local p = peripheral.wrap(n)
    local t = peripheral.getType(n)
    if t == "modem" then
        if p.isWireless() and not modem then modem = n end   -- ender modems count as wireless
    elseif t == "redstone_relay" then
        relays[#relays + 1] = n
    elseif p.setTargetSpeed and p.getTargetSpeed then
        rscs[#rscs + 1] = n
    elseif p.getTargetAngle then
        bearings[#bearings + 1] = n
    end
end
local function pick(list, pinned, what)
    if pinned then return peripheral.wrap(pinned) or error(what .. " '" .. pinned .. "' not found") end
    if #list == 0 then error("No " .. what .. " found - is its wired modem switched on (right-click)?") end
    if #list > 1 then error("Several " .. what .. "s: " .. table.concat(list, ", ") .. " - pin one at the top of joint.lua") end
    return peripheral.wrap(list[1])
end
local rsc     = pick(rscs, RSC_NAME, "rotation speed controller")
local bearing = pick(bearings, BEARING_NAME, "bearing")
if not modem then error("No wireless/ender modem found") end
rednet.open(modem)

-- ---------- clutch and gearshift relays ----------
-- A relay's six sides are always switched together, so it doesn't matter which
-- face touches what. Some joints (J1, J4, J6 in clarm3/4) have a second relay
-- that keeps an adjustable chain gearshift powered - that one must stay ON
-- forever (unpowered = the joint runs at the wrong gear ratio). They're told
-- apart by wiring (each wired modem lists what's reachable through it): the
-- gearshift relay shares a network with the RSC, or else the clutch relay
-- shares one with the bearing.
-- If the wiring doesn't settle it, the saved result of a movement test
-- (`ident` on the master, stored in clutch.cfg) does; until then the joint
-- refuses to move. With no relay at all, the computer's own sides are the clutch.
-- The computer's sides were powered at boot purely as a safety net.
local SIDES = {"top", "bottom", "left", "right", "front", "back"}
local CFG_FILE = "clutch.cfg"
local function readCfg()
    if not fs.exists(CFG_FILE) then return {} end
    local f = fs.open(CFG_FILE, "r")
    local ok, cfg = pcall(textutils.unserialize, f.readAll())
    f.close()
    return (ok and type(cfg) == "table") and cfg or {}
end

-- which network each peripheral is on: the wired modem side that lists it, or "local:<side>"
local netOf = {}
for _, side in ipairs(SIDES) do
    if peripheral.getType(side) == "modem" and not peripheral.call(side, "isWireless") then
        local ok, names = pcall(peripheral.call, side, "getNamesRemote")
        if ok and type(names) == "table" then
            for _, n in ipairs(names) do netOf[n] = side end
        end
    end
end
local function net(n) return netOf[n] or ("local:" .. n) end
local rscName = RSC_NAME or rscs[1]

local clutchRelays, gearRelays, cands = {}, {}, {}
local needIdent, identHow, clutchDesc = false, nil, nil
local relayGoneLogged = {}
local function relaySet(r, on)
    local rp = peripheral.wrap(r)
    if not rp then   -- relay vanished (modem switched off / block broken): don't crash, say so once
        if not relayGoneLogged[r] then relayGoneLogged[r] = true LOG("RELAY_GONE %s", r) end
        return
    end
    for _, s in ipairs(SIDES) do pcall(rp.setOutput, s, on) end
end
local function gearsOn() for _, r in ipairs(gearRelays) do relaySet(r, true) end end   -- always powered

-- Adopt a clutch relay (nil = not known yet: every relay stays powered, no moves).
local noRelay = (#relays == 0)
local function applyRelays(clutch, how)
    clutchRelays, gearRelays, cands = {}, {}, {}
    needIdent = (#relays > 0 and clutch == nil)
    identHow = how
    for _, r in ipairs(relays) do
        if r == clutch then clutchRelays[1] = r else gearRelays[#gearRelays + 1] = r end
    end
    if #clutchRelays > 0 then
        local cr = clutchRelays[1]
        for _, s in ipairs(SIDES) do
            cands[#cands + 1] = {id = cr .. ":" .. s, set = function(on)
                local rp = peripheral.wrap(cr)
                if rp then pcall(rp.setOutput, s, on)
                elseif not relayGoneLogged[cr] then relayGoneLogged[cr] = true LOG("RELAY_GONE %s (clutch)", cr) end
            end}
        end
        clutchDesc = clutchRelays[1]
        if #gearRelays > 0 then clutchDesc = clutchDesc .. " (gear " .. table.concat(gearRelays, ",") .. ")" end
    elseif needIdent then
        clutchDesc = "UNIDENTIFIED (" .. table.concat(relays, ",") .. ") - run ident"
    else
        -- Every clutch in this arm is driven by a relay, so no relay = a missing
        -- modem. Don't guess: keep every computer side powered, report the clutch
        -- as NOT held, and the master won't turn the power on.
        print("NO REDSTONE RELAY FOUND - is the modem on the relay's cable switched on?")
        clutchDesc = "NO RELAY FOUND - check the relay's modem"
    end
    gearsOn()
    LOG("RELAYS clutch=%s gear=%s how=%s", clutchRelays[1] or "-", table.concat(gearRelays, ","), how or "-")
end

do  -- pick the clutch: saved movement test > wiring > unknown
    local saved = readCfg().clutch
    local savedOk = false
    for _, r in ipairs(relays) do if r == saved then savedOk = true end end
    -- wiring rule 1: the gearshift relay shares the RSC's network (clarm3/4)
    local notWithRsc = {}
    for _, r in ipairs(relays) do if net(r) ~= net(rscName) then notWithRsc[#notWithRsc + 1] = r end end
    -- wiring rule 2: the clutch relay shares the bearing's network (RSC on a computer side)
    local bearingName = BEARING_NAME or bearings[1]
    local withBearing = {}
    for _, r in ipairs(relays) do if net(r) == net(bearingName) then withBearing[#withBearing + 1] = r end end
    if #relays == 0 then applyRelays(nil, "no relay")
    elseif #relays == 1 then applyRelays(relays[1], "only relay")
    elseif savedOk then applyRelays(saved, "saved movement test")
    elseif #notWithRsc == 1 then applyRelays(notWithRsc[1], "wiring (gearshift relay shares the RSC's network)")
    elseif #withBearing == 1 then applyRelays(withBearing[1], "wiring (clutch relay shares the bearing's network)")
    else applyRelays(nil, "unknown") end
end

local held = false
local function release()   -- powered clutch = disconnected
    for _, c in ipairs(cands) do c.set(true) end
    gearsOn()
    if not held then LOG("CLUTCH release") end
    held = true
end
local function engage()
    if needIdent then error("clutch relay not identified - run ident on the master") end
    if noRelay then error("no redstone relay found - can't drive the clutch") end
    gearsOn()
    if held then LOG("CLUTCH engage") end
    held = false
    for _, c in ipairs(cands) do c.set(false) end
end
release()
if #relays > 0 then
    for _, s in ipairs(SIDES) do redstone.setOutput(s, false) end   -- relays do the work; computer sides idle
end   -- (with no relay the sides stay powered from boot)

-- Drive direction (which RSC sign turns the bearing +). Learned on the first
-- commanded move at 1 RPM and saved; pin it here to skip learning.
local DRIVE_SIGN_OF = {}             -- e.g. {[1]=1, [2]=-1}
local DRIVE_SIGN, signKnown = DRIVE_SIGN_OF[MY_JOINT] or 1, DRIVE_SIGN_OF[MY_JOINT] ~= nil

-- ---------- angle helpers ----------
local function normalize(a) a = a % 360 if a < 0 then a = a + 360 end return a end
local function shortestDelta(from, to)
    local d = normalize(to) - normalize(from)
    if d > 180 then d = d - 360 end
    if d < -180 then d = d + 360 end
    return d
end
-- A swivel bearing that pops off / disassembles returns nil (or the peripheral
-- vanishes). Never crash on that: hold the clutch, tell the master to cut
-- power, and keep returning the last good angle so the code can unwind.
local lastGood, bearingLost = 0, false
local function readAngle()
    local ok, a = pcall(bearing.getTargetAngle)
    if not ok or type(a) ~= "number" then
        release()
        if not bearingLost then
            bearingLost = true
            LOG("BEARING_LOST last=%.2f err=%s", lastGood, tostring(a))
            print("BEARING LOST - swivel bearing broke or disassembled")
            rednet.broadcast({joint = MY_JOINT, lost = true, angle = lastGood}, P .. "leak")
        end
        return lastGood
    end
    if bearingLost then bearingLost = false LOG("BEARING_BACK ang=%.2f", a) end
    if INVERT_READ then a = -a end
    a = normalize(a)
    if a > 180 then a = a - 360 end
    lastGood = a
    return a
end
-- RSC only takes integers 1..256 in magnitude; sign is direction.
local function setSpeed(signedRpm)
    local mag = math.max(1, math.min(prof.capRsc(MY_JOINT), math.floor(math.abs(signedRpm) + 0.5)))
    local s = (signedRpm < 0 and -1 or 1) * DRIVE_SIGN
    rsc.setTargetSpeed(s * mag)
end

local native = term.current()
local w, h = term.getSize()
term.redirect(window.create(native, 1, 2, w, h - 1))
local function status(angle, s)
    native.setCursorPos(1, 1)
    native.clearLine()
    native.write(string.format("[J%d] %.2f deg | %s", MY_JOINT, angle, s))
end

-- ---------- saved drive direction ----------
local function writeCfg(cfg)
    local f = fs.open(CFG_FILE, "w")
    f.write(textutils.serialize(cfg))
    f.close()
end
local function saveCfg()            -- keeps the saved clutch relay
    local cfg = readCfg()
    cfg.sign = DRIVE_SIGN
    writeCfg(cfg)
end
local function loadCfg()
    if signKnown or not fs.exists(CFG_FILE) then return end
    local f = fs.open(CFG_FILE, "r")
    local cfg = textutils.unserialize(f.readAll())
    f.close()
    if type(cfg) == "table" and (cfg.sign == 1 or cfg.sign == -1) then
        DRIVE_SIGN, signKnown = cfg.sign, true
    end
end
local function forgetSign()
    if DRIVE_SIGN_OF[MY_JOINT] then return end
    local cfg = readCfg()
    cfg.sign = nil
    writeCfg(cfg)
    DRIVE_SIGN, signKnown = 1, false
    LOG("SIGN forgotten")
end

-- One pass: soft start, cruise, slow down near the target (profile.lua), cut
-- the clutch a little early at 1 RPM. Always leaves the clutch released.
-- Returns final angle and a reason.
local function drivePass(target, cruise, corr)
    local cur = readAngle()
    local rem = shortestDelta(cur, target)
    local stopAt = prof.stopAt(MY_JOINT)
    -- closer than half a 1 RPM tick: any move would land further away than this
    if math.abs(rem) <= prof.skipBelow(MY_JOINT) then release() return cur, "small" end
    -- Correction too small for a normal pass (it would stop on the first tick
    -- before the clutch moved anything): engage for a fixed 1-2 ticks instead.
    if corr and signKnown and math.abs(rem) <= stopAt + prof.dpt(MY_JOINT) then
        local ndir = rem > 0 and 1 or -1
        local ticks = math.abs(rem) > stopAt and 2 or 1
        if prof.gear(MY_JOINT) < 1 then
            -- geared: the clutch's first engaged tick moves nothing (measured at 1:4),
            -- so add one dead tick to the ticks the remainder needs
            ticks = 1 + math.max(1, math.floor(math.abs(rem) / prof.dpt(MY_JOINT) + 0.5))
        end
        setSpeed(ndir * SLOW_RPM)
        sleep(prof.START_DELAY)
        engage()
        sleep(POLL * ticks)
        release()
        sleep(prof.SETTLE)
        cur = readAngle()
        LOG("NUDGE ticks=%d rem=%.2f ang=%.2f miss=%.2f", ticks, rem, cur, shortestDelta(cur, target))
        return cur, "ok"
    end
    local dir = rem > 0 and 1 or -1
    if not signKnown then cruise = SLOW_RPM end   -- learning the direction: 1 RPM only
    local startRem = math.abs(rem)
    local plan = prof.new(MY_JOINT, startRem, cruise, curRamp)
    local rpm = prof.step(plan, startRem)
    setSpeed(dir * rpm)
    sleep(prof.START_DELAY)           -- let the new speed propagate before connecting
    engage()
    LOG("PASS cur=%.2f tgt=%.2f rem=%.2f cruise=%d plan=%.2fs", cur, target, rem, cruise,
        prof.sim(MY_JOINT, startRem, cruise, curRamp))
    local t0 = os.clock()
    local a0 = cur
    local lastA, lastMoveT = cur, t0
    local why = "ok"
    local peak = rpm
    while true do
        sleep(POLL)
        cur = readAngle()
        if bearingLost then why = "bearing_lost" break end
        if not signKnown then
            -- First move ever: running at 1 RPM, see which way the bearing goes.
            local moved = shortestDelta(a0, cur) * dir
            if moved > 0.25 then
                signKnown = true saveCfg() LOG("SIGN learned=%d", DRIVE_SIGN)
            elseif moved < -0.25 then
                DRIVE_SIGN = -DRIVE_SIGN
                signKnown = true saveCfg() LOG("SIGN flipped=%d", DRIVE_SIGN)
                why = "flipped" break
            end
        end
        local r = shortestDelta(cur, target) * dir   -- remaining along the travel direction
        if r <= stopAt then break end
        if r > startRem + WRONG_WAY then
            if DRIVE_SIGN_OF[MY_JOINT] then why = "wrongway" break end   -- pinned by hand: do not override
            DRIVE_SIGN = -DRIVE_SIGN
            saveCfg() LOG("SIGN flipped=%d (saved direction was wrong)", DRIVE_SIGN)
            why = "flipped" break
        end
        local want = prof.step(plan, r)
        if want ~= rpm then
            rpm = want
            setSpeed(dir * rpm)
            if rpm > peak then peak = rpm end
        end
        if math.abs(shortestDelta(lastA, cur)) > 0.05 then
            lastA, lastMoveT = cur, os.clock()
        elseif os.clock() - lastMoveT > STALL_TIME then why = "stall" break end
        if os.clock() - t0 > MOVE_TIMEOUT then why = "timeout" break end
        status(cur, string.format("-> %.2f @%d", target, rpm))
    end
    local cutRpm = rpm
    release()
    setSpeed(dir * SLOW_RPM)
    sleep(prof.SETTLE)
    cur = readAngle()
    LOG("PASSEND ang=%.2f miss=%.2f why=%s ms=%d peak=%d cut_rpm=%d", cur, shortestDelta(cur, target), why,
        math.floor((os.clock() - t0) * 1000), peak, cutRpm)
    return cur, why
end

-- Every joint gets the same `duration` from the master and picks the lowest
-- cruise RPM (<= max_rpm) whose profiled move finishes within it, so all the
-- joints arrive at about the same time. Correction passes run at 1 RPM.
local function rotateTo(target, duration, maxRpm)
    local cur = readAngle()
    local absDelta = math.abs(shortestDelta(cur, target))
    local cap = math.max(SLOW_RPM, math.min(maxRpm or SLOW_RPM, prof.capRsc(MY_JOINT)))
    local cruise = prof.cruiseFor(MY_JOINT, absDelta, duration, cap, curRamp)
    local why = "ok"
    local pass, flips = 1, 0
    while pass <= MAX_PASSES do
        cur, why = drivePass(target, pass == 1 and cruise or SLOW_RPM, pass > 1)
        if why == "flipped" then
            flips = flips + 1          -- direction just learned or corrected: redo this pass
            if flips > 1 then why = "wrongway" break end   -- wrong both ways = something else is wrong
            why = "ok"
        else
            if why ~= "ok" or math.abs(shortestDelta(cur, target)) <= prof.tol(MY_JOINT) then break end
            pass = pass + 1
        end
    end
    if why == "wrongway" then print("Drive went the wrong way in BOTH directions - check the drive train") end
    return cur, why
end

local function announceReady()
    local ok, a = pcall(readAngle)
    a = ok and a or 0
    status(a, held and "ready (clutch held)" or "MOVING")
    rednet.broadcast({joint = MY_JOINT, angle = a, held = held and not noRelay, clutch = clutchDesc,
        sign = signKnown and DRIVE_SIGN or 0, relays = #relays, need_ident = needIdent}, P .. "ready")
end

-- Interruptible move: a newer cl6_arm for this joint reroutes, cl6_stop aborts.
local function executeMove(target, duration, maxRpm)
    local why = "ok"
    while target do
        local nT, nD, nM, stopped = nil, nil, nil, false
        parallel.waitForAny(
            function() local _ _, why = rotateTo(target, duration, maxRpm) end,
            function()
                while true do
                    local _, m, p = rednet.receive()
                    if p == P .. "sync" then announceReady()
                    elseif p == P .. "stop" then stopped = true return
                    elseif p == P .. "arm" and type(m) == "table" and m.joint == MY_JOINT then
                        nT, nD, nM = m.angle, m.duration, m.max_rpm
                        curRamp = tonumber(m.ramp) or curRamp
                        return
                    end
                end
            end)
        release()   -- the move coroutine may have been killed with the clutch engaged
        if stopped then
            why = "stopped" LOG("STOP ang=%.2f", readAngle()) target = nil
        elseif nT then
            LOG("REROUTE tgt=%.2f", nT) target, duration, maxRpm = nT, nD, nM
        else
            target = nil
        end
    end
    return why
end

-- ---------- trajectory following (smooth demos: traces, dance) ----------
-- The master sends this joint a list of angles q[1..n], one every dt seconds,
-- starting at real time t0 (os.epoch("utc"), shared by every computer). The
-- clutch stays engaged the whole way and the RSC speed is updated every tick:
--   speed = planned speed a little ahead (the RSC applies changes ~2 ticks late)
--         + TRAJ_KP * (planned angle - actual angle)
-- rounded to whole RSC RPM (0 allowed: the joint holds still). Angles are
-- unwrapped, so free joints can turn more than a full revolution.
-- Simulated with the measured lag and 1:4 gearing: ~0.05-0.1 deg RMS tracking.
local TRAJ_KP      = 4                                  -- 1/s
local TRAJ_LAG     = 1 * POLL   -- s before a speed change shows in the bearing: fitted from J2/J3/J5/J6
                                -- recordings with the current loop (25-50 ms). 3 ticks over-led and the
                                -- dance/fast rides overshot past the 4 deg limit.
-- Feed-forward look-ahead = RSC lag + half this joint's own loop time (measured
-- while running: each pass reads the bearing and may set the RSC, and those
-- calls can take a game tick each). A fixed look-ahead tuned for a 1-tick loop
-- fell ~150 deg out of phase on the dance's fast wrist nod (J5 12 deg behind).
local TRAJ_MAX_ERR = 4                                  -- deg behind/ahead of plan = abort
local TRAJ_START   = 1.0                                -- max deg between q[1] and where we are

local function trajFollow(m)
    local q, dt, t0 = m.q, tonumber(m.dt) or 0.1, tonumber(m.t0) or os.epoch("utc")
    local n = #q
    if n < 2 then return "badtraj" end
    if not signKnown then return "nosign" end
    local a0 = readAngle()
    if math.abs(shortestDelta(q[1], a0)) > TRAJ_START then
        LOG("TRAJ far start=%.2f at=%.2f", q[1], a0)
        return "far"
    end
    local cont, last = q[1] + shortestDelta(q[1], a0), a0     -- unwrapped actual angle
    local function plan(t)
        local x = t / dt + 1
        if x <= 1 then return q[1], 0 end
        if x >= n then return q[n], 0 end
        local i = math.floor(x)
        local f = x - i
        return q[i] + (q[i + 1] - q[i]) * f, (q[i + 1] - q[i]) / dt
    end
    local dps = 6 * prof.gear(MY_JOINT)          -- bearing deg/s per RSC RPM
    local cap = prof.capRsc(MY_JOINT)
    rsc.setTargetSpeed(0)
    local rpmNow = 0
    while os.epoch("utc") < t0 - 60 do sleep(POLL) end
    engage()
    local tEnd = (n - 1) * dt
    local act, maxErr, sumSq, cnt, why = {}, 0, 0, 0, "ok"
    local endErr = 0
    local period, lastT, iters = POLL, nil, 0
    local dbg = {}            -- every pass: t, planned, actual, commanded rpm (written to traj_dbg.txt)
    while true do
        local t = (os.epoch("utc") - t0) / 1000
        if lastT then period = period * 0.8 + (t - lastT) * 0.2 end   -- smoothed loop time
        lastT = t
        iters = iters + 1
        local a = readAngle()
        if bearingLost then why = "bearing_lost" break end
        cont = cont + shortestDelta(last, a)
        last = a
        local qd = plan(t)
        local err = qd - cont
        if t >= 0 then
            local k = math.floor(t / dt + 0.5) + 1
            if k <= n and act[k] == nil then act[k] = cont end
            if math.abs(err) > maxErr then maxErr = math.abs(err) end
            sumSq, cnt = sumSq + err * err, cnt + 1
        end
        if math.abs(err) > TRAJ_MAX_ERR then why = "trackerr" break end
        if t > tEnd + 0.25 then endErr = err break end
        local _, vff = plan(t + TRAJ_LAG + period / 2)
        local rpm = math.floor((vff + TRAJ_KP * err) / dps + 0.5)
        if rpm > cap then rpm = cap elseif rpm < -cap then rpm = -cap end
        if #dbg < 3000 then dbg[#dbg + 1] = string.format("%.3f %.3f %.3f %d", t, qd, cont, rpm) end
        if rpm ~= rpmNow then
            rsc.setTargetSpeed(rpm * DRIVE_SIGN)
            rpmNow = rpm
        end
        sleep(POLL)
    end
    rsc.setTargetSpeed(0)
    sleep(POLL * 2)
    release()
    pcall(function()
        local f = fs.open("traj_dbg.txt", "w")
        local NL = string.char(10)
        f.write("# t planned actual rpm (why=" .. tostring(why) .. ")" .. NL .. table.concat(dbg, NL) .. NL)
        f.close()
    end)
    local prev = q[1]
    for k = 1, n do
        if act[k] == nil then act[k] = prev end
        prev = act[k]
    end
    LOG("TRAJ end why=%s n=%d dur=%.1fs max_err=%.3f rms=%.3f end_err=%.3f loop=%dms iters=%d", why, n, tEnd, maxErr,
        cnt > 0 and math.sqrt(sumSq / cnt) or 0, endErr, math.floor(period * 1000 + 0.5), iters)
    return why, act, maxErr, cnt > 0 and math.sqrt(sumSq / cnt) or 0
end

-- Follow a trajectory, then land the final angle precisely with a normal move.
local function executeTraj(m)
    local why, act, maxErr, rms = "ok", nil, 0, 0
    local stopped = false
    parallel.waitForAny(
        function() why, act, maxErr, rms = trajFollow(m) end,
        function()
            while true do
                local _, _, p = rednet.receive()
                if p == P .. "sync" then announceReady()
                elseif p == P .. "stop" then stopped = true return end
            end
        end)
    release()
    pcall(rsc.setTargetSpeed, SLOW_RPM * DRIVE_SIGN)
    if stopped then why = "stopped" LOG("STOP during traj ang=%.2f", readAngle()) end
    local target = m.q[#m.q]
    local trackMiss = shortestDelta(readAngle(), target)
    if why == "ok" and math.abs(trackMiss) > prof.tol(MY_JOINT) then
        local _
        _, why = rotateTo(target, 0, prof.capRsc(MY_JOINT))
    end
    return why, act, maxErr, rms, trackMiss
end

-- ---------- streaming (docking: follow a moving target) ----------
-- The master broadcasts one setpoint for all joints ~10 times a second:
--   cl6_sp {ts = epoch ms, q = {six angles}, v = {six deg/s}}
-- and each joint servos to q + v * (now - ts) with the trajectory control law,
-- clutch engaged throughout. No setpoint for STREAM_STALE s: hold the last
-- one. None for STREAM_DEAD s, cl6_stream {on = false} or cl6_stop: leave.
local STREAM_MAX_ERR = 8      -- deg off the setpoint = abort (the master powers off)
local STREAM_STALE   = 0.5
local STREAM_DEAD    = 15     -- generous: the master may be busy finding a first dock pose

local function streamFollow()
    if not signKnown then return "nosign", 0 end
    local a0 = readAngle()
    local cont, last = a0, a0                                  -- unwrapped actual angle
    local now0 = os.epoch("utc")
    local sp = {q = a0, v = 0, ts = now0, rx = now0}           -- unwrapped setpoint
    local dps = 6 * prof.gear(MY_JOINT)
    local cap = prof.capRsc(MY_JOINT)
    local why, maxErr, n = "ok", 0, 0
    rsc.setTargetSpeed(0)
    local rpmNow = 0
    engage()
    LOG("STREAM start ang=%.2f", a0)
    parallel.waitForAny(
        function()
            local period, lastT = POLL, nil
            while true do
                local t = os.epoch("utc")
                if lastT then period = period * 0.8 + (t - lastT) / 1000 * 0.2 end
                lastT = t
                local a = readAngle()
                if bearingLost then why = "bearing_lost" return end
                cont = cont + shortestDelta(last, a)
                last = a
                local quiet = (t - sp.rx) / 1000
                if quiet > STREAM_DEAD then why = "nosetpoint" return end
                local v = quiet > STREAM_STALE and 0 or sp.v
                local age = math.max(0, math.min((t - sp.ts) / 1000, STREAM_STALE))
                local qd = sp.q + sp.v * age
                local err = qd - cont
                if math.abs(err) > maxErr then maxErr = math.abs(err) end
                if math.abs(err) > STREAM_MAX_ERR then why = "trackerr" return end
                local rpm = math.floor((v + TRAJ_KP * err) / dps + 0.5)
                if rpm > cap then rpm = cap elseif rpm < -cap then rpm = -cap end
                if rpm ~= rpmNow then
                    rsc.setTargetSpeed(rpm * DRIVE_SIGN)
                    rpmNow = rpm
                end
                n = n + 1
                -- actual angle + tracking error for the master's docking data, ~5x a second
                if n % 4 == 0 then
                    rednet.broadcast({joint = MY_JOINT, a = a, err = err, rpm = rpm, t = t}, P .. "sang")
                end
                sleep(POLL)
            end
        end,
        function()
            while true do
                local _, m, p = rednet.receive()
                if p == P .. "sp" and type(m) == "table" and type(m.q) == "table" and m.q[MY_JOINT] then
                    local qn = m.q[MY_JOINT]
                    sp = {q = sp.q + shortestDelta(sp.q, qn), v = type(m.v) == "table" and tonumber(m.v[MY_JOINT]) or 0,
                          ts = tonumber(m.ts) or os.epoch("utc"), rx = os.epoch("utc")}
                elseif p == P .. "stream" and type(m) == "table" and not m.on then
                    why = "ended" return
                elseif p == P .. "stop" then
                    why = "stopped" return
                elseif p == P .. "sync" then
                    announceReady()
                end
            end
        end)
    rsc.setTargetSpeed(0)
    sleep(POLL * 2)
    release()
    LOG("STREAM end why=%s max_err=%.2f passes=%d ang=%.2f", why, maxErr, n, readAngle())
    return why, maxErr
end

-- ---------- ident: find the clutch relay by moving ----------
-- Needs master power ON. With every relay powered (clutch held, gearshifts on),
-- drop ONE relay for a moment with the RSC turning: if the bearing moves, that
-- relay is the clutch; a gearshift relay dropping while the clutch holds moves
-- nothing. The answer is saved in clutch.cfg and wins over the wiring guess.
local IDENT_RPM, IDENT_DROP, IDENT_MOVED = 2, 0.4, 0.15   -- RSC rpm, s unpowered, deg = moved

local function identify()
    if #relays < 2 then return "single", clutchRelays[1] end
    for _, r in ipairs(relays) do relaySet(r, true) end
    held = true
    rsc.setTargetSpeed(IDENT_RPM)
    sleep(0.3)
    local movers, report = {}, {}
    for _, r in ipairs(relays) do
        for _, x in ipairs(relays) do relaySet(x, true) end
        sleep(0.2)
        local a0 = readAngle()
        relaySet(r, false)
        sleep(IDENT_DROP)
        relaySet(r, true)
        sleep(0.3)
        local moved = math.abs(shortestDelta(a0, readAngle()))
        LOG("IDENT %s moved=%.3f", r, moved)
        report[#report + 1] = string.format("%s %.2f", r, moved)
        if moved > IDENT_MOVED then movers[#movers + 1] = r end
    end
    for _, r in ipairs(relays) do relaySet(r, true) end
    rsc.setTargetSpeed(SLOW_RPM * DRIVE_SIGN)
    if #movers ~= 1 then
        LOG("IDENT failed movers=%d", #movers)
        return "fail", nil, table.concat(report, ", ")
    end
    local before = clutchRelays[1]
    applyRelays(movers[1], "movement test")
    local cfg = readCfg()
    cfg.clutch = movers[1]
    writeCfg(cfg)
    return (before == nil or before == movers[1]) and "ok" or "changed", movers[1], table.concat(report, ", ")
end

local function forMe(msg) return type(msg) ~= "table" or not msg.joint or msg.joint == MY_JOINT end

local function main()
    loadCfg()
    rsc.setTargetSpeed(SLOW_RPM * DRIVE_SIGN)
    LOG("BOOT clutch=%s sign=%s ang=%.2f", clutchDesc, signKnown and tostring(DRIVE_SIGN) or "unknown", readAngle())
    announceReady()
    print(string.format("[J%d] online, clutch held via %s, direction %s", MY_JOINT, clutchDesc,
        signKnown and "known" or "learned on first move"))
    -- Leak watch: "held" only means our outputs are powered, not that the clutch
    -- actually receives it. If the bearing moves while we think we're holding,
    -- the clutch isn't wired to this computer: shout so the master cuts power.
    local idleRef, nextLeak = readAngle(), 0
    while true do
        local _, msg, proto = rednet.receive(nil, 0.2)
        local now = readAngle()
        local drift = shortestDelta(idleRef, now)
        if held and not bearingLost and math.abs(drift) > LEAK_DEG and os.clock() >= nextLeak then
            nextLeak = os.clock() + 1
            LOG("LEAK drift=%.2f ang=%.2f", drift, now)
            print(string.format("LEAK: moved %.2f deg while held - clutch not getting redstone!", drift))
            status(now, "LEAK - clutch not powered?")
            rednet.broadcast({joint = MY_JOINT, drift = drift, angle = now}, P .. "leak")
            idleRef = now
        end
        if proto == nil then
        elseif proto == P .. "reboot" and forMe(msg) then
            release() LOG("REBOOT") sleep(0.3) os.reboot()
        elseif proto == P .. "sync" then
            announceReady()
        elseif proto == P .. "stop" then
            LOG("STOP rx ang=%.2f", readAngle())
            release()
        elseif proto == P .. "assemble" and type(msg) == "table" and msg.joint == MY_JOINT then
            -- Assembly: the bearing assembles its glued blocks the first time its
            -- cog turns. The master keeps power OFF, we engage, the master pulses
            -- power for ~2 ticks, then sends asmdone. Moving blocks resets every
            -- relay above us, so power must already be off when that happens.
            setSpeed(SLOW_RPM)
            sleep(POLL * 2)
            engage()
            LOG("ASSEMBLE engaged ang=%.2f", readAngle())
            rednet.broadcast({joint = MY_JOINT}, P .. "asmack")
            local deadline = os.clock() + 5
            while os.clock() < deadline do
                local _, m2, p2 = rednet.receive(nil, deadline - os.clock())
                if (p2 == P .. "asmdone" and type(m2) == "table" and m2.joint == MY_JOINT)
                    or p2 == P .. "stop" then break end
            end
            release()
            sleep(SETTLE)
            idleRef = readAngle()
            LOG("ASSEMBLE done ang=%.2f", idleRef)
            announceReady()
        elseif proto == P .. "recal" and forMe(msg) then
            forgetSign()   -- no movement: the next commanded move relearns at 1 RPM
            print("Drive direction forgotten; next move relearns it at 1 RPM")
            announceReady()
        elseif proto == P .. "quiet" and type(msg) == "table" and msg.except ~= MY_JOINT then
            -- Another joint is being assembled / tested. Before a bearing assembles,
            -- the blocks of its moving part are ordinary world blocks, so OUR clutch
            -- relay can power THEIR clutch through a neighbouring block (J4 -> J3,
            -- J6 -> J5 in clarm6/7). Quiet = RSC at 0 and clutch relay off: this
            -- joint can't move (no speed), and its relay powers nothing.
            if msg.on and not needIdent and not noRelay then
                rsc.setTargetSpeed(0)
                sleep(0.15)
                engage()
                LOG("QUIET on (rsc 0, clutch relay off) for J%s", tostring(msg.except))
            else
                release()
                rsc.setTargetSpeed(SLOW_RPM * DRIVE_SIGN)
                LOG("QUIET off")
            end
            idleRef = readAngle()
            rednet.broadcast({joint = MY_JOINT, on = msg.on and true or false}, P .. "quieted")
        elseif proto == P .. "spin" and type(msg) == "table" and msg.joint == MY_JOINT and not needIdent and not noRelay then
            -- Diagnostic: clutch engaged at a slow fixed RSC speed for a few seconds
            -- (no stall cut-off) so the drive train can be watched in game.
            local secs = math.max(0.5, math.min(15, tonumber(msg.secs) or 6))
            local rpm = math.max(-8, math.min(8, math.floor(tonumber(msg.rpm) or 2)))
            local a0 = readAngle()
            rsc.setTargetSpeed(rpm * DRIVE_SIGN)
            sleep(0.15)
            LOG("SPIN start rpm=%d secs=%.1f ang=%.2f rsc_readback=%s", rpm, secs, a0, tostring(rsc.getTargetSpeed()))
            engage()
            -- what every relay is really doing: output it drives / input it sees, per face
            local function relayReport()
                local parts = {}
                for _, r in ipairs(relays) do
                    local rp = peripheral.wrap(r)
                    local o, i = {}, {}
                    for _, sd in ipairs(SIDES) do
                        local ok1, ov = pcall(rp.getAnalogOutput, sd)
                        local ok2, iv = pcall(rp.getAnalogInput, sd)
                        o[#o + 1] = sd:sub(1, 2) .. "=" .. tostring(ok1 and ov or "?")
                        i[#i + 1] = sd:sub(1, 2) .. "=" .. tostring(ok2 and iv or "?")
                    end
                    parts[#parts + 1] = r .. " out[" .. table.concat(o, " ") .. "] in[" .. table.concat(i, " ") .. "]"
                end
                local cs = {}
                for _, sd in ipairs(SIDES) do cs[#cs + 1] = sd:sub(1, 2) .. "=" .. tostring(redstone.getAnalogOutput(sd)) end
                return table.concat(parts, " | ") .. " | computer out[" .. table.concat(cs, " ") .. "]"
            end
            sleep(0.2)
            local rr = relayReport()
            LOG("SPIN relays %s", rr)
            local t0, trace = os.clock(), {}
            while os.clock() - t0 < secs do
                sleep(0.5)
                local a = readAngle()
                trace[#trace + 1] = string.format("%.2f", a)
                if bearingLost then break end
            end
            release()
            rsc.setTargetSpeed(SLOW_RPM * DRIVE_SIGN)
            sleep(prof.SETTLE)
            local a1 = readAngle()
            LOG("SPIN end moved=%.2f trace=%s", shortestDelta(a0, a1), table.concat(trace, ","))
            idleRef = a1
            rednet.broadcast({joint = MY_JOINT, moved = shortestDelta(a0, a1), trace = table.concat(trace, " "), relays = rr}, P .. "spun")
            announceReady()
        elseif proto == P .. "ident" and type(msg) == "table" and msg.joint == MY_JOINT then
            local ok, res, clutch, report = pcall(identify)
            release()
            if not ok then LOG("ERR %s", tostring(res)) clutch, report, res = nil, tostring(res), "error" end
            idleRef = readAngle()
            LOG("IDENT result=%s clutch=%s", tostring(res), tostring(clutch))
            rednet.broadcast({joint = MY_JOINT, result = res, clutch = clutch, report = report, desc = clutchDesc}, P .. "identd")
            announceReady()
        elseif (needIdent or noRelay) and proto == P .. "stream" and type(msg) == "table" and msg.on then
            LOG("REFUSE stream: %s", noRelay and "no relay found" or "clutch relay not identified")
            rednet.broadcast({joint = MY_JOINT, angle = readAngle(), why = "noident", max_err = 0}, P .. "sdone")
        elseif (needIdent or noRelay) and (proto == P .. "arm" or proto == P .. "traj") and type(msg) == "table" and msg.joint == MY_JOINT then
            LOG("REFUSE move: %s", noRelay and "no relay found" or "clutch relay not identified")
            local a = readAngle()
            local target = proto == P .. "arm" and msg.angle or (type(msg.q) == "table" and msg.q[#msg.q]) or a
            rednet.broadcast({joint = MY_JOINT, angle = a, target = target, miss = shortestDelta(a, target), why = "noident"},
                proto == P .. "arm" and P .. "done" or P .. "tdone")
        elseif proto == P .. "stream" and type(msg) == "table" and msg.on then
            local ok, why, maxErr = pcall(streamFollow)
            release()
            if not ok then print("ERROR: " .. tostring(why)) LOG("ERR %s", tostring(why)) why, maxErr = "error", 0 end
            local a = readAngle()
            status(a, "idle")
            idleRef = a
            rednet.broadcast({joint = MY_JOINT, angle = a, why = why, max_err = maxErr}, P .. "sdone")
        elseif proto == P .. "traj" and type(msg) == "table" and msg.joint == MY_JOINT and type(msg.q) == "table" then
            LOG("TRAJ rx n=%d dt=%s start_in=%dms", #msg.q, tostring(msg.dt), (tonumber(msg.t0) or 0) - os.epoch("utc"))
            local ok, why, act, maxErr, rms, trackMiss = pcall(executeTraj, msg)
            release()
            if not ok then print("ERROR: " .. tostring(why)) LOG("ERR %s", tostring(why)) why, act = "error", nil end
            local a = readAngle()
            local target = msg.q[#msg.q]
            local miss = shortestDelta(a, target)
            LOG("TDONE ang=%.2f miss=%.2f why=%s", a, miss, tostring(why))
            status(a, "idle")
            idleRef = a
            rednet.broadcast({joint = MY_JOINT, angle = a, target = target, miss = miss, why = why, act = act,
                max_err = maxErr, rms = rms, track_miss = trackMiss}, P .. "tdone")
        elseif proto == P .. "arm" and type(msg) == "table" and msg.joint == MY_JOINT then
            LOG("RX tgt=%s dur=%s maxrpm=%s", tostring(msg.angle), tostring(msg.duration), tostring(msg.max_rpm))
            curRamp = tonumber(msg.ramp) or prof.RAMP_T
            local ok, why = pcall(executeMove, msg.angle, msg.duration, msg.max_rpm)
            release()
            if not ok then print("ERROR: " .. tostring(why)) LOG("ERR %s", tostring(why)) why = "error" end
            local a = readAngle()
            local miss = shortestDelta(a, msg.angle)
            LOG("DONE ang=%.2f miss=%.2f why=%s", a, miss, tostring(why))
            status(a, "idle")
            idleRef = a
            rednet.broadcast({joint = MY_JOINT, angle = a, target = msg.angle, miss = miss, why = why}, P .. "done")
        end
    end
end

-- Body telemetry rides alongside: this computer sits on body MY_JOINT-1 (J1 on the base has none).
local tele = dofile("tele.lua")
local ok, err = pcall(parallel.waitForAny, main, function() tele.loop(P, MY_JOINT - 1) end)
pcall(release)
if not ok then LOG("FATAL %s", tostring(err)) error(err, 0) end

-- clarm: test terminal for the clutch prototype arm (master 89).
-- Joints J1..J6 = computers 83..88, end effector = 90. cl6_* protocols only,
-- so the old arm on ik6_* (master 57) never hears these commands.
-- Joint space moves, plus IK demos (cdemo.lua: points, trace, dance). Every move is checked against a voxel model of the
-- arm built from clarm.nbt (armkin.lua) and timed so all joints arrive together.

local P = "cl6_"
local NJ = 6
local maxRpm               -- cruise cap, set below to the bearing limit ("slow" = 1, "speed n")
local FAST_RPM             -- "fast" = the bearing limit; the ramps decide the real speed
local settleAfter = false   -- wait for the arm to stop swinging after every move ("settle on|off")
local prof = dofile("profile.lua")   -- shared motion profile (same file on every joint)
local rampT = prof.RAMP_T   -- s per speed ramp (profile.lua explains the choice); "ramp <s>" to change
-- Default to the RSC limit (256). Each joint clamps it to what its bearing allows
-- (prof.capRsc: 96 / gear), and with 1 s ramps a 180 deg move only peaks around
-- 30 bearing RPM anyway. Geared joints are where the high RSC speeds get used.
maxRpm = prof.RSC_MAX
FAST_RPM = prof.RSC_MAX
local kin  = dofile("armkin.lua")    -- voxel model: self-collision / ground / joint limits
local dyn  = dofile("dyn.lua")       -- dynamics model + ring-down measurement (cc_sable telemetry)
local ik   = dofile("ik.lua")        -- inverse kinematics on the same model
ik.init(kin)
local markers = dofile("markers.lua")   -- demo marker blocks (world coords)
local cdemo = dofile("cdemo.lua")    -- points / trace / dance demos
local cdock = dofile("cdock.lua")    -- dock with a flying ship
ik.yield = cdemo.yield
kin.yield = cdemo.yield
-- Keep every move out of the demo markers and the builds next to the arm
-- (groups can be switched off with `obstacles`).
local function setObstacles()
    local obs = markers.all()
    for _, b in ipairs(dofile("worldobs.lua")) do obs[#obs + 1] = b end
    kin.setObstacles(obs, ik.toSchem)
    return #obs
end
setObstacles()

-- ---------- logging ----------
-- Same format as the joints/EE ("epoch_ms WHO EVENT ..."), os.epoch("utc") is
-- shared real time, so all eight logs merge into one timeline. Every command
-- typed (CMD) and every line printed (OUT) is recorded. Never throws.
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
    pcall(function()
        logH.writeLine(string.format("%d M ", os.epoch("utc")) .. line)
        logH.flush()
        logBytes = logBytes + #line + 20
        if logBytes > LOG_MAX then logH.close() openLog() end
    end)
end
pcall(openLog)
local ui = dofile("ui.lua")     -- the screen: status bars, progress, short messages
-- print = detail: always logged, on screen only with `verbose on`.
-- say / good / warn / err = the short lines meant for the screen (also logged).
local function print(...)
    local parts = {}
    for i = 1, select("#", ...) do parts[#parts + 1] = tostring(select(i, ...)) end
    for l in table.concat(parts, " "):gmatch("[^\n]+") do
        LOG("OUT %s", l)
        if ui.verbose then ui.dim(l) end
    end
end
local function say(t, col) LOG("OUT %s", t) ui.say(t, col) end
local function good(t) LOG("OUT %s", t) ui.good(t) end
local function warn(t) LOG("OUT %s", t) ui.warn(t) end
local function err(t) LOG("OUT ! %s", t) ui.err(t) end
LOG("START clarm")

-- ---------- master power clutch ----------
-- The redstone relay on this computer's wired network IS the master clutch (all
-- six relay sides together). Powered = clutch disconnected = arm has NO kinetic
-- power. It starts OFF (startup.lua does this at boot too) and 'power on' only
-- releases it once all six joints report their own clutches held. With no relay,
-- falls back to this computer's own sides.
local outs, relayNames = {}, {}
for _, n in ipairs(peripheral.getNames()) do
    if peripheral.getType(n) == "redstone_relay" then
        relayNames[#relayNames + 1] = n
        local r = peripheral.wrap(n)
        for _, s in ipairs(redstone.getSides()) do outs[#outs + 1] = function(on) r.setOutput(s, on) end end
    end
end
if #outs == 0 then
    warn("No redstone relay - the master clutch uses this computer's own sides")
    for _, s in ipairs(redstone.getSides()) do
        outs[#outs + 1] = function(on) redstone.setOutput(s, on) end
    end
end
local powered = false
local needSync = true      -- re-read joint angles before the next move (cleared after a clean move)
local function powerOff()
    for _, f in ipairs(outs) do f(true) end
    if powered then LOG("POWER off") end
    needSync = true
    powered = false
    ui.setPower(false)
end
local function powerOnRaw() for _, f in ipairs(outs) do f(false) end powered = true LOG("POWER on") ui.setPower(true) end
powerOff()
if #relayNames > 0 then
    for _, s in ipairs(redstone.getSides()) do redstone.setOutput(s, false) end   -- relay is the clutch
end

local modem = peripheral.find("modem", function(_, m) return m.isWireless() end)
if not modem then error("No wireless/ender modem found") end
rednet.open(peripheral.getName(modem))

local angles, online, info = {}, {}, {}
local eeOnline = false

-- Ask every joint (and the EE) for its angle. Returns as soon as everyone
-- expected has answered (normally a tick or two) instead of always waiting out
-- the timeout, which used to add a second or more before every demo move.
local eeExpected = true
local function sync(timeout)
    online, eeOnline = {}, false
    rednet.broadcast({}, P .. "sync")
    local deadline = os.clock() + (timeout or 1.5)
    local nJ = 0
    while true do
        if nJ >= NJ and (eeOnline or not eeExpected) then break end
        local rem = deadline - os.clock()
        if rem <= 0 then break end
        local id, m = rednet.receive(P .. "ready", rem)
        if not id then break end
        if type(m) == "table" then
            if m.joint == 0 then eeOnline = true
            elseif m.joint then
                if not online[m.joint] then nJ = nJ + 1 end
                online[m.joint] = true
                angles[m.joint] = m.angle
                info[m.joint] = {held = m.held, clutch = m.clutch, sign = m.sign, id = id,
                    relays = m.relays or 0, needIdent = m.need_ident and true or false}
            end
        end
    end
    eeExpected = eeOnline
    ui.setOnline(nJ, eeOnline)
end

local function printStatus()
    for j = 1, NJ do
        if online[j] then
            local s = info[j].sign
            local ok = info[j].held and s ~= 0
            say(string.format(" J%d %8.2f deg  %s%s", j, angles[j], info[j].held and "held" or "ENGAGED",
                s == 0 and "  (direction not learned yet)" or ""), ok and colors.white or colors.orange)
        else
            say(string.format(" J%d  OFFLINE", j), colors.red)
        end
    end
    say(" EE  " .. (eeOnline and "online" or "OFFLINE - no GPS checks"), eeOnline and colors.white or colors.orange)
    if maxRpm ~= prof.RSC_MAX or rampT ~= prof.RAMP_T then
        say(string.format(" (max RPM %d, ramps %.2fs)", maxRpm, rampT), colors.lightGray)
    end
end

local function shortestDelta(a, b)
    local d = (b - a) % 360
    if d > 180 then d = d - 360 end
    return d
end

-- Send targets {[j]=angle} with one shared duration so the joints finish
-- roughly together, then wait for every cl6_done. Space bar = emergency stop.
-- Release the master clutch only when every joint is online and holding its clutch.
local function powerOn()
    sync(2)
    local bad = {}
    for j = 1, NJ do
        if not online[j] then bad[#bad + 1] = "J" .. j .. " offline"
        elseif not info[j].held then bad[#bad + 1] = "J" .. j .. " clutch not held" end
    end
    if #bad > 0 then
        powerOff()
        err("Master power stays off: " .. table.concat(bad, ", "))
        return false
    end
    powerOnRaw()
    return true
end

local FAULTS = {stall = true, wrongway = true, error = true, timeout = true, bearing_lost = true, noident = true}

-- One shared duration for every joint so they all arrive together: the time the
-- slowest joint needs at max RPM under the same profile the joints drive with
-- (profile.lua). Each joint then picks its own cruise RPM to fill it.
local function planDuration(deltas)
    local d = 0
    for j, delta in pairs(deltas) do d = math.max(d, prof.sim(j, math.abs(delta), maxRpm, rampT)) end
    return d
end

local function rawMove(targets)
    local deltas, list = {}, {}
    for j, a in pairs(targets) do
        list[#list + 1] = j
        deltas[j] = shortestDelta(angles[j], a)
    end
    table.sort(list)
    if #list == 0 then return {} end
    local duration = planDuration(deltas)
    for _, j in ipairs(list) do
        rednet.broadcast({joint = j, angle = targets[j], duration = duration, max_rpm = maxRpm, ramp = rampT}, P .. "arm")
        LOG("SEND J%d tgt=%.2f from=%.2f dur=%.2f maxrpm=%d cruise=%d", j, targets[j], angles[j] or 0, duration,
            maxRpm, prof.cruiseFor(j, math.abs(deltas[j]), duration, maxRpm, rampT))
    end
    local t0 = os.clock()
    -- profiled move + up to two 1 RPM correction passes, plus margin
    local timer = os.startTimer(duration * 2 + 20)
    local pending, results = #list, {}
    local waiting = {}
    for _, j in ipairs(list) do waiting[j] = true end
    print(string.format("moving %d joint(s), plan %.1fs at max %d RPM  [space = STOP]", #list, duration, maxRpm))
    while pending > 0 do
        local e, a, b, c = os.pullEvent()
        if e == "rednet_message" and c == P .. "done" and type(b) == "table" and waiting[b.joint] then
            waiting[b.joint] = nil
            pending = pending - 1
            angles[b.joint] = b.angle
            b.t = os.clock() - t0
            results[b.joint] = b
            LOG("DONE J%d ang=%.2f tgt=%.2f miss=%.2f why=%s t=%.2f", b.joint, b.angle or 0, b.target or 0,
                b.miss or 0, tostring(b.why), b.t)
        elseif e == "key" and a == keys.space then
            powerOff()
            rednet.broadcast({}, P .. "stop")
            warn("STOPPED - master power off, clutches released")
        elseif e == "timer" and a == timer then
            for j in pairs(waiting) do err("J" .. j .. " didn't finish in time") end
            powerOff()
            rednet.broadcast({}, P .. "stop")
            err("Master power off (timeout)")
            break
        end
    end
    for _, r in pairs(results) do
        if FAULTS[r.why] and powered then
            powerOff()
            err("Master power off: J" .. r.joint .. " reported " .. r.why)
        end
    end
    local first, last = math.huge, 0
    for _, j in ipairs(list) do
        local r = results[j]
        if r then
            if r.why == "ok" then first, last = math.min(first, r.t), math.max(last, r.t) end
            print(string.format(" J%d  -> %8.2f  got %8.2f  miss %+.2f  %.1fs %s", j, r.target, r.angle, r.miss, r.t,
                (r.why == "ok" or r.why == "small") and "" or ("[" .. tostring(r.why) .. "]")))
        end
    end
    local clean = powered
    for _, j in ipairs(list) do
        local r = results[j]
        if not r or (r.why ~= "ok" and r.why ~= "small") then clean = false end
    end
    needSync = not clean
    if settleAfter and powered then
        local waited, rate = dyn.settle(6)
        if waited then
            print(string.format(" settled in %.2fs (%.3f rad/s)", waited, rate))
            LOG("SETTLE t=%.2f rate=%.4f", waited, rate)
        end
    end
    if last > 0 and first < math.huge then
        print(string.format(" arrivals spread %.2fs (plan %.2fs)", last - first, duration))
        LOG("ARRIVE spread=%.2f plan=%.2f last=%.2f", last - first, duration, last)
    end
    return results
end

-- Safe move: refuses poses / paths the voxel model says collide, and splits a
-- move whose limited joint would otherwise take the short way round through
-- its limit (joints always turn the short way).
-- J3 or J5 past its normal range = the arm is (part) folded into its rest pose:
-- only rest / unrest / home may move it from there.
local function folded(q)
    for _, j in ipairs({3, 5}) do
        local lim, a = kin.LIMITS[j], q[j] or 0
        if a < lim[1] or a > lim[2] then return true end
    end
    return false
end

local moveCount = 0   -- every move / trajectory started (restAfterTask: did the task move?)
local function move(targets, opts)
    opts = opts or {}
    moveCount = moveCount + 1
    if not powered and not powerOn() then return {} end   -- auto power on (re-checks every clutch is held)
    local known = true
    for j = 1, NJ do if angles[j] == nil or not online[j] then known = false end end
    if needSync or not known then sync(1) end
    for j in pairs(targets) do
        if info[j] and info[j].needIdent then
            err("J" .. j .. " doesn't know which relay is its clutch yet - run: ident")
            return {}
        end
    end
    local from, to = {}, {}
    for j = 1, NJ do
        if not online[j] then
            if targets[j] then err("J" .. j .. " is offline - not moving") return {} end
        end
        from[j] = angles[j] or 0
        to[j] = targets[j] or from[j]
    end
    if not opts.rest and folded(from) then
        err("The arm is folded in its rest pose - type unrest (or home) first") return {}
    end
    -- opts.checked: the caller's plan already validated this exact pose and path
    -- against the same model offline (demo plans), so skip the slow re-check
    if not opts.unsafe and not opts.checked then
        local why = kin.poseProblem(to)
        if why then err("Refused: that pose would hit something - " .. why) LOG("REFUSE pose %s", why) return {} end
        local pwhy, at = kin.pathProblem(from, to)
        if pwhy then
            err("Refused: the way there would hit something - " .. pwhy)
            print(string.format("  at J=%.0f %.0f %.0f %.0f %.0f %.0f", at[1], at[2], at[3], at[4], at[5], at[6]))
            LOG("REFUSE path %s", pwhy)
            return {}
        end
    end
    -- limited joint moving more than 180: go via the midpoint so the joint's
    -- shortest-way turn matches the checked path
    for j = 1, NJ do
        local lim = kin.LIMITS[j]
        if (lim[1] > -180 or lim[2] < 180) and math.abs(to[j] - from[j]) > 180 then
            local via = {}
            for k = 1, NJ do via[k] = targets[k] and (from[k] + (to[k] - from[k]) / 2) or nil end
            LOG("SPLIT J%d %.1f -> %.1f via %.1f", j, from[j], to[j], via[j])
            local r1 = rawMove(via)
            if not powered then return r1 end
            return rawMove(targets)
        end
    end
    return rawMove(targets)
end

-- ---------- smooth trajectories (traces, dance) ----------
-- qs = list of full poses (unwrapped degrees), one every dt seconds. The arm
-- first moves precisely to qs[1]; then every joint that moves gets its own
-- angle list and a shared start time, follows it with its clutch engaged, and
-- lands the last angle precisely. Joints that don't move stay held. Space =
-- stop. opts.beat(t0) runs alongside (music). Returns the joints' cl6_tdone
-- replies (with the angles they actually had at every sample), or nil.
local TRAJ_FAULTS = {stall = true, wrongway = true, error = true, timeout = true, bearing_lost = true,
    trackerr = true, far = true, nosign = true, badtraj = true, stopped = true, noident = true}

local function runTraj(qs, dt, opts)
    opts = opts or {}
    moveCount = moveCount + 1
    local n = #qs
    if n < 2 then return nil end
    local moving = {}
    for j = 1, NJ do
        for i = 2, n do
            if math.abs(qs[i][j] - qs[1][j]) > 0.05 then moving[#moving + 1] = j break end
        end
    end
    local start = {}
    for j = 1, NJ do
        -- already (nearly) there: aim the short way round from the reading, so a
        -- joint at 179.93 asked for -180 doesn't get a 360 deg "move" split in two
        local a = angles[j]
        local d = a and shortestDelta(a, qs[1][j])
        if d and math.abs(d) < 5 then start[j] = a + d else start[j] = ik.norm180(qs[1][j]) end
    end
    move(start, {checked = opts.checked, rest = opts.rest})
    if not powered then return nil end
    sync(1)
    for j = 1, NJ do
        if not online[j] or math.abs(shortestDelta(angles[j] or 0, start[j])) > 0.5 then
            err(string.format("J%d isn't at the start of the motion (%.2f vs %.2f) - not starting", j, angles[j] or 0, start[j]))
            return nil
        end
    end
    if #moving == 0 then return {} end
    local t0 = os.epoch("utc") + 400
    for _, j in ipairs(moving) do
        local series = {}
        for i = 1, n do series[i] = qs[i][j] end
        rednet.broadcast({joint = j, t0 = t0, dt = dt, q = series}, P .. "traj")
    end
    local dur = (n - 1) * dt
    LOG("TRAJ send joints=%s n=%d dt=%.2f dur=%.1f", table.concat(moving, ","), n, dt, dur)
    print(string.format("following a %.1fs trajectory on %d joint(s)  [space = STOP]", dur, #moving))
    ui.timed(dur + 0.4)
    local results, waiting, pending = {}, {}, #moving
    for _, j in ipairs(moving) do waiting[j] = true end
    local function collect()
        local timer = os.startTimer(dur + 25)
        while pending > 0 do
            local e, a, b, c = os.pullEvent()
            if e == "rednet_message" and c == P .. "tdone" and type(b) == "table" and waiting[b.joint] then
                waiting[b.joint] = nil
                pending = pending - 1
                angles[b.joint] = b.angle
                results[b.joint] = b
                LOG("TDONE J%d ang=%.2f miss=%.2f why=%s max_err=%.3f rms=%.3f track_miss=%.3f", b.joint, b.angle or 0,
                    b.miss or 0, tostring(b.why), b.max_err or 0, b.rms or 0, b.track_miss or 0)
                if TRAJ_FAULTS[b.why] and powered then
                    powerOff()
                    rednet.broadcast({}, P .. "stop")
                    err("Master power off: J" .. b.joint .. " " .. (b.why == "trackerr" and "fell behind its path" or ("reported " .. tostring(b.why))))
                end
            elseif e == "key" and a == keys.space then
                powerOff()
                rednet.broadcast({}, P .. "stop")
                warn("STOPPED - master power off, clutches released")
            elseif e == "timer" and a == timer then
                for j in pairs(waiting) do err("J" .. j .. " didn't finish in time") end
                powerOff()
                rednet.broadcast({}, P .. "stop")
                err("Master power off (timeout)")
                return
            end
        end
    end
    if opts.beat then parallel.waitForAny(collect, function() opts.beat(t0) end) else collect() end
    ui.noBar()
    needSync = true
    return results
end

-- ---------- ident: which relay is the clutch (joints with 2+ relays) ----------
-- Joints J1/J4/J6 have a second relay that keeps a gearshift powered. They work
-- it out from the wiring at boot; `ident` checks it by movement instead (each
-- joint drops one relay at a time with its RSC turning slowly - only the clutch
-- relay makes the bearing move, ~1 deg) and saves the answer on the joint.
local function ident(only)
    sync(2)
    local list = {}
    for j = 1, NJ do
        if online[j] and (info[j].relays or 0) > 1 and (not only or only == j) then list[#list + 1] = j end
    end
    if #list == 0 then say("No joint has more than one relay - nothing to identify") return true end
    if not powered and not powerOn() then return false end
    for _, j in ipairs(list) do
        ui.task(string.format("Finding J%d's clutch relay (~1 deg twitch)", j))
        rednet.broadcast({joint = j}, P .. "ident")
        local m
        local deadline = os.clock() + 12
        while true do
            local rem = deadline - os.clock()
            if rem <= 0 then m = nil break end
            local _, mm = rednet.receive(P .. "identd", rem)
            if not mm then m = nil break end
            if type(mm) == "table" and mm.joint == j then m = mm break end
        end
        if not m then err("J" .. j .. " didn't answer - master power off") powerOff() return false end
        LOG("IDENT J%d result=%s clutch=%s report=%s", j, tostring(m.result), tostring(m.clutch), tostring(m.report))
        say(string.format("J%d: %s  clutch = %s   (moved: %s)", j,
            m.result == "changed" and "CORRECTED the wiring guess" or tostring(m.result), tostring(m.clutch), tostring(m.report)))
        if m.result ~= "ok" and m.result ~= "changed" and m.result ~= "single" then
            err("J" .. j .. ": couldn't tell which relay is the clutch - master power off")
            powerOff()
            return false
        end
    end
    needSync = true
    sync(1.5)
    return true
end

local function where()
    local waited, rate = dyn.settle(6)   -- a fix taken mid-swing measures the swing, not the pose
    if waited then LOG("SETTLE before_fix t=%.2f rate=%.4f", waited, rate) end
    rednet.broadcast({request = true}, P .. "locate")
    local deadline = os.clock() + 6
    while true do
        local rem = deadline - os.clock()
        if rem <= 0 then err("The end effector didn't answer (is computer 90 on, GPS in range?)") return nil end
        local id, m = rednet.receive(P .. "locate", rem)
        if id and type(m) == "table" and m.joint == 0 then
            if m.fail then err("End effector: GPS fix failed") return nil end
            LOG("EE x=%.3f y=%.3f z=%.3f spread=%.3f n=%d", m.x, m.y, m.z, m.spread or 0, m.n or 0)
            print(string.format(" EE  %.3f %.3f %.3f  (+/-%.3f over %d fixes)", m.x, m.y, m.z, m.spread, m.n))
            -- compare with where the model says the EE should be for the current joint angles
            local q = {} for j = 1, NJ do q[j] = angles[j] or 0 end
            local px, py, pz = kin.eeWorld(q)
            m.err = math.sqrt((m.x - px)^2 + (m.y - py)^2 + (m.z - pz)^2)
            print(string.format(" model %.3f %.3f %.3f  -> off by %.3f blocks", px, py, pz, m.err))
            say(string.format("End effector (GPS) %.2f %.2f %.2f - %.3f blocks from the model", m.x, m.y, m.z, m.err),
                m.err < 0.1 and colors.lime or colors.orange)
            LOG("EE model x=%.3f y=%.3f z=%.3f err=%.3f", px, py, pz, m.err)
            return m
        end
    end
end

-- Step test for one joint: out-and-back moves of shrinking size, so you can see
-- the miss at each step size and whether returning to the start is repeatable.
local function test(j, steps)
    sync(1)
    if not online[j] then err("J" .. j .. " offline") return end
    local a0 = angles[j]
    local sizes = steps or {10, 5, 2, 1, 0.5}
    local sum, n, worst = 0, 0, 0
    for _, s in ipairs(sizes) do
        for _, t in ipairs({a0 + s, a0, a0 - s, a0}) do
            local r = move({[j] = t})[j]
            if not r or not powered then err("aborted") return end
            local m = math.abs(r.miss)
            sum, n, worst = sum + m, n + 1, math.max(worst, m)
        end
    end
    good(string.format("J%d test: %d moves, mean miss %.2f, worst %.2f deg", j, n, sum / n, worst))
end

-- Repeatability: go to a pose, locate EE, go home, come back, locate again.
local function repeatability(targets, reps)
    local pts = {}
    for i = 1, reps do
        local home = {}
        for j in pairs(targets) do home[j] = 0 end
        move(home)
        move(targets)
        if not powered then err("aborted") return end
        sleep(0.5)
        local p = where()
        if p then pts[#pts + 1] = p end
    end
    if #pts < 2 then return end
    local mx, my, mz = 0, 0, 0
    for _, p in ipairs(pts) do mx, my, mz = mx + p.x, my + p.y, mz + p.z end
    mx, my, mz = mx / #pts, my / #pts, mz / #pts
    local worst = 0
    for _, p in ipairs(pts) do
        worst = math.max(worst, math.sqrt((p.x - mx)^2 + (p.y - my)^2 + (p.z - mz)^2))
    end
    good(string.format("End effector repeatability over %d runs: worst %.3f blocks from the mean", #pts, worst))
end

local function parsePose(words, from)
    local t = {}
    for j = 1, NJ do
        local w = words[from + j - 1]
        if w and w ~= "_" then
            local v = tonumber(w)
            if not v then return nil end
            t[j] = v
        end
    end
    return t
end

-- ---------- assemble: first turn of a swivel bearing, done safely ----------
-- A swivel bearing assembles its glued blocks the first time its cog turns.
-- That moves every computer and redstone relay riding on it: the computers
-- reboot and the relays reset to unpowered, so every joint above lets go of its
-- clutch at once. With master power on, they all start driving together and the
-- arm breaks. Here power is OFF before anything moves; only the target joint is
-- engaged; power is pulsed for ~2 ticks to start the assembly, cut again before
-- the moved relays matter, and we wait for every joint to be back and holding.
local ASM_PULSE = 0.1      -- s of master power (2 ticks)

-- Quiet every joint except `except`: RSC 0 + clutch relay off (see joint.lua).
-- Needed because before a bearing assembles, the next joint's clutch relay is a
-- plain world block that can power this joint's clutch through a neighbour.
local function quiet(except, on)
    rednet.broadcast({except = except, on = on}, P .. "quiet")
    local want, got = 0, {}
    for j = 1, NJ do if j ~= except and online[j] then want = want + 1 end end
    local deadline = os.clock() + 3
    local n = 0
    while n < want do
        local rem = deadline - os.clock()
        if rem <= 0 then break end
        local _, m2 = rednet.receive(P .. "quieted", rem)
        if not m2 then break end
        if type(m2) == "table" and m2.joint and not got[m2.joint] then got[m2.joint] = true n = n + 1 end
    end
    LOG("QUIET %s except J%d acks=%d/%d", on and "on" or "off", except, n, want)
    return n >= want
end

local function assemble(j)
    powerOff()
    sync(2)
    for k = 1, NJ do
        if not online[k] then err("J" .. k .. " offline - not assembling") return false end
        if k ~= j and not info[k].held then err("J" .. k .. " clutch not held - not assembling") return false end
    end
    rednet.broadcast({joint = j}, P .. "assemble")
    local ack = false
    local deadline = os.clock() + 3
    while os.clock() < deadline do
        local _, m = rednet.receive(P .. "asmack", deadline - os.clock())
        if type(m) == "table" and m.joint == j then ack = true break end
    end
    if not ack then err("J" .. j .. " didn't acknowledge assemble") return false end
    if not quiet(j, true) then quiet(j, false) err("Some joints didn't go quiet - not assembling") return false end
    LOG("ASSEMBLE J%d pulse=%.2f", j, ASM_PULSE)
    powerOnRaw()
    sleep(ASM_PULSE)
    powerOff()
    quiet(j, false)
    rednet.broadcast({joint = j}, P .. "asmdone")
    ui.task(string.format("Assembling J%d: waiting for the joints above", j))
    -- computers carried by the new sub-level reboot; give them time, then confirm
    local t0 = os.clock()
    while true do
        sleep(1)
        sync(1.5)
        local ok, waitingFor = true, {}
        for k = 1, NJ do
            if not online[k] or not info[k].held then ok = false waitingFor[#waitingFor + 1] = "J" .. k end
        end
        if ok then break end
        if os.clock() - t0 > 20 then
            err("Still waiting on " .. table.concat(waitingFor, ", ") .. " after 20s - giving up")
            return false
        end
    end
    say(string.format("J%d assembled", j))
    return true
end

-- Top-down so each assembly carries as little as possible.
local function assembleAll()
    for j = NJ, 1, -1 do
        ui.steps(NJ - j, NJ)
        if not assemble(j) then err("Stopped at J" .. j) return false end
    end
    good("All joints assembled.")
    return true
end

-- ---------- demo: exercise every joint and measure accuracy ----------
-- Joint space only (no IK yet). Amplitudes are deliberately modest because the
-- new arm's collision limits haven't been measured; raise them once you've seen
-- the arm clear everything. Joint types (from the build): J1 yaw, J2 pitch,
-- J3 pitch, J4 roll, J5 pitch, J6 roll.
local DEMO_AMP = {45, 20, 30, 45, 30, 90}       -- single-joint sweep: 0 -> +A -> 0 -> -A -> 0
local DEMO_POSES = {                            -- combined poses, each visited twice for EE repeatability
    {30,  15,  25,  30,  20,  45},
    {-30, -15, -25, -30, -20, -45},
    {0,   20, -30,  45,  25,  90},
}

local function demo()
    sync(2)
    local missing = {}
    for j = 1, NJ do if not online[j] then missing[#missing + 1] = "J" .. j end end
    if #missing > 0 then err("The demo needs every joint online; missing " .. table.concat(missing, ", ")) return end

    local stats = {}
    for j = 1, NJ do stats[j] = {n = 0, sum = 0, worst = 0, faults = 0} end
    local t0 = os.clock()
    LOG("DEMO start maxrpm=%d", maxRpm)

    -- One demo move: record each joint's miss; false = stop/fault, abort the demo.
    local TOTAL, done = 2 + 4 * NJ + 2 * #DEMO_POSES * 2, 0
    local function dmove(targets, label)
        done = done + 1
        ui.task("Joint demo: " .. label)
        ui.steps(done, TOTAL)
        print(">> " .. label)
        local res = move(targets)
        if not powered then return false end      -- space / fault / leak cut power
        for j in pairs(targets) do
            local r = res[j]
            if not r then stats[j].faults = stats[j].faults + 1 return false end
            local m = math.abs(r.miss or 0)
            local s = stats[j]
            s.n, s.sum, s.worst = s.n + 1, s.sum + m, math.max(s.worst, m)
            if r.why ~= "ok" and r.why ~= "small" then s.faults = s.faults + 1 end   -- small = already on target
        end
        return true
    end
    local function home(label)
        local t = {} for j = 1, NJ do t[j] = 0 end
        return dmove(t, label or "home")
    end
    local function pose(p) local t = {} for j = 1, NJ do t[j] = p[j] end return t end

    local aborted = false
    -- Phase 1: start from home
    if not home("start at home") then aborted = true end
    -- Phase 2: each joint on its own, tip first (J6 -> J1), so the lightest joints
    -- prove themselves before the heavy base joints swing the whole arm. Each
    -- joint's first move also learns its drive direction.
    for j = NJ, 1, -1 do                         -- tip first: J6 -> J1
        if aborted then break end
        local a = DEMO_AMP[j]
        for _, t in ipairs({a, 0, -a, 0}) do
            if not dmove({[j] = t}, string.format("J%d -> %g", j, t)) then aborted = true break end
        end
    end
    -- Phase 3: combined poses, each visited twice with home in between; EE position each time
    local eePts = {}
    for rep = 1, 2 do
        for i, p in ipairs(DEMO_POSES) do
            if aborted then break end
            if not dmove(pose(p), string.format("pose %d (visit %d)", i, rep)) then aborted = true break end
            sleep(0.5)                              -- let the arm stop swaying before the GPS fix
            local e = eeOnline and where() or nil
            if e then eePts[i] = eePts[i] or {} table.insert(eePts[i], e) end
            if not home("home") then aborted = true break end
        end
    end
    if not aborted then home("finish at home") end

    -- Summary
    if aborted then err("Demo stopped - partial results:") else good(string.format("Demo complete in %.0fs", os.clock() - t0)) end
    say(" joint  moves  mean miss  worst  faults", colors.lightGray)
    for j = 1, NJ do
        local s = stats[j]
        say(string.format("  J%d    %3d     %5.2f    %5.2f    %d", j, s.n, s.n > 0 and s.sum / s.n or 0, s.worst, s.faults),
            s.faults > 0 and colors.red or colors.white)
        LOG("DEMO J%d moves=%d mean=%.3f worst=%.3f faults=%d", j, s.n, s.n > 0 and s.sum / s.n or 0, s.worst, s.faults)
    end
    for i = 1, #DEMO_POSES do
        local pts = eePts[i]
        if pts and #pts >= 2 then
            local a, b = pts[1], pts[2]
            local d = math.sqrt((a.x - b.x)^2 + (a.y - b.y)^2 + (a.z - b.z)^2)
            say(string.format(" pose %d: back within %.3f blocks (GPS +/-%.3f)", i, d,
                math.max(a.spread or 0, b.spread or 0)))
            LOG("DEMO pose%d ee_repeat=%.3f", i, d)
        end
    end
    if not eeOnline then warn(" (end effector offline - no position check)") end
    LOG("DEMO %s", aborted and "aborted" or "done")
end

dyn.init({P = P, NJ = NJ, kin = kin, prof = prof, move = move, sync = sync, angles = angles,    LOG = LOG, print = say, getMaxRpm = function() return maxRpm end, getRamp = function() return rampT end})
cdemo.init({P = P, kin = kin, ik = ik, markers = markers, move = move, runTraj = runTraj, sync = sync, angles = angles,
    where = where, LOG = LOG, print = print, ui = ui, say = say, good = good, warn = warn, err = err,
    isPowered = function() return powered end,
    eeOnline = function() return eeOnline end})
cdock.init({P = P, kin = kin, ik = ik, move = move, sync = sync, angles = angles, LOG = LOG, ui = ui,
    say = say, good = good, warn = warn, err = err, planLegs = cdemo.planLegs, dyn = dyn, cdemo = cdemo, runTraj = runTraj,
    isPowered = function() return powered end, powerOn = powerOn, powerOff = powerOff,
    markSync = function() needSync = true end})
local W_ = colors.white
local HELP_MAIN = {
    {"DEMOS", colors.yellow},
    {"points", W_, "touch every red marker"},
    {"trace circle|square", W_, "glide around the shapes"},
    {"ride tip|face [speed]", W_, "stand on it and ride"},
    {"dance", W_, "jukebox dance"},
    {"ferry [station]", W_, "platform-to-platform rides"},
    {"dock cube|ship|drone [tow X Y Z|keep]", W_, "dock (and tow)"},
    {"release", W_, "let go of a kept dock"},
    {"demo", W_, "every joint + accuracy"},
    {"touch x y z", W_, "touch any block"},
    {"MOVE", colors.yellow},
    {"home  j / jr n deg", W_, "home (rest), joint to / by"},
    {"pose a1..a6", W_, "several joints (_ = leave)"},
    {"unrest", W_, "unfold to upright (all 0)"},
    {"OTHER", colors.yellow},
    {"status where markers", W_, "stop quit"},
    {"help all", colors.lightGray, "setup + testing commands"},
}
local HELP_ALL = {
    {"SETUP / TESTING", colors.yellow},
    {"assemble n|all  ident [n]  recal [n]", W_},
    {"reboot [n]  power on|off  outputs", W_},
    {"ring n [deg]  dyn  spin n [s] [rpm] [quiet]", W_},
    {"test n  rep reps a1..a6  check a1..a6  limits", W_},
    {"speed rpm  slow  fast  ramp s  settle on|off", W_},
    {"replan  verbose on|off", W_},
    {"obstacles [platforms|points|shapes on|off]", W_},
    {"OPTIONS", colors.yellow},
    {"points check  trace <shape> [hover] [speed] [check]", W_},
    {"ride tip|face [speed]  dance [beats]", W_},
    {"ferry [station] [speed]", W_, "speed 0.5-6, Q stops"},
    {"dock cube|ship|drone [gap] [nocal|cal] [keep] [tow X Y Z]", W_},
    {"dockplan X Y Z DX DY DZ [pre] [avoid]", W_},
    {"dyncal <name>  measure + save dynamics with the held ship", W_},
    {"orient  turn the held ship nose-up (before a launch)", W_},
    {"launchpose [set|find]  ship to launch pose / save now", W_},
    {"held drone  still latched after a clarm restart", W_},
    {"restart  reload clarm + drone + station code (restart full = whole arm, remote)", W_},
    {" keep: hold on until release (station: cl6_cmd)", W_},
    {" tow: [free] [speed S] [nohull]  free=may tilt", W_},
    {"space bar = emergency stop during a move", colors.lightGray},
}

-- One line after a manual move: done, and how close the worst joint landed.
local function moveReport(res)
    local worst, wj, n = 0, nil, 0
    for j, r in pairs(res or {}) do
        n = n + 1
        if math.abs(r.miss or 0) >= worst then worst, wj = math.abs(r.miss or 0), j end
    end
    if n == 0 then return end
    if powered then good(string.format("Done - every joint within %.2f deg (worst J%d)", worst, wj)) end
end

-- ---------- rest pose = home (long revolute arm) ----------
-- One smooth trajectory, every joint starting and stopping together: J4 and J5
-- turn 180 (the wrist clears the J2-J3 link, the tool folds up beside the
-- forearm) while J3 folds the forearm down until J5's module sits a block
-- above J2's. The wrist leads and J3 lags (straight lockstep would drive the
-- tool through the upper arm at ~125 deg). From pose q0 (u = 0) to R (u = 1):
--   J4, J5: q0 + (R - q0)(1 - (1-u)^2)   J3: q0 + (R - q0) u^2   others: linear
-- From upright to rest this was checked block-exactly offline (rotated-cube
-- test, scratchpad foldpath.py): min gap 0.70 blocks, 0.62 with 4 deg of
-- tracking error. From anywhere else every way of getting each joint to 180
-- (+ or -) is tried, shortest first, and the first that clears is used.
-- Every path is checked here with J3 / J5 free to pass their normal ranges.
local REST_DEG_S = 70      -- peak joint speed: at 180 and 100 deg/s the wrist fell >4 deg behind in game (trackerr)
local REST_DT = 0.05       -- s between trajectory samples
local REST_CLEAR = 0.3     -- blocks of extra clearance the fold checks demand (exact test: >= 0.53 on test poses)
local REST = {0, 0, 180, 180, 180, 0}
local UPRIGHT = {0, 0, 0, 0, 0, 0}
local function foldPath(q0, R)
    return function(u)
        local lead, lag = 1 - (1 - u) ^ 2, u * u
        local q = {}
        for j = 1, NJ do
            local h = (j == 4 or j == 5) and lead or (j == 3 and lag or u)
            q[j] = q0[j] + (R[j] - q0[j]) * h
        end
        return q
    end
end
local restPose = foldPath(UPRIGHT, REST)
local function norm180(a) return (a + 180) % 360 - 180 end
-- where on the upright<->rest path the arm is (u) and how far off it (worst joint, deg)
local function restU(q)
    local x = {}
    for j = 1, NJ do x[j] = q[j] or 0 end
    for _, j in ipairs({3, 4, 5}) do if x[j] < -90 then x[j] = x[j] + 360 end end   -- the fold reads +-180
    local bu, bd = 0, math.huge
    for i = 0, 400 do
        local p, d = restPose(i / 400), 0
        for j = 1, NJ do d = math.max(d, math.abs(p[j] - x[j])) end
        if d < bd then bu, bd = i / 400, d end
    end
    return bu, bd
end
local function mj(x) return x * x * x * (10 - 15 * x + 6 * x * x) end   -- minimum-jerk timing
local function restTraj(path, u0, u1)
    local N, peak, prev = 400, 0, path(u0)
    for i = 1, N do
        local p = path(u0 + (u1 - u0) * mj(i / N))
        for j = 1, NJ do peak = math.max(peak, math.abs(p[j] - prev[j]) * N) end
        prev = p
    end
    local n = math.max(2, math.ceil(math.max(1.0, peak / REST_DEG_S) / REST_DT) + 1)
    local qs = {}
    for i = 0, n - 1 do qs[#qs + 1] = path(u0 + (u1 - u0) * mj(i / (n - 1))) end
    return qs, REST_DT
end
-- nil if the path is clear, else why (J3 / J5 may pass their single-joint ranges)
local function foldProblem(path, u0, u1)
    local a, b = path(u0), path(u1)
    local travel = 0
    for j = 1, NJ do travel = math.max(travel, math.abs(b[j] - a[j])) end
    local n = math.max(40, math.ceil(travel / (kin.nObstacles > 0 and 1 or 2)))
    local saved = {kin.LIMITS[3], kin.LIMITS[5]}
    kin.LIMITS[3], kin.LIMITS[5] = {-360, 360}, {-360, 360}
    -- 0.3 extra between parts that aren't neighbours: the centre-distance test
    -- alone passed a fold that the exact cube test gave only 0.03 clearance
    kin.CLEAR = REST_CLEAR
    local ok, why = pcall(function()
        for i = 0, n do
            if i % 20 == 0 then sleep(0) end
            local w = kin.poseProblem(path(u0 + (u1 - u0) * i / n))
            if w then return w end
        end
    end)
    kin.LIMITS[3], kin.LIMITS[5] = saved[1], saved[2]
    kin.CLEAR = 0
    if not ok then return tostring(why) end
    return why
end
local function goUprightPlanned(q)
    local legs = cdemo.planHome(q)
    if not legs then err("No clear way upright from here - move a joint away first (j n deg)") return false end
    for _, l in ipairs(legs) do
        local t = {} for j = 1, NJ do t[j] = l[j] end
        local res = move(t, {checked = true})
        if not powered or not res or next(res) == nil then return false end
    end
    return true
end

-- toRest: fold into the rest pose (= home); else unfold to upright (all 0)
local function restMove(toRest)
    sync(1)
    local q = {}
    for j = 1, NJ do
        if not online[j] or angles[j] == nil then err("J" .. j .. " is offline - not moving") return false end
        q[j] = angles[j]
    end
    local u0, off = restU(q)
    local path, ua, ub, how
    if off <= 5 then
        path, ua, ub, how = restPose, u0, toRest and 1 or 0, "path"
        if math.abs(ub - ua) < 0.002 and off < 0.5 then say(toRest and "Already resting" or "Already upright") return true end
        local why = foldProblem(path, ua, ub)
        if why then err("Refused: the fold would hit something - " .. why) LOG("REST refuse %s", why) return false end
    elseif not toRest then
        if folded(q) then err(string.format("Folded but %.0f deg off the rest path - move it by hand (j n deg)", off)) return false end
        ui.task("Going upright")
        if goUprightPlanned(q) then good("Upright") return true end
        return false
    else
        -- straight into the fold from here: each of J3/J4/J5 can reach 180 either way round
        ui.task("Home: finding a clear way into rest...")
        local cands = {}
        for _, s3 in ipairs({180, -180}) do for _, s4 in ipairs({180, -180}) do for _, s5 in ipairs({180, -180}) do
            local R = {q[1] + norm180(-q[1]), 0, s3, s4, s5, q[6] + norm180(-q[6])}
            local cost = 0
            for j = 1, NJ do cost = math.max(cost, math.abs(R[j] - q[j])) end
            cands[#cands + 1] = {R = R, cost = cost}
        end end end
        table.sort(cands, function(x, y) return x.cost < y.cost end)
        for _, c in ipairs(cands) do
            local p = foldPath(q, c.R)
            if not foldProblem(p, 0, 1) then path, ua, ub, how = p, 0, 1, "direct" break end
        end
        if not path then
            -- no straight way in: the planned way upright, then the usual fold
            LOG("REST no direct fold - going upright first")
            if not goUprightPlanned(q) then return false end
            sync(1)
            for j = 1, NJ do q[j] = angles[j] or 0 end
            u0, off = restU(q)
            if off > 5 then err("Couldn't get onto the rest path") return false end
            path, ua, ub, how = restPose, u0, 1, "via upright"
            local why = foldProblem(path, ua, ub)
            if why then err("Refused: the fold would hit something - " .. why) return false end
        end
    end
    local qs, dt = restTraj(path, ua, ub)
    LOG("REST %s %s u %.3f -> %.0f (%.1f deg off) %.1fs", toRest and "fold" or "unfold", how, ua, ub, off, (#qs - 1) * dt)
    ui.task(toRest and "Folding into rest (home)" or "Unfolding")
    local results = runTraj(qs, dt, {checked = true, rest = true})
    if not results or not powered then err(toRest and "Fold didn't finish" or "Unfold didn't finish") return false end
    if toRest then good("Home: resting, folded with J5 above J2")
    else good("Unfolded - upright") end
    return true
end

-- Tasks that finish back home (upright) then fold into rest. Only when the task
-- really moved the arm and ended upright: a ride or a stopped dock holds its pose,
-- a stop / trackerr cuts power - none of those fold.
local TASK_REST = {demo = 1, points = 1, trace = 1, dance = 1, dock = 1, follow = 1, ferry = 1, touch = 1}
local function restAfterTask(movesBefore)
    if not powered or moveCount == movesBefore then return end
    sync(1)
    for j = 1, NJ do
        if not online[j] or angles[j] == nil or math.abs(norm180(angles[j])) > 2 then return end
    end
    LOG("REST after task")
    restMove(true)
end

-- One command line, from the keyboard or the remote file. Returns "quit" to exit.
local busy = false   -- only one command runs at a time (keyboard and remote share it)

-- restart: reload clarm itself (new code) without rebooting computer 89 - a reboot reboots
-- the EE and drops whatever it holds. Also sent to the drone + station (dr_restart), which
-- restart too; a dr_restart from them restarts clarm. What it held and the master power
-- come back after (the "reheld" file).
local START_T = os.clock()
local restartReq = false
local REHELD = "reheld"
local function softRestart(by)
    local h = cdock.holding or cdock.kept or cdock.restartReq
    local f = fs.open(REHELD, "w")
    f.write(textutils.serialise({id = h and h.id, powered = powered}))
    f.close()
    LOG("RESTART %s (clarm only%s)", by, h and (", holding " .. tostring(h.id)) or "")
    good("Restarting clarm (" .. by .. ")...")
    restartReq = true
end
local function runCommand(line, fromRemote)
        local w = {}
        for s in (line or ""):gmatch("%S+") do w[#w + 1] = s end
        local cmd = w[1]
        local n = tonumber(w[2])
        local MOVING = {j = 1, jr = 1, pose = 1, test = 1, demo = 1, ident = 1, spin = 1, points = 1, trace = 1,
            dance = 1, dock = 1, follow = 1, ferry = 1, ride = 1, touch = 1, ring = 1, rep = 1, release = 1}
        local movesBefore = moveCount
        if MOVING[cmd] and folded(angles) then          -- resting: unfold, then do the job
            say("Coming out of rest first")
            if not restMove(false) then return end
        end
        if cmd == nil then
        elseif cmd == "rest" or cmd == "home" then restMove(true)
        elseif cmd == "unrest" or cmd == "upright" then restMove(false)
        elseif cmd == "help" then ui.help(w[2] == "all" and HELP_ALL or HELP_MAIN)
        elseif cmd == "verbose" then ui.verbose = (w[2] ~= "off") say("verbose " .. (ui.verbose and "on: move detail shown" or "off"))
        elseif cmd == "quit" or cmd == "exit" then return "quit"
        elseif cmd == "status" then sync(1.5) printStatus()
        elseif cmd == "power" and w[2] == "on" then powerOn()
        elseif cmd == "power" and w[2] == "off" then powerOff() say("Master power off")
        elseif cmd == "outputs" then
            for _, s in ipairs(redstone.getSides()) do
                say(string.format(" %-6s out=%-5s  %s", s, tostring(redstone.getOutput(s)),
                    peripheral.getType(s) or "-"))
            end
            for _, r in ipairs(relayNames) do
                local rp = peripheral.wrap(r)
                say(string.format(" relay %s top=%s (master clutch)", r, tostring(rp.getOutput("top"))))
            end
            say(" master power " .. (powered and "ON (clutch unpowered)" or "off (clutch powered)"))
        elseif cmd == "j" and n and tonumber(w[3]) then
            ui.task(string.format("Moving J%d to %s deg", n, w[3])) moveReport(move({[n] = tonumber(w[3])}))
        elseif cmd == "jr" and n and tonumber(w[3]) then
            sync(1)
            if angles[n] then
                ui.task(string.format("Moving J%d by %s deg", n, w[3])) moveReport(move({[n] = angles[n] + tonumber(w[3])}))
            else err("J" .. n .. " offline") end
        elseif cmd == "pose" then
            local t = parsePose(w, 2)
            if t then ui.task("Moving to pose") moveReport(move(t)) else err("usage: pose a1 a2 a3 a4 a5 a6 (_ to skip)") end
        elseif cmd == "test" and n then test(n)
        elseif cmd == "demo" then demo()
        elseif cmd == "ident" then ident(n)
        elseif cmd == "spin" and n then
            -- diagnostic: hold joint n's clutch engaged at a slow speed for a few seconds
            local secs = math.max(0.5, math.min(15, tonumber(w[3]) or 6))
            local rpm = math.max(-8, math.min(8, math.floor(tonumber(w[4]) or 2)))
            local hush = (w[5] == "quiet")
            sync(1)
            local maxDeg = math.abs(rpm) * 6 * prof.gear(n) * secs + 2
            for _, sgn in ipairs({1, -1}) do
                local q = {} for j = 1, NJ do q[j] = angles[j] or 0 end
                q[n] = q[n] + sgn * maxDeg
                local why = kin.poseProblem(q)
                if why then err(string.format("spin refused: J%d up to %+.0f deg could hit something - %s", n, sgn * maxDeg, why)) return end
            end
            if not powered and not powerOn() then return end
            if hush and not quiet(n, true) then quiet(n, false) err("Some joints didn't go quiet - not spinning") return end
            ui.task(string.format("Spin test J%d", n))
            say(string.format("J%d: clutch engaged at %d RSC RPM for %.1fs (up to %.0f deg)%s - watch its drive", n, rpm, secs, maxDeg,
                hush and ", every other joint quiet (RSC 0, relay off)" or ""))
            rednet.broadcast({joint = n, secs = secs, rpm = rpm}, P .. "spin")
            local _, m = rednet.receive(P .. "spun", secs + 5)
            if hush then quiet(n, false) end
            if type(m) == "table" then
                say(string.format("J%d moved %.2f deg; angle every 0.5s: %s", n, m.moved or 0, tostring(m.trace)))
                if m.relays then say("  while engaged: " .. tostring(m.relays), colors.lightGray) end
            else err("J" .. n .. " didn't report back") powerOff() end
            needSync = true
        elseif cmd == "markers" then cdemo.markers()
        elseif cmd == "points" then cdemo.points(w[2] == "check")
        elseif cmd == "trace" and (w[2] == "square" or w[2] == "circle") then
            -- trace <shape> [hover] [speed] [check]
            local nums, check = {}, false
            for i = 3, #w do if w[i] == "check" then check = true elseif tonumber(w[i]) then nums[#nums + 1] = tonumber(w[i]) end end
            cdemo.trace(w[2], nums[1], nums[2], check)
        elseif cmd == "dance" then cdemo.dance(n)
        elseif cmd == "restart" and (w[2] or ""):lower() ~= "full" then
            -- restart: clarm, the drone and the station all reload their code
            rednet.broadcast({from = os.getComputerID(), by = "clarm"}, "dr_restart")
            softRestart(fromRemote and "remote" or "typed")
        elseif cmd == "restart" and (cdock.holding or cdock.kept) then
            err("restart full reboots the EE and would drop what it holds - use  restart")
        elseif cmd == "restart" and fromRemote then
            -- restart full, remote only: reboot the whole arm (joints + EE reload their code too)
            good("Restarting clarm (remote request)...")
            LOG("RESTART remote")
            local h = fs.open("autoclarm", "w") h.write("1") h.close()
            sleep(0.5)
            os.reboot()
        elseif cmd == "obstacles" then
            -- obstacles [platforms|points|shapes on|off]
            local g, v = w[2], w[3]
            if g and markers.enabled[g] ~= nil and (v == "on" or v == "off") then
                markers.enabled[g] = (v == "on")
                markers.saveEnabled()
                local n = setObstacles()
                cdemo.resign()
                good(string.format("%s %s - %d obstacle blocks now. Demos replan as needed.", g, v == "on" and "ON" or "OFF", n))
                if v == "off" then say("(only do this once the blocks are removed: /function clarm:" .. (g == "points" and "points" or g) .. "_clear)") end
            elseif g then
                err("obstacles: use  obstacles platforms|points|shapes on|off")
            end
            for _, k in ipairs({"platforms", "points", "shapes"}) do
                say(string.format("  %-10s %s", k, markers.enabled[k] and "on (avoided)" or "OFF (ignored)"),
                    markers.enabled[k] and colors.white or colors.orange)
            end
        elseif cmd == "dock" or cmd == "follow" then
            -- dock [cube|ship|beacon id] [gap] [nocal] [tow X Y Z [free] [speed S] [nohull]]
            local gap, o = nil, {}
            local i = 3
            while i <= #w do
                local a = w[i]:lower()
                if a == "nocal" then o.nocal = true
                elseif a == "cal" then o.cal = true
                elseif a == "keep" then o.keep = true
                elseif a == "free" or a == "unlock" then o.free = true
                elseif a == "nohull" then o.nohull = true
                elseif a == "tow" then o.tow = {w[i + 1], w[i + 2], w[i + 3]} i = i + 3
                elseif a == "speed" and tonumber(w[i + 1]) then o.speed = tonumber(w[i + 1]) i = i + 1
                elseif tonumber(a) then gap = tonumber(a)
                else err("dock: don't know '" .. w[i] .. "'") return end
                i = i + 1
            end
            if o.tow and not (o.tow[1] and o.tow[2] and o.tow[3]) then err("dock ... tow X Y Z  (~ = relative, e.g. tow ~3 ~ ~)") return end
            -- the drone spins down once latched: don't shake it with the dynamics calibration
            if (w[2] or ""):lower() == "drone" and not o.cal then o.nocal = true end
            cdock.dock(w[2], gap, o)
        elseif cmd == "held" then
            -- held drone: after a clarm restart, take the still-latched drone as held again
            local ok, why = cdock.adopt(w[2])
            cdock.result = (ok and "" or "fail ") .. tostring(why)
            if ok then good(why) else err("held: " .. tostring(why)) end
        elseif cmd == "orient" then
            -- orient: turn the held ship (dock ... keep, then q / stop) so its nose points straight up
            local ok, why = cdock.orient()
            cdock.result = (ok and "" or "fail ") .. tostring(why)
            if not ok then err("orient: " .. tostring(why)) end
        elseif cmd == "launchpose" then
            -- launchpose [find]: move the held ship to the saved launch spot (find = look for one first)
            local ok, why = cdock.launchPose(w[2] == "find" or (w[2] == "set" and "set") or nil)
            cdock.result = (ok and "" or "fail ") .. tostring(why)
            if ok then good(why) else err("launchpose: " .. tostring(why)) end
        elseif cmd == "dyncal" then
            -- dyncal <name>: measure the arm's dynamics with the held ship (after q left it attached)
            local nm = line:match("^%s*%S+%s+(.-)%s*$")
            local r, why = cdock.calibrate(nm)
            if not r then err("dyncal: " .. tostring(why)) end
        elseif cmd == "dockplan" then
            -- dockplan X Y Z DX DY DZ [UX UY UZ] [pre] [avoid]: where the drone's connector will be;
            -- answers "ok there" or "move X Y Z" (a nearby spot the arm can reach and glide in to)
            local v, o = {}, {}
            for i = 2, #w do
                local a = w[i]:lower()
                if tonumber(a) then v[#v + 1] = tonumber(a)
                elseif a == "pre" then o.pre = true
                elseif a == "avoid" then o.avoid = true
                else err("dockplan: don't know '" .. w[i] .. "'") return end
            end
            if #v ~= 6 and #v ~= 9 then err("dockplan X Y Z DX DY DZ [UX UY UZ] [pre] [avoid]") return end
            ui.task("Planning a dock at " .. string.format("%.1f %.1f %.1f", v[1], v[2], v[3]) .. "...")
            local r = cdock.plan({id = cdock.TARGETS.drone, x = v[1], y = v[2], z = v[3], dx = v[4], dy = v[5], dz = v[6],
                ux = v[7] or 0, uy = v[8] or 1, uz = v[9] or 0}, o)
            cdock.result = (r.ok and "" or "fail ") .. r.msg
            if r.ok then good("Dock plan: " .. r.msg) else err("Dock plan: " .. r.msg) end
        elseif cmd == "release" then
            if not (cdock.holding or cdock.kept) then warn("Nothing held (dock ... keep holds on).") end
            cdock.release()
        elseif cmd == "ferry" then
            -- ferry [start station] [speed]
            local start, speed
            for i = 2, #w do if tonumber(w[i]) then speed = tonumber(w[i]) else start = w[i]:lower() end end
            cdemo.ferry(start, speed)
        elseif cmd == "ride" then
            -- ride [tip|side|face] [blocks/s], words in any order; no speed = ask
            local mode, speed = "tip", nil
            for i = 2, #w do
                local a = w[i]:lower()
                if a == "tip" or a == "side" or a == "face" then mode = a
                elseif tonumber(a) then speed = tonumber(a)
                else err("ride: don't know '" .. w[i] .. "' - use: ride tip|face [speed]") return end
            end
            local lo, hi = cdemo.rideRange(mode)
            if not speed then
                if fromRemote then
                    speed = cdemo.RIDE_SPEED
                    say(string.format("No speed given - using %.1f blocks/s (range %.1f - %.1f)", speed, lo, hi), colors.lightGray)
                else
                    ui.task(string.format("Ride speed? %.1f-%.1f blocks/s (%.1f = gentle)", lo, hi, cdemo.RIDE_SPEED), colors.cyan)
                    term.setTextColor(colors.cyan) write("speed> ") term.setTextColor(colors.white)
                    speed = tonumber(read())
                    term.clearLine() term.setCursorPos(1, 1)
                    if not speed then warn("Ride cancelled") return end
                end
            end
            cdemo.ride(mode, speed)
        elseif cmd == "touch" and n and tonumber(w[3]) and tonumber(w[4]) then
            cdemo.touch(math.floor(n), math.floor(tonumber(w[3])), math.floor(tonumber(w[4])))
        elseif cmd == "replan" then cdemo.replan()
        elseif cmd == "assemble" and w[2] == "all" then assembleAll()
        elseif cmd == "assemble" and n then assemble(n)
        elseif cmd == "where" then where()
        elseif cmd == "check" then
            sync(1)
            local t = parsePose(w, 2)
            if not t then err("usage: check a1 .. a6 (_ = current)")
            else
                local q = {} for j = 1, NJ do q[j] = t[j] or angles[j] or 0 end
                local from = {} for j = 1, NJ do from[j] = angles[j] or 0 end
                local why = kin.poseProblem(q)
                local pwhy = kin.pathProblem(from, q)
                if why then err("pose would hit something: " .. why) else good("pose clear") end
                if pwhy then err("the way there would hit something: " .. pwhy) else good("path from here clear") end
                local x, y, z = kin.eeWorld(q)
                say(string.format("End effector would be at %.2f %.2f %.2f", x, y, z))
            end
        elseif cmd == "dyn" then dyn.dyn()
        elseif cmd == "bodies" then dyn.bodies()
        elseif cmd == "ring" and n then dyn.ring(n, tonumber(w[3]))
        elseif cmd == "limits" then
            for j = 1, NJ do
                local l = kin.LIMITS[j]
                say(string.format(" J%d  %s", j, (l[1] <= -180 and l[2] >= 180) and "free" or (l[1] .. " .. " .. l[2])))
            end
            say(" (plus a full-arm collision check on every move)", colors.lightGray)
        elseif cmd == "rep" and n then
            local t = parsePose(w, 3)
            if t then repeatability(t, n) else err("usage: rep <reps> a1 .. a6") end
        elseif cmd == "ramp" and n then rampT = math.max(0.05, n) say(string.format("Speed ramps %.2fs", rampT)) LOG("RAMP %.2f", rampT)
        elseif cmd == "settle" then settleAfter = (w[2] == "on") say("Settle after moves: " .. (settleAfter and "on" or "off"))
        elseif cmd == "slow" then maxRpm = 1 say("Max RPM 1")
        elseif cmd == "fast" then maxRpm = FAST_RPM say("Max RPM " .. FAST_RPM)
        elseif cmd == "speed" and n then
            maxRpm = math.max(1, math.min(prof.RSC_MAX, math.floor(n)))
            say("Max RPM " .. maxRpm .. (n > prof.RSC_MAX and (" (RSC limit is " .. prof.RSC_MAX .. ")") or "") .. " - each joint also caps at its bearing limit")
        elseif cmd == "stop" then
            powerOff() rednet.broadcast({}, P .. "stop") warn("STOPPED - master power off, clutches released")
        elseif cmd == "recal" then
            rednet.broadcast({joint = n}, P .. "recal")
            say("Drive direction forgotten for" .. (n and (" J" .. n) or " all joints") ..
                "; the next move of each relearns it at 1 RPM")
            sleep(0.5) sync(1.5) printStatus()
        elseif cmd == "reboot" then
            -- A rebooting computer drops its outputs for a moment, which would
            -- engage that joint's clutch, so the arm loses power first.
            powerOff()
            rednet.broadcast({joint = n}, P .. "reboot")
            ui.task("Rebooting the joints") sleep(3) sync(3) printStatus()
        else err("Unknown command or arguments - type help") end
        if TASK_REST[cmd] then restAfterTask(movesBefore) end
end

local function repl()
    term.redirect(ui.init())          -- from here, term = the prompt line
    ui.task("Checking the joints...")
    sync(2)
    powerOn()   -- auto: stays on between tests; faults still cut it instantly
    local unknown = {}
    for j = 1, NJ do if online[j] and info[j].needIdent then unknown[#unknown + 1] = j end end
    if #unknown > 0 and powered then
        warn("Clutch relay not known yet on J" .. table.concat(unknown, ", J") .. " - identifying by movement")
        for _, j in ipairs(unknown) do if not ident(j) then break end end
    end
    ui.help(HELP_MAIN)
    ui.idle()
    local history = {}
    while true do
        term.setCursorPos(1, 1) term.clearLine()
        term.setTextColor(powered and colors.lime or colors.orange) write("> ")
        term.setTextColor(colors.white)
        local line = read(nil, history)
        if line and line ~= "" then table.insert(history, line) LOG("CMD %s", line) end
        while busy do sleep(0.1) end
        busy = true
        local cmd = (line or ""):match("^%s*(%S+)")
        if cmd and cmd ~= "help" then ui.clear() ui.task(line) end
        local ok2, r = pcall(runCommand, line)
        busy = false
        if not ok2 then error(r, 0) end      -- keep Ctrl+T / crash behaviour (power cut below)
        if cmd ~= "help" then ui.idle() end
        if r == "quit" then return end
    end
end

-- Remote control through the computer's own disk: write clarm commands, one
-- per line, into /remote.cmd (on the PC: computercraft/computer/89/remote.cmd).
-- They run exactly like typed commands - every safety check still applies -
-- and show on screen as "[remote] ...". The file is deleted once read.
local REMOTE_FILE = "remote.cmd"
local function remoteWatch()
    while true do
        sleep(0.5)
        if not busy and fs.exists(REMOTE_FILE) then
            local f = fs.open(REMOTE_FILE, "r")
            local text = f and f.readAll() or ""
            if f then f.close() end
            fs.delete(REMOTE_FILE)
            for line in text:gmatch("[^\r\n]+") do
                if line:match("%S") then
                    LOG("RCMD %s", line)
                    busy = true
                    local cmd = line:match("^%s*(%S+)")
                    if cmd ~= "help" then ui.clear() ui.task("(remote) " .. line) end
                    local ok2, r = pcall(runCommand, line, true)
                    busy = false
                    if not ok2 then
                        powerOff()
                        err("Remote command failed: " .. tostring(r) .. " - master power off")
                        LOG("RERR %s", tostring(r))
                        ui.idle()
                        break
                    end
                    if r == "quit" then warn("(remote quit ignored - type it here instead)") end
                    if cmd ~= "help" then ui.idle() end
                end
            end
            LOG("RDONE")
        end
    end
end

-- Runs alongside the prompt: a joint that moves while it should be held means
-- its clutch isn't getting redstone, so the whole arm loses power at once.
local function leakWatch()
    while true do
        local _, m = rednet.receive(P .. "leak")
        if type(m) == "table" then LOG("LEAK J%s drift=%.2f ang=%.2f", tostring(m.joint), tonumber(m.drift) or 0, tonumber(m.angle) or 0) end
        if type(m) == "table" then
            local wasOn = powered
            powerOff()
            rednet.broadcast({}, P .. "stop")
            if m.lost then
                err(string.format("J%s's bearing came off (popped / disassembled) at %.2f deg.%s",
                    tostring(m.joint), tonumber(m.angle) or 0, wasOn and " Master power off." or ""))
            else
                err(string.format("J%s moved %.2f deg while held - its clutch isn't getting redstone.%s",
                    tostring(m.joint), tonumber(m.drift) or 0, wasOn and " Master power off." or ""))
            end
        end
    end
end

-- Commands over the radio from the drone station (drone-v1): cl6_cmd {line, seq}
-- runs like a typed command (every check applies) and answers cl6_status
-- {seq, ok, msg}, then {seq, done, ok, msg} when it ends. "stop" stops the running
-- task (as Q would); "release" while `dock ... keep` holds is answered by cdock.
-- m.drone (optional) = the drone's computer id, for `dock drone` without drone.id.
local function netWatch()
    while true do
        local id, m = rednet.receive(P .. "cmd", 1)
        if id and type(m) == "table" and type(m.line) == "string" then
            local line = m.line
            local cmd = line:match("^%s*(%S+)")
            LOG("NCMD from %d: %s", id, line)
            if type(m.drone) == "number" then cdock.TARGETS.drone = m.drone end
            local function reply(ok, msg)
                rednet.send(id, {seq = m.seq, ok = ok, msg = msg, busy = busy}, P .. "status")
            end
            if cdock.holding and (cmd == "stop" or cmd == "release") then
                -- a kept dock is running: cdock's keepHold hears this message itself and answers
            elseif cmd == "stop" then os.queueEvent("key", keys.q) reply(true, "stopping")
            elseif busy then reply(false, "busy")
            else
                reply(true, "running")
                busy = true
                cdock.result = nil
                if cmd ~= "help" then ui.clear() ui.task("(station) " .. line) end
                local ok2, r = pcall(runCommand, line, true)
                busy = false
                if not ok2 then
                    powerOff()
                    err("Station command failed: " .. tostring(r) .. " - master power off")
                    LOG("NERR %s", tostring(r))
                end
                if cmd ~= "help" then ui.idle() end
                rednet.send(id, {seq = m.seq, done = true, ok = ok2, msg = ok2 and (cdock.result or "done") or tostring(r)}, P .. "status")
            end
        end
    end
end

-- Once a second: cl6_status {busy, holding, powered} so the station can follow
-- (its own coroutine: netWatch is blocked while it runs a station command).
local function statusBeat()
    while true do
        local h = cdock.holding or cdock.kept
        rednet.broadcast({beat = true, busy = busy, holding = h and h.id, powered = powered}, P .. "status")
        sleep(1)
    end
end

-- dr_restart from the drone / station: restart clarm too (not in the middle of a command,
-- nor in the first seconds after starting: no echoes). After a restart: take back what it
-- held and the master power.
local function restartWatch()
    while not restartReq do
        local from, m = rednet.receive("dr_restart", 0.5)
        if cdock.restartReq and not busy then
            softRestart(cdock.restartReq.by)          -- keep-hold let go of the controls for it
        elseif from and from ~= os.getComputerID() and type(m) == "table" and os.clock() - START_T > 10 then
            if cdock.holding or cdock.restartReq then
                -- keep-hold (dock ... keep) sees it too: it ends the dock, then restarts (above)
            elseif busy then
                LOG("RESTART refused (busy) from %s %s", tostring(m.by), tostring(from))
                warn("restart asked by " .. tostring(m.by) .. " - refused, busy")
            else softRestart(tostring(m.by) .. " " .. tostring(from)) end
        end
    end
end

local function reheldWatch()
    if fs.exists(REHELD) then
        local f = fs.open(REHELD, "r")
        local t = textutils.unserialise(f.readAll() or "") or {}
        f.close()
        fs.delete(REHELD)
        if t.powered then
            sleep(1)
            if powerOn() then good("Master power back on (it was on before the restart)") end
        end
        if t.id then
            -- the drone reboots too: give it up to 30 s to send telemetry again
            local deadline, ok, why = os.clock() + 30
            repeat
                if not busy and not (cdock.holding or cdock.kept) then ok, why = cdock.adopt(tostring(t.id)) end
                if cdock.holding or cdock.kept then ok = true break end
                sleep(1)
            until os.clock() > deadline
            if ok then good("Holding " .. tostring(t.id) .. " again after the restart")
            else warn("after the restart: " .. tostring(why or "busy") .. " - type  held drone") end
            LOG("RESTART reheld %s: %s", tostring(t.id), ok and "ok" or tostring(why))
        end
    end
    while true do sleep(3600) end
end

local ok, fatal = pcall(parallel.waitForAny, repl, leakWatch, remoteWatch, netWatch, statusBeat, ui.ticker,
    restartWatch, reheldWatch)
powerOff()
ui.shutdown()
_G.print("clarm stopped - master power OFF")
if not ok then LOG("FATAL %s", tostring(fatal)) error(fatal, 0) end
LOG("EXIT clarm")
if restartReq then return shell.run(shell.getRunningProgram()) end

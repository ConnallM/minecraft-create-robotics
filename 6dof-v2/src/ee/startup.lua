-- Clutch-arm end effector (computer 90).
--  * Position reference: answers cl6_locate with an averaged GPS fix.
--  * Ferry terminal: while the master runs `ferry`, stand on this computer,
--    right-click it and type a station's name - the arm carries you there.
--  * Docking connector (optional, for `dock`): a docking_connector touching one
--    of this computer's sides. The master asks which side (cl6_dockinfo) and
--    arms it (cl6_dock) - this computer powers that side to extend it.
-- Talks cl6_* only, so the old arm (ik6_*) is untouched.
if _G.__CL6_STARTUP_RAN then return end
_G.__CL6_STARTUP_RAN = true

local P       = "cl6_"
local SAMPLES = 5

local function log(fmt, ...)
    local ok, line = pcall(string.format, fmt, ...)
    if not ok then line = fmt end
    pcall(function()
        if fs.exists("log.txt") and fs.getSize("log.txt") > 200 * 1024 then
            if fs.exists("log.old") then fs.delete("log.old") end
            fs.move("log.txt", "log.old")
        end
        local h = fs.open("log.txt", "a")
        h.writeLine(string.format("%d E ", os.epoch("utc")) .. line)
        h.close()
    end)
end
log("START")

-- No wireless/ender modem = deaf to the master. Say so (screen + log) and keep
-- looking, instead of stopping silently.
local modem
while true do
    modem = peripheral.find("modem", function(_, m) return m.isWireless() end)
    if modem then break end
    print("No wireless/ender modem on this computer - the arm can't reach me. Checking again in 5s...")
    log("NO MODEM (sides: %s)", table.concat(peripheral.getNames(), ","))
    sleep(5)
end
rednet.open(peripheral.getName(modem))

-- Average several fixes and report the spread, so a noisy fix is visible
-- instead of being mistaken for arm error.
local function locate()
    local xs, ys, zs = {}, {}, {}
    for _ = 1, SAMPLES do
        local x, y, z = gps.locate(2)
        if x then xs[#xs + 1], ys[#ys + 1], zs[#zs + 1] = x, y, z end
        sleep(0.05)
    end
    local n = #xs
    if n == 0 then return nil end
    local function mean(t) local s = 0 for _, v in ipairs(t) do s = s + v end return s / n end
    local mx, my, mz = mean(xs), mean(ys), mean(zs)
    local spread = 0
    for i = 1, n do
        local d = math.sqrt((xs[i] - mx)^2 + (ys[i] - my)^2 + (zs[i] - mz)^2)
        if d > spread then spread = d end
    end
    return mx, my, mz, spread, n
end

-- ---------- docking connector ----------
local SIDES = {"front", "back", "left", "right", "top", "bottom"}
local dockSide
for _, s in ipairs(SIDES) do
    if peripheral.getType(s) == "docking_connector" then dockSide = s break end
end
local dock = dockSide and peripheral.wrap(dockSide)
if dockSide then rs.setOutput(dockSide, false) end
local dockArmed = false
local dockPowered = false
local connName = nil
local lastStreamMsg = -100
local datalog = dofile("datalog.lua")
local dataW = nil
local function dataNote(t) if dataW then dataW.note(t) end end

-- Name this sublevel with an adjacent Nameplate (if any) so the ship's
-- connector can report a dock with us: getConnectedName() returns the PARTNER
-- sublevel's name, and "" for an unnamed one (same as "not docked").
local plateName
pcall(function()
    local plate = peripheral.find("name_plate")
    if plate then
        local cur = plate.getName()
        if not cur or cur == "" then plate.setName("clarm-tool") cur = plate.getName() end
        plateName = cur
    end
end)

-- No nameplate? Name the sublevel directly (cc_sable) - same effect.
if not plateName then
    pcall(function()
        if sublevel then
            if (sublevel.getName() or "") == "" then sublevel.setName("clarm-tool") end
            plateName = sublevel.getName()
        end
    end)
end
log("BOOT dock=%s name=%s", tostring(dockSide), tostring(plateName))
rednet.broadcast({joint = 0}, P .. "ready")

local function mainEE()
    while true do
        local _, msg, proto = rednet.receive()
        if proto == P .. "reboot" and (type(msg) ~= "table" or not msg.joint or msg.joint == 0) then
            log("REBOOT") os.reboot()
        elseif proto == P .. "sync" then
            rednet.broadcast({joint = 0}, P .. "ready")
        elseif proto == P .. "dockinfo" then
            rednet.broadcast({side = dockSide, name = plateName}, P .. "dockinfo_r")
        elseif proto == P .. "dock" and type(msg) == "table" then
            dockArmed = msg.state == "arm" and dockSide ~= nil
            dockPowered = dockArmed
            if dockSide then rs.setOutput(dockSide, dockArmed) end
            log("DOCK %s side=%s (for %s)", tostring(msg.state), tostring(dockSide), tostring(msg.id))
            dataNote(string.format("DOCK %s for %s", tostring(msg.state), tostring(msg.id)))
        elseif proto == P .. "sp" or proto == P .. "stream" then
            lastStreamMsg = os.clock()      -- the master is docking: record data
        elseif proto == P .. "locate" and type(msg) == "table" and msg.request then
            local x, y, z, spread, n = locate()
            if x then
                log("LOC x=%.3f y=%.3f z=%.3f spread=%.3f n=%d", x, y, z, spread, n)
                rednet.broadcast({joint = 0, x = x, y = y, z = z, spread = spread, n = n}, P .. "locate")
            else
                log("LOC fail")
                rednet.broadcast({joint = 0, fail = true}, P .. "locate")
            end
        end
    end
end

-- ---------- ferry terminal ----------
local COLOURS = {
    white = colors.white, orange = colors.orange, magenta = colors.magenta, light_blue = colors.lightBlue,
    yellow = colors.yellow, lime = colors.lime, pink = colors.pink, gray = colors.gray, light_gray = colors.lightGray,
    cyan = colors.cyan, purple = colors.purple, blue = colors.blue, brown = colors.brown, green = colors.green,
    red = colors.red, black = colors.black,
}
local native = term.current()
local W, H = native.getSize()
local screen = window.create(native, 1, 1, W, H - 1)
local input = window.create(native, 1, H, W, 1)
local ferry = {on = false, at = nil, stations = {}, status = "off", dest = nil, eta = nil}

local function centre(win, y, text, col, bg)
    win.setCursorPos(1, y)
    win.setBackgroundColor(bg or colors.black)
    win.clearLine()
    win.setCursorPos(math.max(1, math.floor((W - #text) / 2) + 1), y)
    win.setTextColor(col or colors.white)
    win.write(text)
end

local function draw()
    screen.setBackgroundColor(colors.black)
    screen.clear()
    centre(screen, 1, "FERRY", colors.white, colors.blue)
    if not ferry.on then
        centre(screen, 4, "Ferry mode is off.", colors.lightGray)
        centre(screen, 6, "On the master terminal type:  ferry", colors.lightGray)
        input.restoreCursor()
        return
    end
    local here = ferry.at or "?"
    centre(screen, 3, "You are at", colors.lightGray)
    centre(screen, 4, here:upper(), COLOURS[here] or colors.white)
    centre(screen, 7, "Stations:", colors.lightGray)
    -- station names in their own colours, wrapped across lines; [this one] = where you are
    local rows, width = {{}}, 0
    for _, s in ipairs(ferry.stations) do
        local w = #s.name + 3
        if width + w > W - 4 then rows[#rows + 1] = {} width = 0 end
        table.insert(rows[#rows], s)
        width = width + w
    end
    local y = 9
    for _, row in ipairs(rows) do
        local total = 0
        for _, s in ipairs(row) do total = total + #s.name + 3 end
        screen.setCursorPos(math.max(1, math.floor((W - total) / 2) + 1), y)
        for _, s in ipairs(row) do
            screen.setTextColor(COLOURS[s.colour] or colors.white)
            screen.write((s.name == ferry.at) and ("[" .. s.name .. "]") or (" " .. s.name .. " "))
            screen.write(" ")
        end
        y = y + 1
    end
    local st, col, msg = ferry.status, colors.white, nil
    if st == "ready" or st == "arrived" then
        msg, col = (st == "arrived" and ("Arrived at " .. here:upper() .. ". ") or "") .. "Type a station, press Enter.", colors.lime
    elseif st == "going" then
        msg, col = string.format("Going to %s - hold on! (~%ds)", tostring(ferry.dest):upper(), math.ceil(ferry.eta or 0)), colors.yellow
    elseif st == "unknown" then
        msg, col = "No station called '" .. tostring(ferry.dest) .. "'.", colors.red
    elseif st == "here" then
        msg, col = "You're already at " .. here:upper() .. ".", colors.orange
    elseif st == "noroute" then
        msg, col = "No safe way to " .. tostring(ferry.dest):upper() .. " from here.", colors.red
    elseif st == "stopped" then
        msg, col = "STOPPED - stay where you are.", colors.red
    elseif st == "asking" then
        msg, col = "Asking the arm...", colors.lightGray
    else
        msg = tostring(st)
    end
    centre(screen, H - 3, msg, col)
    input.restoreCursor()
end

local function ferryListen()
    rednet.broadcast({hello = true}, P .. "ferry_go")      -- ask the master for the current state
    while true do
        local _, m = rednet.receive(P .. "ferry")
        if type(m) == "table" then
            if m.on == false then
                ferry.on = false
            else
                ferry.on = true
                ferry.at = m.at or ferry.at
                ferry.stations = m.stations or ferry.stations
                ferry.status = m.status or ferry.status
                ferry.dest, ferry.eta = m.dest, m.eta
            end
            draw()
        end
    end
end

local function ferryInput()
    term.redirect(input)
    draw()
    while true do
        term.setCursorPos(1, 1)
        term.clearLine()
        term.setTextColor(colors.yellow)
        write("Go to > ")
        term.setTextColor(colors.white)
        local line = read()
        local want = (line or ""):lower():gsub("%s", "")
        if want ~= "" and ferry.on then
            ferry.status, ferry.dest = "asking", want
            log("FERRY ask %s", want)
            rednet.broadcast({dest = want}, P .. "ferry_go")
        end
        draw()
    end
end

-- While armed, report the moment our connector sees a partner.
-- Watch our connector the whole time it's powered: log every change (latched /
-- let go), report the first latch to the master.
local function dockWatch()
    local lastConn = nil
    while true do
        if dockPowered and dock then
            local ok, name = pcall(dock.getConnectedName)
            local now = ok and tostring(name) or "ERR"
            connName = now
            if now ~= lastConn then
                log("DOCK conn=%q", now)
                dataNote("CONN " .. now)
                lastConn = now
            end
            if dockArmed and ok and name and name ~= "" then
                rednet.broadcast({joint = 0, docked = true, name = name, side = "arm"}, P .. "docked")
                log("DOCKED name=%q", tostring(name))
                dockArmed = false            -- report once; power stays on until the master disarms
            end
        else
            lastConn, connName = nil, nil
        end
        sleep(0.1)
    end
end

-- Data: while docking is going on (setpoints arriving or the connector
-- powered), record this computer's TRUE pose from Sable 4x a second - ground
-- truth for the arm model (where the master thinks the tool is) and the docking
-- data. One file per session in data/ (datalog keeps the disk from filling).
local function dataLoop()
    while true do
        local active = dockPowered or (os.clock() - lastStreamMsg < 3)
        if active and not dataW then
            dataW = datalog.open("ee", {"t_ms", "px", "py", "pz", "qx", "qy", "qz", "qw", "powered", "conn"})
            log("DATA %s", dataW.path)
        elseif not active and dataW then
            dataW.close() dataW = nil
        end
        if dataW then
            local ok, pose = pcall(sublevel and sublevel.getLogicalPose or function() return nil end)
            if ok and type(pose) == "table" and type(pose.position) == "table" then
                local p, o = pose.position, pose.orientation or {}
                local qx, qy, qz, qw = 0, 0, 0, 1
                if type(o.a) == "number" and type(o.v) == "table" then qx, qy, qz, qw = o.v.x, o.v.y, o.v.z, o.a
                elseif type(o.w) == "number" then qx, qy, qz, qw = o.x, o.y, o.z, o.w end
                dataW.row(os.epoch("utc"), p.x, p.y, p.z, qx, qy, qz, qw, dockPowered, connName)
            else
                dataW.row(os.epoch("utc"), nil, nil, nil, nil, nil, nil, nil, dockPowered, connName)
            end
            sleep(0.25)
        else
            sleep(0.5)
        end
    end
end

-- Body telemetry for body 6 (the part J6 turns) runs alongside.
local tele = dofile("tele.lua")
-- if anything stops, log why and start over (a stopped EE is deaf to the master)
while true do
    local ok, e = pcall(parallel.waitForAny, mainEE, function() tele.loop(P, 6) end, ferryListen, ferryInput, dockWatch, dataLoop)
    log("CRASH %s", tostring(e))
    term.redirect(native)
    term.setBackgroundColor(colors.black)
    term.clear() term.setCursorPos(1, 1)
    print("End computer stopped: " .. tostring(e))
    print("Restarting in 5s...")
    sleep(5)
end

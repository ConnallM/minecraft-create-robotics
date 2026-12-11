-- ============================================================================
-- Airship docking beacon (computer 91) for the 6DOF V2 clutch arm: `dock ship`.
--
-- The ship has two docking connectors, one on its LEFT and one on its RIGHT
-- side. This computer's screen faces the ship's FRONT. Ten times a second it
-- broadcasts where both connectors are and which way they face (GPS + the
-- ship's live orientation from the cc_sable `sublevel` API); the arm picks
-- whichever is more convenient and asks for that one to be powered.
--
--   broadcasts cl6_track {id, name = "ship", conns = {{key = "left"|"right",
--                          x,y,z = connector block centre, dx,dy,dz = outward
--                          facing, ux,uy,uz = the ship's up (roll reference)}}}
--   listens    cl6_dock {state = "arm"|"disarm", id, conn = "left"|"right"}
--   broadcasts cl6_docked {id, docked = true, name, side = "ship", conn}
--
-- Setup (saved in ship.cfg; press Enter here any time to redo it):
--   * which way the ship's front points. Automatic with a Navigation Table
--     (holding a compass) placed on this computer's front face; otherwise it
--     asks once which way the front points right now.
--   * for each connector: where it is from this computer, and how it gets
--     redstone. A connector touching this computer's left/right side needs no
--     answers - that's detected (offset 1 block, powered from that side).
-- ============================================================================
local P, MY_ID = "cl6_", os.getComputerID()
local CFG = "ship.cfg"
local INTERVAL = 0.1
local SHIP_NAME = "ship"

local modem = peripheral.find("modem", function(_, m) return m.isWireless() end)
if not modem then error("No wireless/ender modem found") end
rednet.open(peripheral.getName(modem))

local function log(fmt, ...)
    local ok, line = pcall(string.format, fmt, ...)
    if not ok then line = fmt end
    pcall(function()
        if fs.exists("log.txt") and fs.getSize("log.txt") > 200 * 1024 then
            if fs.exists("log.old") then fs.delete("log.old") end
            fs.move("log.txt", "log.old")
        end
        local h = fs.open("log.txt", "a")
        h.writeLine(string.format("%d S ", os.epoch("utc")) .. line)
        h.close()
    end)
end

-- ---------- vectors / orientation ----------
local function dot(a, b) return a.x * b.x + a.y * b.y + a.z * b.z end
local function cross(a, b) return {x = a.y * b.z - a.z * b.y, y = a.z * b.x - a.x * b.z, z = a.x * b.y - a.y * b.x} end
local function scale(a, s) return {x = a.x * s, y = a.y * s, z = a.z * s} end
local function add(a, b) return {x = a.x + b.x, y = a.y + b.y, z = a.z + b.z} end
local function unit(a) local l = math.sqrt(dot(a, a)) if l < 1e-9 then return nil end return scale(a, 1 / l) end

local function qRotate(q, v)
    local x, y, z, w = q.x, q.y, q.z, q.w
    return {
        x = (1 - 2*(y*y + z*z))*v.x + 2*(x*y - z*w)*v.y + 2*(x*z + y*w)*v.z,
        y = 2*(x*y + z*w)*v.x + (1 - 2*(x*x + z*z))*v.y + 2*(y*z - x*w)*v.z,
        z = 2*(x*z - y*w)*v.x + 2*(y*z + x*w)*v.y + (1 - 2*(x*x + y*y))*v.z,
    }
end
local function qInv(q) return {x = -q.x, y = -q.y, z = -q.z, w = q.w} end
local function qRotateInv(q, v) return qRotate(qInv(q), v) end

-- The ship's orientation (identity = as built). Sable's quaternion comes as
-- {a = scalar, v = {x,y,z}}; older cc_sable builds use {x,y,z,w}.
local function shipQuat()
    if sublevel then
        local ok, pose = pcall(sublevel.getLogicalPose)
        if not (ok and type(pose) == "table" and pose.orientation) then ok, pose = pcall(sublevel.getLastPose) end
        if ok and type(pose) == "table" and type(pose.orientation) == "table" then
            local q = pose.orientation
            if type(q.a) == "number" and type(q.v) == "table" then return {x = q.v.x, y = q.v.y, z = q.v.z, w = q.a} end
            if type(q.w) == "number" then return q end
        end
    end
    return {x = 0, y = 0, z = 0, w = 1}
end

-- ---------- config ----------
local cfg
if fs.exists(CFG) then
    local h = fs.open(CFG, "r") cfg = textutils.unserialise(h.readAll() or "") h.close()
end
local function saveCfg() local h = fs.open(CFG, "w") h.write(textutils.serialise(cfg)) h.close() end

local COMPASS = {north = {x = 0, y = 0, z = -1}, south = {x = 0, y = 0, z = 1}, east = {x = 1, y = 0, z = 0}, west = {x = -1, y = 0, z = 0},
                 n = {x = 0, y = 0, z = -1}, s = {x = 0, y = 0, z = 1}, e = {x = 1, y = 0, z = 0}, w = {x = -1, y = 0, z = 0}}


-- ---------- heading from a Navigation Table ----------
-- The table (Create Simulated) reports getRelativeAngle(): the direction to its
-- compass target (a plain compass: world spawn), turned into the ship's
-- as-built frame and then into the table's own frame, as atan2(z, x). The
-- table's facing is the face it was placed against - on this computer's front
-- face, that IS the ship's forward. So for each way the table could face, the
-- angle it should read is predicted exactly from the live orientation and our
-- position; the facing whose prediction matches the readings is the forward.
-- (Formula from the mod: NavTableBlockEntity.updateCurrentAngle, MC
-- Direction.getRotation, read from the jars 2026-12-01.)
local SPAWN = {x = 0.5, y = 56.5, z = 0.5}      -- level.dat spawn 0 56 0, block centre
local FACINGS = {north = {x = 0, y = 0, z = -1}, south = {x = 0, y = 0, z = 1},
                 west = {x = -1, y = 0, z = 0}, east = {x = 1, y = 0, z = 0}}
local function mat(axis, a)
    local c, s = math.cos(a), math.sin(a)
    if axis == "x" then return {{1, 0, 0}, {0, c, -s}, {0, s, c}} end
    if axis == "z" then return {{c, -s, 0}, {s, c, 0}, {0, 0, 1}} end
end
local function mm(A, B)
    local R = {}
    for i = 1, 3 do R[i] = {} for j = 1, 3 do R[i][j] = A[i][1] * B[1][j] + A[i][2] * B[2][j] + A[i][3] * B[3][j] end end
    return R
end
local function mtv(A, v)    -- A transposed times v
    return {x = A[1][1] * v.x + A[2][1] * v.y + A[3][1] * v.z,
            y = A[1][2] * v.x + A[2][2] * v.y + A[3][2] * v.z,
            z = A[1][3] * v.x + A[2][3] * v.y + A[3][3] * v.z}
end
local h = math.pi / 2
local FACING_ROT = {                                  -- Direction.getRotation() (rotationXYZ = Rx*Ry*Rz)
    north = mm(mat("x", h), mat("z", math.pi)),
    south = mat("x", h),
    west  = mm(mat("x", h), mat("z", h)),
    east  = mm(mat("x", h), mat("z", -h)),
}
FACING_ROT.up = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}
FACING_ROT.down = mat("x", math.pi)
local function predictAngle(facing, q, px, py, pz)
    local v = unit({x = SPAWN.x - px, y = SPAWN.y - py, z = SPAWN.z - pz})
    if not v then return nil end
    v = qRotate(qInv(q), v)                           -- into the ship's as-built frame
    v = mtv(FACING_ROT[facing], v)                     -- into the table's frame
    if v.x * v.x + v.z * v.z < 0.04 then return nil end   -- target nearly along the table's axis: no angle
    return (math.deg(math.atan2(v.z, v.x)) + 360) % 360
end
local function angDiff(a, b) local d = (a - b) % 360 if d > 180 then d = 360 - d end return d end

local navStatus = "no navigation table"
local function findNav()
    for _, n in ipairs(peripheral.getNames()) do
        if peripheral.getType(n) == "navigation_table" then return peripheral.wrap(n), n end
    end
end

local function ask(prompt, default)
    write(prompt .. (default and (" [" .. default .. "]") or "") .. ": ")
    local a = read()
    if a == "" and default then a = default end
    return a
end

local function setup()
    term.clear() term.setCursorPos(1, 1)
    print("Ship docking setup (computer " .. MY_ID .. ")")
    local fL, uL = nil, {x = 0, y = 1, z = 0}
    if findNav() then
        print("Navigation table found - the ship's heading comes from it.")
    else
        print("Hold the ship roughly level.")
        local fw
        while not fw do
            fw = COMPASS[ask("Which way does the ship's FRONT point now? (n/s/e/w)"):lower():gsub("%s", "")]
        end
        local q = shipQuat()
        fL = qRotate(qInv(q), fw)
        -- the computer faces along a block axis of the ship as built: snap to it
        if math.abs(fL.x) >= math.abs(fL.z) then fL = {x = fL.x > 0 and 1 or -1, y = 0, z = 0}
        else fL = {x = 0, y = 0, z = fL.z > 0 and 1 or -1} end
    end
    cfg = {fwd = fL, up = uL, conns = {}}
    for _, key in ipairs({"left", "right"}) do
        local sign = key == "left" and -1 or 1
        local c = {key = key}
        if peripheral.getType(key) == "docking_connector" then
            print(key:upper() .. " connector touches this computer's " .. key .. " side: detected.")
            c.off = {r = sign, u = 0, f = 0}
            c.power = {side = key}
            c.periph = key
        else
            print(key:upper() .. " connector: blocks from this computer to it,")
            print(" as 'right up forward' (left/down/back = minus).")
            local nums
            repeat
                nums = {}
                for w in ask(" " .. key .. " connector at", (sign * 3) .. " 0 0"):gmatch("%-?[%d%.]+") do nums[#nums + 1] = tonumber(w) end
            until #nums == 3
            c.off = {r = nums[1], u = nums[2], f = nums[3]}
            local names = {}
            for _, n in ipairs(peripheral.getNames()) do
                if peripheral.getType(n) == "docking_connector" or peripheral.getType(n) == "redstone_relay" then names[#names + 1] = n end
            end
            if #names > 0 then print(" seen: " .. table.concat(names, ", ")) end
            local pw = ask(" how is it powered? a side of this computer, or '<relay> <side>'", key)
            local a, b = pw:match("^(%S+)%s+(%S+)$")
            c.power = a and {relay = a, side = b} or {side = pw}
            local pn = ask(" its peripheral name, if it's on the network (Enter = skip)", "")
            c.periph = pn ~= "" and pn or nil
        end
        cfg.conns[#cfg.conns + 1] = c
    end
    saveCfg()
    log("SETUP fwd=%s", fL and string.format("%.2f,%.2f,%.2f", fL.x, fL.y, fL.z) or "from nav table")
    print("Saved. Broadcasting.")
end

if not cfg then setup() end
if cfg.fwd then
    local f = cfg.fwd
    if math.abs(f.x) >= math.abs(f.z) then cfg.fwd = {x = f.x > 0 and 1 or -1, y = 0, z = 0}
    else cfg.fwd = {x = 0, y = 0, z = f.z > 0 and 1 or -1} end
    cfg.up = {x = 0, y = 1, z = 0}
end

-- The ship's NAME (its sublevel name, set with a Nameplate) is what the arm
-- saves a docked-dynamics profile under; an unnamed ship is recalibrated every
-- dock. So this computer no longer names the ship itself. (The dock is still
-- reported: our connector reads the ARM's name, which the end computer sets.)
local shipName = ""
local function readName()
    local ok, n = pcall(function() return sublevel and sublevel.getName() end)
    shipName = ok and type(n) == "string" and n or ""
end
readName()

-- ---------- connector power ----------
local function setPower(c, on)
    local p = c.power or {}
    if p.relay then
        local r = peripheral.wrap(p.relay)
        if r then pcall(r.setOutput, p.side, on) end
    elseif p.side then
        pcall(rs.setOutput, p.side, on)
    end
end
local armedKey = nil
-- Arming powers BOTH connectors. The arm docks to the one it chose, but if
-- our idea of the ship's front were reversed, the connector it is actually at
-- would be the other one - powering both means it engages either way (the
-- spare just extends into the air).
local function powerOnly(key)
    for _, c in ipairs(cfg.conns) do setPower(c, key ~= nil) end
    armedKey = key
end
powerOnly(nil)

-- ---------- ship-frame -> as-built (local) vectors ----------
local function localOf(c)
    local f, u = cfg.fwd, cfg.up
    local r = cross(f, u)                                       -- right = forward x up
    local off = add(add(scale(r, c.off.r), scale(u, c.off.u)), scale(f, c.off.f))
    local face = scale(r, c.key == "left" and -1 or 1)          -- faces outward from its side
    return off, face
end


-- ---------- fast position (every game tick) ----------
-- A GPS fix waits on the GPS hosts' replies, so a beacon that took one per
-- update only managed a few updates a second. Instead: GPS every couple of
-- seconds just pins down where this computer sits relative to the ship's own
-- position (cc_sable pose), and every tick the position comes from the pose:
--   here = pose.position + R * anchor
-- Off a ship (no sublevel) it falls back to plain GPS.
local FAST_INTERVAL = 0.05      -- s between broadcasts (one game tick)
-- These GPS hosts read GPS_OFF more than true (measured on the arm, 2026-11-30).
-- It is fixed in the WORLD, so it comes off before anchoring to the ship.
local GPS_OFF = {x = 0.969, y = 1.006, z = 0.026}
local ANCHOR_EVERY  = 2         -- s between GPS re-anchors
local anchorL, lastGps = nil, nil
-- ONE pose call gives both position and orientation: getLogicalPose is a
-- main-thread call (it waits for the next server tick), so every extra call
-- costs a tick - two calls plus a sleep held the beacon to ~7 updates/s.
local function shipPose()
    if not sublevel then return nil end
    local ok, pose = pcall(sublevel.getLogicalPose)
    if not (ok and type(pose) == "table" and type(pose.position) == "table") then return nil end
    local p, o = pose.position, pose.orientation
    local q = {x = 0, y = 0, z = 0, w = 1}
    if type(o) == "table" and type(o.a) == "number" and type(o.v) == "table" then q = {x = o.v.x, y = o.v.y, z = o.v.z, w = o.a}
    elseif type(o) == "table" and type(o.w) == "number" then q = o end
    return {x = p.x, y = p.y, z = p.z}, q
end

-- ---------- the ship's mass properties (for the arm's collision estimate) ----------
-- cc_sable gives mass, centre of mass and inertia tensor but not the blocks. The
-- arm turns these into the box with the same mass and inertia ("equivalent
-- box"), which is roughly the ship's size and orientation. Read every couple of
-- seconds (each call waits a tick) and sent with every update.
local hull = nil
local function readHull()
    if not sublevel then return end
    local ok, err = pcall(function()
        local m = sublevel.getMass()
        local com = sublevel.getCenterOfMass()
        local I = sublevel.getInertiaTensor()
        local pose = sublevel.getLogicalPose()
        if type(m) ~= "number" or type(com) ~= "table" or type(I) ~= "table" or type(pose) ~= "table" then return end
        local rp = pose.rotationPoint or com
        local o = pose.orientation or {}
        local q = (type(o.a) == "number" and type(o.v) == "table") and {x = o.v.x, y = o.v.y, z = o.v.z, w = o.a} or {x = 0, y = 0, z = 0, w = 1}
        -- centre of mass in the world: the pose maps local (plot) points about rotationPoint
        local d = qRotate(q, {x = com.x - rp.x, y = com.y - rp.y, z = com.z - rp.z})
        local p = pose.position
        -- the tensor comes as nested tables indexed 0..2 or 1..3
        local function row(r) return I[r] or I[r + 1] end
        local function cell(r, c) local t = I[r] and I[r] or I[r + 1] if not t then return 0 end return t[c] or t[c + 1] or 0 end
        local base = I[0] and 0 or 1
        local flat = {}
        for r = 0, 2 do for c = 0, 2 do
            local t = I[r + base]
            flat[#flat + 1] = t and (t[c + base] or 0) or 0
        end end
        hull = {mass = m, cx = p.x + d.x, cy = p.y + d.y, cz = p.z + d.z, I = flat,
                lcx = com.x, lcy = com.y, lcz = com.z, rpx = rp.x, rpy = rp.y, rpz = rp.z}
    end)
    if not ok then hull = nil end
end

local function anchorLoop()
    while true do
        local gx, gy, gz = gps.locate(2)
        if gx then
            gx, gy, gz = gx - GPS_OFF.x, gy - GPS_OFF.y, gz - GPS_OFF.z      -- true block corner
            lastGps = {x = gx, y = gy, z = gz, t = os.clock()}
            local p, q = shipPose()
            if p then
                local L = qRotateInv(q, {x = gx - p.x, y = gy - p.y, z = gz - p.z})
                if anchorL then   -- smooth: a fix taken while moving is a little off
                    L = {x = (anchorL.x + L.x) / 2, y = (anchorL.y + L.y) / 2, z = (anchorL.z + L.z) / 2}
                end
                anchorL = L
            end
        end
        readHull()
        sleep(anchorL and ANCHOR_EVERY or 0.2)
    end
end
-- this computer's world position and the ship's orientation, right now
local function whereNow()
    local p, q = shipPose()
    if p and anchorL then
        local o = qRotate(q, anchorL)
        return p.x + o.x, p.y + o.y, p.z + o.z, q
    end
    if lastGps and os.clock() - lastGps.t < 1 then return lastGps.x, lastGps.y, lastGps.z, shipQuat() end
    return nil
end


local navDecided = false
local lastNavLog
local navReady = false            -- set once the table has decided the forward
local function navLoop()
    local nav = findNav()
    if not nav then navReady = true return end        -- nothing to wait for
    local err, n = {north = 0, south = 0, west = 0, east = 0}, 0
    local flatErr = 0
    while true do
        local ok, a = pcall(nav.getRelativeAngle)
        local px, py, pz, q = whereNow()
        if ok and px and os.clock() - (lastNavLog or 0) >= 2 then
            lastNavLog = os.clock()
            local pr = {}
            for _, f in ipairs({"north", "south", "west", "east", "up", "down"}) do
                local v = predictAngle(f, q, px, py, pz)
                pr[#pr + 1] = string.format("%s=%s", f:sub(1, 1), v and string.format("%.0f", v) or "-")
            end
            log("NAVS a=%s q=%.4f,%.4f,%.4f,%.4f p=%.1f,%.1f,%.1f pred %s", tostring(a), q.x, q.y, q.z, q.w, px, py, pz, table.concat(pr, " "))
        end
        if ok and type(a) == "number" and px then
            if a == 0 then
                navStatus = "navigation table: put a compass in it"
            else
                local used = 0
                for f in pairs(FACINGS) do
                    local pa = predictAngle(f, q, px, py, pz)
                    if pa then err[f] = err[f] + angDiff(a, pa) used = used + 1 end
                end
                local pu = predictAngle("up", q, px, py, pz)
                if pu then flatErr = flatErr + angDiff(a, pu) end
                if used == 4 then n = n + 1 end
                if n >= 10 then
                    local best, second
                    for f, e in pairs(err) do
                        if not best or e < err[best] then second, best = best, f
                        elseif not second or e < err[second] then second = f end
                    end
                    local mb, ms = err[best] / n, err[second] / n
                    if mb < 8 and ms > 25 then
                        local fw = FACINGS[best]
                        if not (cfg.fwd and math.abs(cfg.fwd.x - fw.x) < 0.01 and math.abs(cfg.fwd.z - fw.z) < 0.01) then
                            cfg.fwd, cfg.up = fw, {x = 0, y = 1, z = 0}
                            saveCfg()
                            log("NAV forward=%s (as built) err=%.1f next=%.1f", best, mb, ms)
                        end
                        navStatus = string.format("heading from the nav table: front = as-built %s (%.0f deg fit)", best, mb)
                        navDecided = true
                    elseif not navDecided and flatErr / n < 5 then
                        navStatus = "nav table is lying FLAT: fix it to this computer's front face"
                        log("NAV flat (fits facing up %.1f deg) - it can't tell the heading", flatErr / n)
                    elseif not navDecided then
                        navStatus = string.format("nav table: no clear fit yet (%.0f / %.0f deg)", mb, ms)
                        log("NAV unclear best=%s %.1f second=%s %.1f", best, mb, second, ms)
                    end
                    navReady = true
                    err, n, flatErr = {north = 0, south = 0, west = 0, east = 0}, 0, 0   -- keep checking
                end
            end
        end
        sleep(0.5)
    end
end

-- GPS gives a computer's block LOWER CORNER (CC uses the corner of the block a
-- modem is attached to); whereNow() has already taken GPS_OFF off. The V2 arm
-- works in true world coordinates, so its messages use the block CENTRE.
local function trueCentre(gx, gy, gz, q)
    local h = qRotate(q, {x = 0.5, y = 0.5, z = 0.5})
    return gx + h.x, gy + h.y, gz + h.z
end
local status = "starting"
local state = nil          -- latest pose, for the data file
local sent, rate, rateT = 0, 0, os.clock()
local function tracker()
    while true do
        local loopT0 = os.epoch("utc")
        local gx, gy, gz, q = whereNow()
        if gx and not cfg.fwd then
            status = "working out the heading from the navigation table..."
            gx = nil
        end
        if gx then
            gx, gy, gz = trueCentre(gx, gy, gz, q)
            local up = qRotate(q, cfg.up)
            local conns = {}
            for _, c in ipairs(cfg.conns) do
                local off, face = localOf(c)
                local o, d = qRotate(q, off), unit(qRotate(q, face))
                conns[#conns + 1] = {key = c.key, x = gx + o.x, y = gy + o.y, z = gz + o.z,
                    dx = d.x, dy = d.y, dz = d.z, ux = up.x, uy = up.y, uz = up.z}
            end
            local fw = qRotate(q, cfg.fwd)
            local rt = cross(fw, up)
            local yaw = (math.deg(math.atan2(fw.x, -fw.z)) + 360) % 360          -- compass: 0 north, 90 east
            local pitch = math.deg(math.asin(math.max(-1, math.min(1, fw.y))))    -- nose up +
            local roll = math.deg(math.atan2(-rt.y, up.y))                       -- right side down +
            local m = {id = MY_ID, name = "ship", shipName = shipName, conns = conns, ts = os.epoch("utc"),
                       qx = q.x, qy = q.y, qz = q.z, qw = q.w, yaw = yaw, pitch = pitch, roll = roll, hull = hull}
            state = {t = m.ts, x = gx, y = gy, z = gz, q = q, yaw = yaw, pitch = pitch, roll = roll}
            for k, v in pairs(conns[1]) do if k ~= "key" then m[k] = v end end   -- old single-connector fields
            rednet.broadcast(m, P .. "track")
            sent = sent + 1
            if os.clock() - rateT >= 1 then rate, sent, rateT = sent / (os.clock() - rateT), 0, os.clock() end
            status = string.format("at %.0f %.0f %.0f  %.0f/s%s  armed: %s", gx, gy, gz, rate,
                anchorL and "" or " (GPS only)", armedKey or "-")
        else
            status = "waiting for a GPS fix"
        end
        -- the pose call already waited for a tick; only sleep if it didn't (no sublevel)
        if os.epoch("utc") - loopT0 < 40 then sleep(FAST_INTERVAL) end
    end
end

local function messages()
    while true do
        local _, msg, proto = rednet.receive(P .. "dock")
        if type(msg) == "table" and (msg.id == nil or msg.id == MY_ID) then
            if msg.state == "arm" and msg.id == MY_ID then
                powerOnly(msg.conn or cfg.conns[1].key)
                log("ARM %s (both powered)", tostring(armedKey))
            elseif msg.state == "disarm" then
                powerOnly(nil)
                log("DISARM")
            end
        end
    end
end

local function dockWatch()
    local reported = false
    while true do
        if armedKey then
            for _, c in ipairs(cfg.conns) do
                if c.periph then
                    local p = peripheral.wrap(c.periph)
                    local ok, name = pcall(function() return p.getConnectedName() end)
                    if ok and name and name ~= "" and not reported then
                        reported = true
                        rednet.broadcast({id = MY_ID, docked = true, name = name, side = "ship", conn = c.key}, P .. "docked")
                        log("DOCKED %s to %q (arm chose %s)", c.key, tostring(name), tostring(armedKey))
                        if c.key ~= armedKey and cfg.fwd then
                            -- the arm went for the other side: our front is reversed - turn it round
                            cfg.fwd = {x = -cfg.fwd.x, y = -cfg.fwd.y, z = -cfg.fwd.z}
                            saveCfg()
                            log("FLIP front reversed (latched %s, arm chose %s)", c.key, tostring(armedKey))
                        end
                    end
                end
            end
        else
            reported = false
        end
        sleep(0.1)
    end
end


-- ---------- data (one file per docking session, data/) ----------
local datalog = dofile("datalog.lua")
local lastStreamMsg = -100
local function streamWatch()
    while true do
        local _, _, proto = rednet.receive()
        if proto == P .. "sp" or proto == P .. "stream" then lastStreamMsg = os.clock() end
    end
end
local function dataLoop()
    local w, prev
    local gimbal = peripheral.find and peripheral.find("gimbal_sensor")
    while true do
        local active = armedKey ~= nil or os.clock() - lastStreamMsg < 3
        if active and not w then
            readName()
            w = datalog.open("ship", {"t_ms", "x", "y", "z", "qx", "qy", "qz", "qw", "yaw", "pitch", "roll",
                "vx", "vy", "vz", "armed", "left_conn", "right_conn", "nav_angle", "gimbal_x", "gimbal_z", "ship_name"})
            log("DATA %s", w.path)
            prev = nil
        elseif not active and w then
            w.close() w = nil
        end
        if w and state then
            local st = state
            local vx, vy, vz
            if prev and st.t > prev.t then
                local dt = (st.t - prev.t) / 1000
                vx, vy, vz = (st.x - prev.x) / dt, (st.y - prev.y) / dt, (st.z - prev.z) / dt
            end
            prev = st
            local cn = {}
            for _, c in ipairs(cfg.conns) do
                if c.periph then
                    local ok, nm = pcall(function() return peripheral.wrap(c.periph).getConnectedName() end)
                    cn[c.key] = ok and tostring(nm) or "ERR"
                end
            end
            local nav = findNav()
            local na = nav and select(2, pcall(nav.getRelativeAngle)) or nil
            local gx, gz
            if gimbal then
                local ok, a = pcall(gimbal.getAngles)
                if ok and type(a) == "table" then gx, gz = a[1], a[2] end
            end
            w.row(st.t, st.x, st.y, st.z, st.q.x, st.q.y, st.q.z, st.q.w, st.yaw, st.pitch, st.roll,
                vx, vy, vz, armedKey, cn.left, cn.right, type(na) == "number" and na or nil, gx, gz, shipName)
            sleep(0.25)
        else
            sleep(0.5)
        end
    end
end

local inSetup = false
local function screen()
    while true do
        while inSetup do sleep(0.5) end
        term.clear() term.setCursorPos(1, 1)
        print("Ship docking beacon " .. MY_ID .. "  (arm: dock ship)")
        print(status)
        print(navStatus)
        print(shipName ~= "" and ("ship name: " .. shipName .. " (dock profile saved under it)") or "ship unnamed: the arm recalibrates every dock")
        for _, c in ipairs(cfg.conns) do
            print(string.format(" %-5s connector: %+g right %+g up %+g fwd%s", c.key, c.off.r, c.off.u, c.off.f,
                c.key == armedKey and "  POWERED" or ""))
        end
        write("Enter = redo setup ")
        sleep(1)
    end
end

local function input()
    while true do
        read()
        inSetup = true
        powerOnly(nil)
        setup()
        inSetup = false
    end
end

log("BOOT conns=%d", #cfg.conns)
parallel.waitForAny(tracker, anchorLoop, navLoop, messages, dockWatch, streamWatch, dataLoop, function() parallel.waitForAny(screen, input) end)

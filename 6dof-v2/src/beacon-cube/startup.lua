-- ============================================================================
-- Ship-side docking beacon for the 6DOF arm.
--
-- The 3DOF arm's docking ship needed a whole aiming rig -- a turret brain, a
-- 2-axis gimbal (yaw + pitch bearings) and two GPS reference computers to
-- derive the ship's heading -- because that arm could only PLACE its
-- connector, not aim it; the ship had to do the aiming. The 6DOF arm aims its
-- own tool, so the ship side collapses to: ONE computer + ONE docking
-- connector bolted anywhere on the ship, facing any fixed direction.
--
--   broadcasts ik6_track  @10Hz: {id, x,y,z = connector BLOCK CENTER (world),
--                                 dx,dy,dz = outward face normal (world unit)}
--   listens    ik6_dock   {state="arm"|"disarm"} -> connector redstone power
--   broadcasts ik6_docked {id, docked=true, name, side="ship"} once engaged
--   listens    ik6_reboot -> reboot (the arm master reboots the fleet at boot)
--
-- The 6DOF V2 (clutch) arm uses the same messages with the cl6_ prefix:
-- cl6_track is broadcast alongside ik6_track, cl6_dock is obeyed like
-- ik6_dock, and docks are reported on both ik6_docked and cl6_docked.
--
-- Connector position = this computer's GPS + CONNECTOR_OFFSET rotated by the
-- ship's CURRENT orientation; facing = CONNECTOR_FACING rotated likewise.
-- Orientation comes from the cc_sable `sublevel` API quaternion, which is
-- identity in the ship's AS-BUILT orientation -- so measure both constants in
-- the ship's build frame (count blocks from this computer to the connector
-- face the way the ship was assembled). Without the API (computer not on a
-- sublevel) it falls back to identity: fine for a bench test or a structure
-- that never rotates, and position tracking still works either way.
-- ============================================================================

-- Outward normal of the connector's working face, in the ship's AS-BUILT
-- frame. THIS is what the arm aligns to -- if the arm approaches from the
-- wrong side, this vector is wrong. After the ship has been flown or moved
-- with the physics staff nobody remembers the as-built axes, so DON'T guess:
-- press Enter in this terminal and follow the calibration prompt (hold the
-- ship so the connector points straight down, Enter again) -- the current
-- orientation quaternion is inverted to recover this vector exactly, and it
-- persists in dock_cal.dat. The value below is only the pre-calibration
-- default.
local CONNECTOR_FACING = {x = 0, y = -1, z = 0}

-- This computer -> the connector BLOCK CENTER, as-built frame. nil =
-- OFFSET_BLOCKS blocks along CONNECTOR_FACING (the usual mounting: connector
-- bolted to the computer, pointing away from it -- e.g. on the computer's back).
local OFFSET_BLOCKS    = 2
local CONNECTOR_OFFSET = nil
local CONJUGATE        = false  -- flip if the in-game aim comes out mirrored
                                -- (Sable's quaternion sense is unverified)
local DOCK_SIDE        = "back" -- redstone OUTPUT powering the docking connector
local INTERVAL         = 0.1    -- ik6_track broadcast cadence
local DOCK_POLL        = 0.1    -- connector engagement poll while armed
-- Name given to this ship's sublevel via an adjacent Nameplate block. The arm's
-- connector reads it through getConnectedName() to CONFIRM a dock; an unnamed
-- sublevel reads back as "" and is indistinguishable from "not docked".
local SHIP_NAME        = "dock-ship"
local CAL_FILE         = "dock_cal.dat"

-- Calibrated facing (from a previous Enter-Enter calibration) beats the
-- configured default.
if fs.exists(CAL_FILE) then
    local h = fs.open(CAL_FILE, "r")
    local saved = textutils.unserialise(h.readAll() or "")
    h.close()
    if type(saved) == "table" and saved.x then
        CONNECTOR_FACING = saved
        CONNECTOR_OFFSET = nil   -- re-derive from the calibrated facing
    end
end
CONNECTOR_OFFSET = CONNECTOR_OFFSET or
    {x = CONNECTOR_FACING.x * OFFSET_BLOCKS,
     y = CONNECTOR_FACING.y * OFFSET_BLOCKS,
     z = CONNECTOR_FACING.z * OFFSET_BLOCKS}

-- ============================================================================
-- Peripherals
-- ============================================================================

local function openModem()
    for _, side in ipairs({"top","bottom","left","right","front","back"}) do
        if peripheral.getType(side) == "modem" then rednet.open(side); return true end
    end
    return false
end
if not openModem() then error("No wireless modem found") end

local function findDock()
    for _, side in ipairs({"top","bottom","left","right","front","back"}) do
        if peripheral.getType(side) == "docking_connector" then return peripheral.wrap(side) end
    end
    for _, name in ipairs(peripheral.getNames()) do
        if peripheral.getType(name) == "docking_connector" then return peripheral.wrap(name) end
    end
    return nil
end
local dock = findDock()
if not dock then error("No docking_connector peripheral found (adjacent or via wired modem)") end

local MY_ID = os.getComputerID()
rs.setOutput(DOCK_SIDE, false)

-- ============================================================================
-- Orientation
-- ============================================================================

-- Rotate v by quaternion q ({x,y,z,w}), i.e. the standard q*v*q^-1 matrix.
local function qRotate(q, v)
    local x, y, z, w = q.x, q.y, q.z, q.w
    if CONJUGATE then x, y, z = -x, -y, -z end
    return {
        x = (1 - 2*(y*y + z*z))*v.x + 2*(x*y - z*w)*v.y + 2*(x*z + y*w)*v.z,
        y = 2*(x*y + z*w)*v.x + (1 - 2*(x*x + z*z))*v.y + 2*(y*z - x*w)*v.z,
        z = 2*(x*z - y*w)*v.x + 2*(y*z + x*w)*v.y + (1 - 2*(x*x + y*y))*v.z,
    }
end

-- ---- logging (same format as the arm computers: epoch M EVENT k=v) ----
local LOG_MAX = 200 * 1024
local function log(fmt, ...)
    local ok, line = pcall(string.format, fmt, ...)
    if not ok then line = fmt end
    pcall(function()
        if fs.exists("log.txt") and fs.getSize("log.txt") > LOG_MAX then
            if fs.exists("log.old") then fs.delete("log.old") end
            fs.move("log.txt", "log.old")
        end
        local h = fs.open("log.txt", "a")
        h.writeLine(string.format("%d B ", os.epoch("utc")) .. line)
        h.close()
    end)
end

local IDENTITY = {x = 0, y = 0, z = 0, w = 1}
local warnedNoSub, dumpedPose = false, false

-- One-time raw dump of whatever the sublevel API really returns, to screen
-- and /pose_dump.txt -- the shape of Sable's pose table is not documented.
local function dumpPose(pose, why)
    if dumpedPose then return end
    dumpedPose = true
    local s = "unserialisable"
    pcall(function() s = textutils.serialise(pose) end)
    print("[Beacon] " .. why .. "; raw pose:")
    print(s)
    pcall(function()
        local f = fs.open("pose_dump.txt", "w")
        f.write(why .. "\n" .. s .. "\n")
        f.close()
    end)
end

local function shipQuat()
    if sublevel then
        local ok, pose = pcall(sublevel.getLogicalPose)
        if not (ok and type(pose) == "table" and pose.orientation) then
            ok, pose = pcall(sublevel.getLastPose)
        end
        if ok and type(pose) == "table" then
            local q = pose.orientation
            if type(q) == "table" then
                -- Sable serializes its quaternion as {a = scalar, v = {x,y,z}}
                -- (measured in-game 2026-07-18); older cc_sable builds use
                -- plain JOML {x,y,z,w}. Accept both.
                if type(q.a) == "number" and type(q.v) == "table"
                   and type(q.v.x) == "number" then
                    return {x = q.v.x, y = q.v.y, z = q.v.z, w = q.a}
                end
                if type(q.x) == "number" and type(q.y) == "number"
                   and type(q.z) == "number" and type(q.w) == "number" then
                    return q
                end
            end
            -- API answered in yet another shape: dump it once for diagnosis
            -- and keep tracking with as-built orientation.
            dumpPose(pose, "orientation not {a,v} or {x,y,z,w}")
        end
    end
    if not warnedNoSub then
        warnedNoSub = true
        print("[Beacon] No usable sublevel orientation; assuming as-built.")
    end
    return IDENTITY
end

-- Rotate by the INVERSE of q. Conjugating the argument stays correct whether
-- or not the global CONJUGATE flag is set (double conjugation cancels).
local function qConj(q) return {x = -q.x, y = -q.y, z = -q.z, w = q.w} end
local function qRotateInv(q, v) return qRotate(qConj(q), v) end

-- ============================================================================
-- State + status line
-- ============================================================================

local armed   = false  -- master wants to dock
local latched = false  -- connector engaged; hold power until disarm
local lastPos, lastDir -- last broadcast face pos / normal (for the status bar)

local native = term.current()
local termW, termH = term.getSize()
local logWin = window.create(native, 1, 2, termW, termH - 1)
term.redirect(logWin)

local function updateDockRedstone()
    rs.setOutput(DOCK_SIDE, armed or latched)
end

local function refreshStatus()
    native.setCursorPos(1, 1)
    native.clearLine()
    local p = lastPos and string.format("%.0f,%.0f,%.0f", lastPos.x, lastPos.y, lastPos.z) or "?"
    local d = lastDir and string.format("%.1f,%.1f,%.1f", lastDir.x, lastDir.y, lastDir.z) or "?"
    native.write(string.format("[Beacon %d] p=%s n=%s arm=%s lat=%s",
        MY_ID, p, d, armed and "Y" or "N", latched and "Y" or "N"))
end

-- ============================================================================
-- Coroutines
-- ============================================================================

-- Once a second, log BOTH pose sources raw. Sable's getLogicalPose showed a
-- near-identity quaternion on a ship that had been staff-moved around --
-- unclear whether it tracks attitude at all or only getLastPose does. This
-- log answers that: rotate the ship, read which quaternion moves.
local lastQLog = 0
local function logQuats(gx, gy, gz)
    if os.clock() - lastQLog < 1 then return end
    lastQLog = os.clock()
    local parts = {string.format("gps=%.1f,%.1f,%.1f dir=%.2f,%.2f,%.2f",
        gx, gy, gz, lastDir and lastDir.x or 0, lastDir and lastDir.y or 0, lastDir and lastDir.z or 0)}
    for name, fn in pairs({logi = "getLogicalPose", last = "getLastPose"}) do
        local s = "n/a"
        if sublevel then
            local ok, pose = pcall(sublevel[fn])
            if ok and type(pose) == "table" and type(pose.orientation) == "table" then
                local q = pose.orientation
                if q.a then s = string.format("a=%.3f v=%.3f,%.3f,%.3f", q.a, q.v.x, q.v.y, q.v.z)
                elseif q.w then s = string.format("w=%.3f x=%.3f,%.3f,%.3f", q.w, q.x, q.y, q.z) end
            elseif not ok then
                s = "err"
            end
        end
        parts[#parts+1] = name .. "[" .. s .. "]"
    end
    log("QUATS %s", table.concat(parts, " "))
end

-- The connector's roll reference ("12 o'clock") in the AS-BUILT frame: the
-- ship's own up axis with any component along the facing removed, so it is
-- perpendicular to the facing by construction. Falls back to as-built +Z when
-- the connector points straight up or down (where up is useless as a
-- reference). Derived, never calibrated -- rotated by the live quaternion it
-- gives the arm the ship's roll about the dock axis, and any constant offset
-- between it and the EE connector's own reference lives in the arm's
-- M.DOCK_ROLL_OFF.
local function rollRefLocal()
    local f = CONNECTOR_FACING
    local function perp(v)
        local d = v.x*f.x + v.y*f.y + v.z*f.z
        local r = {x = v.x - d*f.x, y = v.y - d*f.y, z = v.z - d*f.z}
        local l = math.sqrt(r.x^2 + r.y^2 + r.z^2)
        if l < 0.1 then return nil end
        return {x = r.x/l, y = r.y/l, z = r.z/l}
    end
    return perp({x = 0, y = 1, z = 0}) or perp({x = 0, y = 0, z = 1})
       or {x = 1, y = 0, z = 0}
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


-- GPS gives a computer's block LOWER CORNER (CC uses the corner of the block a
-- modem is attached to); whereNow() has already taken GPS_OFF off. The V2 arm
-- works in true world coordinates, so its messages use the block CENTRE.
local function trueCentre(gx, gy, gz, q)
    local h = qRotate(q, {x = 0.5, y = 0.5, z = 0.5})
    return gx + h.x, gy + h.y, gz + h.z
end
local function trackerLoop()
    while true do
        local loopT0 = os.epoch("utc")
        local gx, gy, gz, q = whereNow()
        if gx then
            local off = qRotate(q, CONNECTOR_OFFSET)
            local dir = qRotate(q, CONNECTOR_FACING)
            local ref = qRotate(q, rollRefLocal())
            local dl  = math.sqrt(dir.x^2 + dir.y^2 + dir.z^2)
            local rl  = math.sqrt(ref.x^2 + ref.y^2 + ref.z^2)
            if dl > 1e-6 then
                lastPos = {x = gx + GPS_OFF.x + off.x, y = gy + GPS_OFF.y + off.y, z = gz + GPS_OFF.z + off.z}   -- V1 arm: raw GPS terms
                lastDir = {x = dir.x/dl, y = dir.y/dl, z = dir.z/dl}
                -- ux,uy,uz = the connector's "12 o'clock" in world coords, so
                -- the arm can match the ship's ROLL about the dock axis instead
                -- of picking a free one off a 45-degree lattice.
                local u = rl > 1e-6 and {x = ref.x/rl, y = ref.y/rl, z = ref.z/rl} or nil
                local tr = {id = MY_ID, ts = os.epoch("utc"),
                            x = lastPos.x, y = lastPos.y, z = lastPos.z,
                            dx = lastDir.x, dy = lastDir.y, dz = lastDir.z,
                            ux = u and u.x, uy = u and u.y, uz = u and u.z}
                rednet.broadcast(tr, "ik6_track")
                local t2 = {}
                for k, v in pairs(tr) do t2[k] = v end
                t2.qx, t2.qy, t2.qz, t2.qw = q.x, q.y, q.z, q.w
                t2.shipName = cubeName
                t2.hull = hull
                -- The connector touches this computer, so its real centre is ONE block
                -- out along the facing. OFFSET_BLOCKS = 2 above is the V1 arm's number:
                -- V1 aimed for connector centres 2 apart, and the extra block made the
                -- real gap right. The V2 arm wants the true centre.
                local cx, cy, cz = trueCentre(gx, gy, gz, q)
                local d1 = qRotate(q, CONNECTOR_FACING)
                local dl1 = math.sqrt(d1.x^2 + d1.y^2 + d1.z^2)
                t2.x, t2.y, t2.z = cx + d1.x / dl1, cy + d1.y / dl1, cz + d1.z / dl1
                rednet.broadcast(t2, "cl6_track")
                refreshStatus()
            end
            logQuats(gx, gy, gz)
        end
        -- the pose call already waited for a tick; only sleep if it didn't (no sublevel)
        if os.epoch("utc") - loopT0 < 40 then sleep(FAST_INTERVAL) end
    end
end

local function messageLoop()
    while true do
        local _, msg, proto = rednet.receive()
        if (proto == "ik6_dock" or proto == "cl6_dock") and type(msg) == "table"
           and (msg.id == nil or msg.id == MY_ID) then
            if msg.state == "arm" then
                armed = true
                print("[Beacon] Armed")
                log("ARM")
            elseif msg.state == "disarm" then
                armed, latched = false, false
                print("[Beacon] Disarmed")
                log("DISARM")
            end
            updateDockRedstone()
            refreshStatus()
        elseif proto == "ik6_reboot" then
            sleep(0.5); os.reboot()
        end
    end
end

-- When the connector reports an engaged sublevel, latch power on (so it stays
-- engaged through the master's tow-home + 5s hold) and notify the master once.
local function dockMonitor()
    local nextConn = 0
    while true do
        updateDockRedstone()
        if armed then
            local ok, name = pcall(function() return dock.getConnectedName() end)
            -- Log the raw connector reading ONCE A SECOND for as long as we are
            -- armed. It used to log once per arming, which only ever caught the
            -- moment right after power-on -- always "" -- and told us nothing
            -- about whether the connector ever sees a partner once the two
            -- actually pull together (2026-08-17: it never has, in any log).
            if os.clock() >= nextConn then
                log("CONN armed name=%q", ok and tostring(name) or "ERR")
                nextConn = os.clock() + 1
            end
            if not latched and ok and name and name ~= "" then
                latched = true
                rednet.broadcast({id = MY_ID, docked = true, name = name, side = "ship"}, "ik6_docked")
                rednet.broadcast({id = MY_ID, docked = true, name = name, side = "ship"}, "cl6_docked")
                print(string.format("[Beacon] Docked to '%s'", name))
                log("DOCKED name=%q", tostring(name))
                updateDockRedstone()
                refreshStatus()
            end
        else
            nextConn = 0
        end
        sleep(DOCK_POLL)
    end
end


-- ---------- data (one file per docking session, data/) ----------
local datalog = dofile("datalog.lua")
local lastStreamMsg = -100
cubeName = ""
local function streamWatch()
    while true do
        local _, _, proto = rednet.receive()
        if proto == "cl6_sp" or proto == "cl6_stream" then lastStreamMsg = os.clock() end
    end
end
local function dataLoop()
    local w
    while true do
        local active = armed or latched or os.clock() - lastStreamMsg < 3
        if active and not w then
            local ok, n = pcall(function() return sublevel and sublevel.getName() end)
            cubeName = ok and type(n) == "string" and n or ""
            w = datalog.open("cube", {"t_ms", "conn_x", "conn_y", "conn_z", "dx", "dy", "dz", "armed", "latched", "conn", "name"})
            log("DATA %s", w.path)
        elseif not active and w then
            w.close() w = nil
        end
        if w and lastPos then
            local ok, nm = pcall(function() return dock.getConnectedName() end)
            w.row(os.epoch("utc"), lastPos.x, lastPos.y, lastPos.z, lastDir.x, lastDir.y, lastDir.z, armed, latched,
                ok and tostring(nm) or "ERR", cubeName)
            sleep(0.25)
        else
            sleep(0.5)
        end
    end
end

-- World-frame direction words -> unit vectors (MC: +X east, +Z south, +Y up).
local COMPASS = {
    north = {x = 0, y = 0, z = -1}, south = {x = 0, y = 0, z = 1},
    east  = {x = 1, y = 0, z = 0},  west  = {x = -1, y = 0, z = 0},
    up    = {x = 0, y = 1, z = 0},  down  = {x = 0, y = -1, z = 0},
    n = {x = 0, y = 0, z = -1}, s = {x = 0, y = 0, z = 1},
    e = {x = 1, y = 0, z = 0},  w = {x = -1, y = 0, z = 0},
}

-- Store `worldDir` (the direction the connector points RIGHT NOW, in the
-- world) as the connector's as-built facing. We invert the ship's current
-- quaternion so the stored value is in the ship frame: if the ship is
-- axis-aligned (or the pose API isn't tracking attitude), the quaternion is
-- identity and we simply store the world vector -- either way the next
-- broadcast comes out pointing `worldDir`.
local function saveFacing(worldDir, note)
    local q = shipQuat()
    local f = qRotateInv(q, worldDir)
    local fl = math.sqrt(f.x^2 + f.y^2 + f.z^2)
    if fl < 1e-6 then print("[Cal] Bad direction."); return end
    f = {x = f.x/fl, y = f.y/fl, z = f.z/fl}
    CONNECTOR_FACING = f
    CONNECTOR_OFFSET = {x = f.x * OFFSET_BLOCKS, y = f.y * OFFSET_BLOCKS, z = f.z * OFFSET_BLOCKS}
    local h = fs.open(CAL_FILE, "w"); h.write(textutils.serialise(f)); h.close()
    print(string.format("[Cal] Saved (%s). Connector now broadcasts %.2f,%.2f,%.2f (world).",
        note, worldDir.x, worldDir.y, worldDir.z))
    log("CAL %s q=%.3f,%.3f,%.3f,%.3f world=%.2f,%.2f,%.2f local=%.3f,%.3f,%.3f",
        note, q.w, q.x, q.y, q.z, worldDir.x, worldDir.y, worldDir.z, f.x, f.y, f.z)
end

-- Yaw the STORED as-built facing a quarter turn about the ship's own up
-- axis and persist it. This is the fix for "the arm aims at the wrong SIDE
-- of the ship": that error is always a multiple of 90 deg in the ship frame
-- (a hold-down capture that was a quarter turn out, or the connector simply
-- being on a different face than assumed). It needs no attitude, no
-- eyeballing and no world directions -- tap until the arm lines up, then
-- it's right at every attitude forever.
local function yawFacing(sign)
    local f = CONNECTOR_FACING
    -- rotate about +Y (as-built up): +90 deg maps (x,z) -> (z,-x)
    local nf = sign > 0 and {x = f.z, y = f.y, z = -f.x}
                        or {x = -f.z, y = f.y, z = f.x}
    CONNECTOR_FACING = nf
    CONNECTOR_OFFSET = {x = nf.x * OFFSET_BLOCKS, y = nf.y * OFFSET_BLOCKS,
                        z = nf.z * OFFSET_BLOCKS}
    local h = fs.open(CAL_FILE, "w"); h.write(textutils.serialise(nf)); h.close()
    print(string.format("[Cal] Yawed %s90. As-built facing now %.2f,%.2f,%.2f",
        sign > 0 and "+" or "-", nf.x, nf.y, nf.z))
    print("[Cal] Watch the arm re-aim; repeat if it's still on the wrong side.")
    log("CAL yaw%s local=%.3f,%.3f,%.3f", sign > 0 and "+" or "-", nf.x, nf.y, nf.z)
end

-- Enter opens the prompt. Normal fix for a wrong SIDE is `yaw` (quarter turn
-- at a time, no measuring). You can also name the world direction the
-- connector points (compass word or "x y z") at the ship's current attitude,
-- or bare Enter to capture by holding the connector straight down.
local function calibrateLoop()
    while true do
        read()
        print(string.format("[Cal] As-built facing is %.2f,%.2f,%.2f",
            CONNECTOR_FACING.x, CONNECTOR_FACING.y, CONNECTOR_FACING.z))
        print("[Cal]   yaw        = turn it 90 deg around the ship (wrong SIDE fix)")
        print("[Cal]   -yaw       = the other way")
        print("[Cal]   north/south/east/west/up/down or 'x y z' = set explicitly")
        print("[Cal]   (bare Enter = capture by holding the connector straight down)")
        io.write("[Cal] > ")
        local a = read()
        local word = a:lower():gsub("%s+", "")
        if word == "yaw" or word == "y" then
            yawFacing(1)
        elseif word == "-yaw" or word == "-y" then
            yawFacing(-1)
        elseif a == "" then
            saveFacing({x = 0, y = -1, z = 0}, "held-down")
            local q = shipQuat()
            if math.abs(q.w) > 0.99 then
                print("[Cal] NOTE: ship reads barely rotated. If the connector really")
                print("[Cal] pointed down, the pose API isn't tracking attitude -- use a")
                print("[Cal] compass word at the ship's normal attitude instead.")
            end
        elseif COMPASS[word] then
            saveFacing(COMPASS[word], word)
        else
            local n = {}
            for w in a:gmatch("%-?[%d%.]+") do n[#n+1] = tonumber(w) end
            if #n == 3 then saveFacing({x = n[1], y = n[2], z = n[3]}, "vector")
            else print("[Cal] Unrecognised. Try a compass word or 'x y z'.") end
        end
    end
end

-- Name this ship's sublevel through an adjacent Nameplate, if there is one.
-- A docking connector's getConnectedName() returns the PARTNER sublevel's name,
-- and "" both when nothing is connected AND when the connected sublevel is
-- unnamed (verified in the mod jar) -- so an unnamed ship is invisible to the
-- EE's dock check, which is why the handshake never fired. Naming it here is
-- what lets the ARM confirm a real dock instead of inferring one from distance.
local function nameSublevel()
    local plate = peripheral.find("name_plate")
    if not plate then
        print("[Beacon] No name_plate: the arm cannot confirm docks with this ship.")
        log("NAMEPLATE none")
        return
    end
    -- NEVER rename a plate the operator has already named -- any non-empty name
    -- works for dock detection, and the name is theirs (e.g. "Test Rig").
    -- SHIP_NAME is only a fallback so an UNNAMED plate still enables reporting.
    local ok, cur = pcall(function() return plate.getName() end)
    if ok and cur and cur ~= "" then
        print("[Beacon] Ship sublevel is named '" .. cur .. "' -- docks are detectable.")
        log("NAMEPLATE keep name=%q", tostring(cur))
        return
    end
    pcall(function() plate.setName(SHIP_NAME) end)
    local ok2, now = pcall(function() return plate.getName() end)
    log("NAMEPLATE set want=%q got=%q", SHIP_NAME, ok2 and tostring(now) or "ERR")
    print("[Beacon] Ship sublevel was unnamed; named '" .. tostring(ok2 and now or "?") .. "'.")
end
nameSublevel()

print(string.format("[Beacon %d] Online.%s Press Enter to set the connector facing.",
    MY_ID, fs.exists(CAL_FILE) and " (calibrated)" or " (UNCALIBRATED - using default DOWN)"))
refreshStatus()
parallel.waitForAny(trackerLoop, anchorLoop, messageLoop, dockMonitor, calibrateLoop, streamWatch, dataLoop)

-- hw.lua: the drone's peripherals.
--
-- Roles (saved in drone.cfg by `setup`):
--   props[1|2]  = {motor = name, gyro = name, sign = +1|-1, relay}  1 = left, 2 = right
--                 relay (optional): a clutch relay - disengaged while disarmed, so the prop is free
--   elevons[1|2] = {motor, spring, bearing, relay, sign}         sign: motor sign that makes the bearing angle grow
--   sensors[role] = name    roles: fwd_left fwd_nose fwd_right down tail
--   connector = name, connRelay = name (optional: a relay that extends the connector)
--
-- Every setter in these mods is a main-thread call (it waits for the next game
-- tick), so hw never calls one directly in the control loop: hw.jobs() returns
-- the calls this tick needs, and the main loop runs them in parallel with the
-- pose read, so they all land in the same tick. Getters are free.
local V = require("vec")
local M = {}

M.ELEV_RPM = 24        -- elevon drive speed (bearing turns 6 deg/s per RPM): 144 deg/s
M.ELEV_MAX = 30        -- deg either side of the elevon's zero
M.TILT_MAX = 11        -- deg: the gyro bearing's cone is 12, it reached ~10.8-11.8 in the bench test
M.RPM_MAX = 256

local log = function() end
local P = {}           -- wrapped peripherals by name
M.found = {}
M.cfg = nil
M.power = nil         -- power.lua (stress budget); nil = fixed speeds
M.Rb = V.qid()         -- model frame -> plot (as-built) frame
M.axes = {}            -- prop axes (model frame), set by drone.lua from the model
M.last = {}            -- last value written per key (skip unchanged writes)
M.state = {props = {{}, {}}, elevons = {{}, {}}, sensors = {}, connected = nil}
M.armed = false

local function has(p, ...) for _, m in ipairs({...}) do if type(p[m]) ~= "function" then return false end end return true end

function M.init(cfg, logger)
    log = logger or log
    M.cfg = cfg
    M.found = {gyro = {}, motor = {}, rsc = {}, spring = {}, bearing = {}, relay = {}, optical = {}, connector = {}, engine = {}, inv = {}, gauge = {}}
    for _, name in ipairs(peripheral.getNames()) do
        local p = peripheral.wrap(name)
        local t = peripheral.getType(name)
        P[name] = p
        if p and has(p, "getStress", "getStressCapacity") then table.insert(M.found.gauge, name)   -- stressometer
        elseif p and has(p, "setManualTarget") then table.insert(M.found.gyro, name)
        elseif p and has(p, "setGeneratedSpeed") then table.insert(M.found.motor, name)
        elseif p and has(p, "setTargetSpeed", "getTargetSpeed") then table.insert(M.found.rsc, name)
        elseif p and has(p, "setLimit", "isRunning") then table.insert(M.found.spring, name)
        elseif p and has(p, "getAngle", "assemble") then table.insert(M.found.bearing, name)
        elseif p and has(p, "getDistance", "setRange") then table.insert(M.found.optical, name)
        elseif p and has(p, "getConnectedName") then table.insert(M.found.connector, name)
        elseif p and has(p, "getBurnTime") then table.insert(M.found.engine, name)
        elseif t == "redstone_relay" or (p and has(p, "setOutput", "getInput") and not has(p, "isWireless")) then
            table.insert(M.found.relay, name)
        elseif t == "modem" and p.isWireless and p.isWireless() then M.found.wireless = name
        elseif p and has(p, "list", "size") then table.insert(M.found.inv, name)    -- fuel barrels / depots
        end
    end
    for k, v in pairs(M.found) do if type(v) == "table" then table.sort(v) end end
    log("HW found gyro=%d motor=%d rsc=%d spring=%d bearing=%d relay=%d optical=%d connector=%d engine=%d inv=%d gauge=%d wireless=%s",
        #M.found.gyro, #M.found.motor, #M.found.rsc, #M.found.spring, #M.found.bearing, #M.found.relay,
        #M.found.optical, #M.found.connector, #M.found.engine, #M.found.inv, #M.found.gauge, tostring(M.found.wireless))
    return M.found
end

function M.p(name) return name and P[name] end
-- wrapped fuel stores and engines, for power.readFuel
function M.fuelPeripherals()
    local inv, eng = {}, {}
    for _, n in ipairs(M.found.inv) do inv[n] = P[n] end
    for _, n in ipairs(M.found.engine) do eng[n] = P[n] end
    return inv, eng
end

-- which roles are missing (empty = ready to fly)
function M.missing()
    local c, miss = M.cfg, {}
    for i = 1, 2 do
        local pr = c.props and c.props[i]
        if not (pr and P[pr.motor] and P[pr.gyro]) then miss[#miss + 1] = "prop " .. i
        elseif P[pr.gyro].isAssembled then
            local ok, a = pcall(P[pr.gyro].isAssembled)
            if ok and a == false then miss[#miss + 1] = "prop " .. i .. " not assembled" end
        end
        local el = c.elevons and c.elevons[i]
        if not (el and P[el.motor] and P[el.bearing]) then miss[#miss + 1] = "elevon " .. i
        elseif P[el.bearing].isAssembled then
            local ok, a = pcall(P[el.bearing].isAssembled)
            if ok and a == false then miss[#miss + 1] = "elevon " .. i .. " bearing not assembled" end
        end
    end
    if not M.found.wireless then miss[#miss + 1] = "wireless modem" end
    return miss
end

-- ---------------------------------------------------------------- relays (clutch / connector)
local SIDES = {"top", "bottom", "left", "right", "front", "back"}
local function relayAll(name, on)
    local r = P[name]
    if not r then return end
    for _, s in ipairs(SIDES) do pcall(r.setOutput, s, on) end
end
M.relayAll = relayAll

-- ---------------------------------------------------------------- reads (free, every tick)
function M.read()
    local c, S = M.cfg, M.state
    for i = 1, 2 do
        local pr = c.props and c.props[i]
        local g = pr and P[pr.gyro]
        local s = S.props[i]
        if g then
            local okr, rpm = pcall(g.getRotationSpeed)
            s.rpm = okr and tonumber(rpm) or 0
            local ok, th = pcall(g.getThrust)
            s.thrustRead = ok and tonumber(th) or nil
            local ok2, ta = pcall(g.getTiltAngle)
            s.tilt = ok2 and tonumber(ta) or nil
            -- thrust against the bearing's own facing = this prop pushes backwards (only tells
            -- if the mod signs the vector by spin; launch also checks how the drone moves)
            s.thrustBack = nil
            if s.thrustRead and math.abs(s.thrustRead) > 1 then
                local okv, tv = pcall(g.getThrustVector)
                local okn, nv = pcall(g.getBlockNormal)
                if okv and okn and type(tv) == "table" and type(nv) == "table" then
                    local t, n = V.xyz(tv), V.xyz(nv)
                    local tl, nl = V.len(t), V.len(n)
                    if tl > 1e-6 and nl > 1e-6 then s.thrustBack = V.dot(t, n) / (tl * nl) < -0.5 end
                end
            end
        end
        local el = c.elevons and c.elevons[i]
        local b = el and P[el.bearing]
        if b then
            local ok, a = pcall(b.getAngle)
            S.elevons[i].angle = ok and tonumber(a) or nil
        end
    end
    for role, name in pairs(c.sensors or {}) do
        local o = P[name]
        if o then
            local okh, hit = pcall(o.hasHit)
            if okh and hit then
                local okd, d = pcall(o.getDistance)
                S.sensors[role] = okd and tonumber(d) or nil
            else
                S.sensors[role] = false          -- nothing within range
            end
        end
    end
    -- stress (Avionics kinetic readback, free): impacts in SU/rpm, overstress on any of them
    local kin = {kProp = {}, kElev = {}, over = false}
    local function imp(p)
        if not (p and p.getStressImpact) then return nil end
        local ok, v = pcall(p.getStressImpact)
        if p.isOverstressed then local oko, o = pcall(p.isOverstressed) if oko and o then kin.over = true end end
        return ok and tonumber(v) or nil
    end
    for i = 1, 2 do
        local pr = c.props and c.props[i]
        kin.kProp[i] = imp(pr and P[pr.gyro])
        local el = c.elevons and c.elevons[i]
        local a, b = imp(el and P[el.spring]), imp(el and P[el.bearing])
        if a or b then kin.kElev[i] = (a or 0) + (b or 0) end
    end
    if #M.found.engine > 0 then
        local cap, lit = 0, 0
        for _, n in ipairs(M.found.engine) do
            local e = P[n]
            local okl, l = pcall(e.isLit)
            if okl and l then
                lit = lit + 1
                local okc, sc = pcall(e.getStressContribution)
                local oks, sp = pcall(e.getGeneratedSpeed)
                if okc and oks and tonumber(sc) and tonumber(sp) then cap = cap + sc * math.abs(sp) end
            end
            if e.isOverstressed then local oko, o = pcall(e.isOverstressed) if oko and o then kin.over = true end end
        end
        kin.enginesLit, kin.engineCap = lit, cap
    end
    kin.enginesWired = #M.found.engine     -- power.lua trusts the wired count only if it is every engine
    -- a stressometer on the drivetrain: the network's real load and capacity (free reads)
    local gg = M.found.gauge[1] and P[M.found.gauge[1]]
    if gg then
        local ok1, ld = pcall(gg.getStress)
        local ok2, cp = pcall(gg.getStressCapacity)
        if ok1 and ok2 and tonumber(ld) and tonumber(cp) then
            kin.gaugeLoad, kin.gaugeCap = tonumber(ld), tonumber(cp)
            if kin.gaugeCap > 0 and kin.gaugeLoad > kin.gaugeCap then kin.over = true end
        end
    end
    S.kin = kin
    local cn = c.connector and P[c.connector]
    if cn then
        local ok, n = pcall(cn.getConnectedName)
        S.connected = ok and n or nil
        if S.connected == "" then S.connected = nil end
    end
    return S
end

-- ---------------------------------------------------------------- writes (main thread: batched)
-- slow-downs go first in the tick: Create re-adds the network's stress on every speed change,
-- so raising one RSC before lowering another could overstress it for a moment
local pending, pendingDown = {}, {}
local function want(key, value, fn, eps)
    local old = M.last[key]
    if old ~= nil and type(value) == "number" and math.abs(old - value) <= (eps or 0) then return end
    if old ~= nil and type(value) ~= "number" and old == value then return end
    M.last[key] = value
    if type(value) == "number" and type(old) == "number" and math.abs(value) < math.abs(old) then
        pendingDown[#pendingDown + 1] = fn
    else
        pending[#pending + 1] = fn
    end
end
function M.forget() M.last = {} end

-- set a prop: rpm (signed by the prop's learned sign), tilt = body-frame thrust direction (unit)
function M.setProp(i, rpm, tiltDir)
    local pr = M.cfg.props and M.cfg.props[i]
    if not pr then return end
    if M.power then rpm = V.sign(rpm) * M.power.propRpm(i, rpm) end      -- within the stress budget
    local r = math.floor(V.clamp(rpm * (pr.sign or 1), -M.RPM_MAX, M.RPM_MAX) + 0.5)
    local mot = P[pr.motor]
    -- clutch: relay ON = clutch disengaged = prop free. Only when disarmed: in flight the
    -- controller may ask 0 for a tick, and the RSC does that by itself
    local free = r == 0 and not M.armed
    if pr.relay and P[pr.relay] then want("pclutch" .. i, free and "free" or "drive", function() relayAll(pr.relay, free) end) end
    if mot then
        if mot.setGeneratedSpeed then want("rpm" .. i, r, function() mot.setGeneratedSpeed(r) end)
        elseif mot.setTargetSpeed then
            -- an RSC set to 0 from a computer outputs 0 (only its GUI skips 0)
            want("rpm" .. i, r, function() mot.setTargetSpeed(r) end)
        end
    end
    local g = P[pr.gyro]
    if g and tiltDir then
        -- cfg.gyroTilt = -1: these gyros push the opposite way to their tilt (seen in flight with
        -- the props spun the reverse way): aim the tilt to the other side of the prop axis
        if (M.cfg.gyroTilt or 1) < 0 then
            local a = M.axes[i] or {1, 0, 0}
            tiltDir = V.sub(V.scale(a, 2 * V.dot(tiltDir, a)), tiltDir)
        end
        local d = V.qrot(M.Rb, tiltDir)                    -- model frame -> as-built (plot) frame
        local key = "tilt" .. i
        local old = M.last[key]
        if not old or V.dot(old, d) < math.cos(math.rad(0.15)) then
            M.last[key] = d
            pending[#pending + 1] = function() g.setManualTarget({d[1], d[2], d[3]}) end
        end
    end
end

-- elevon to `deg` from its zero. The torsion spring passes rotation only up to its limit
-- and springs back to its start when the input stops, so a held deflection = spring limit
-- |angle| with the motor still turning that way. The bearing reading trims the limit.
M.elevTrim = {0, 0}
function M.setElevon(i, deg)
    local el = M.cfg.elevons and M.cfg.elevons[i]
    if not el then return end
    local zero = el.zero or 0
    local target = zero + V.clamp(deg, -M.ELEV_MAX, M.ELEV_MAX)
    local meas = M.state.elevons[i].angle
    if meas then   -- slow integral trim on the limit from the bearing's real angle
        local err = V.wrap180(target - meas)
        if math.abs(target) > 1 then M.elevTrim[i] = V.clamp(M.elevTrim[i] + 0.05 * err * V.sign(target), -6, 6) end
    end
    local lim = math.floor(math.abs(target) + M.elevTrim[i] + 0.5)
    if math.abs(target) < 0.5 then lim = 0 end
    lim = V.clamp(lim, 0, 180)
    -- speed: fast only when far from the target, and within what the props leave of the budget
    local spd = M.ELEV_RPM
    if M.power then spd = M.power.elevRpm(i, target - (meas or target), lim == 0) end
    local rpm = (lim == 0) and 0 or V.sign(target) * spd * (el.sign or 1)
    local sp, mot = P[el.spring], P[el.motor]
    if sp then want("lim" .. i, lim, function() sp.setLimit(lim) end) end
    if mot and mot.setGeneratedSpeed then want("erpm" .. i, rpm, function() mot.setGeneratedSpeed(rpm) end)
    elseif mot and mot.setTargetSpeed then
        want("erpm" .. i, rpm, function() mot.setTargetSpeed(rpm) end)
    end
    -- clutch: relay OFF = clutch engaged (a powered Create clutch disconnects)
    if el.relay and P[el.relay] then want("clutch" .. i, M.armed and "on" or "off", function() relayAll(el.relay, not M.armed) end) end
end

function M.setConnector(on)
    local r = M.cfg.connRelay and P[M.cfg.connRelay]
    if r then want("conn", on and "on" or "off", function() relayAll(M.cfg.connRelay, on) end) end
end

-- calls queued since the last jobs() (run them in parallel inside one tick)
function M.jobs()
    local j = pendingDown
    for _, fn in ipairs(pending) do j[#j + 1] = fn end
    pending, pendingDown = {}, {}
    return j
end

-- everything safe: props stopped, gyros straight, elevons released to their spring zero
function M.safe()
    M.armed = false
    for i = 1, 2 do
        M.setProp(i, 0, {1, 0, 0})
        local el = M.cfg.elevons and M.cfg.elevons[i]
        if el then
            local mot = P[el.motor]
            if mot and mot.setGeneratedSpeed then want("erpm" .. i, 0, function() mot.setGeneratedSpeed(0) end)
            elseif mot and mot.setTargetSpeed then want("erpm" .. i, 0, function() mot.setTargetSpeed(0) end) end
            if el.relay and P[el.relay] then want("clutch" .. i, "off", function() relayAll(el.relay, true) end) end
        end
    end
end

-- boot-time settings (main thread, run once): sensor range, bearing locking
-- elevon bearings (and the gyro props, assemble only): never turn back into world blocks when they stop (Create's default
-- "always place when stopped" would drop the elevon sails as blocks on the airframe),
-- and assemble any that already did. Returns notes for the log.
function M.keepBearings()
    local notes = {}
    local all = {}
    for _, n in ipairs(M.found.bearing) do all[#all + 1] = n end
    for _, n in ipairs(M.found.gyro) do all[#all + 1] = n end      -- props: assemble only (no mode over CC)
    for _, name in ipairs(all) do
        local b = P[name]
        if b.getRotationMode and b.setRotationMode then
            local ok, m = pcall(b.getRotationMode)
            if ok and m ~= "rotate_never_place" then
                local ok2, e = pcall(b.setRotationMode, "rotate_never_place")
                notes[#notes + 1] = ok2 and (name .. ": " .. tostring(m) .. " -> never place") or (name .. ": can't set mode: " .. tostring(e))
            end
        end
        if b.isAssembled and b.assemble then
            local ok, a = pcall(b.isAssembled)
            if ok and a == false then
                local ok2, e = pcall(b.assemble)
                local ok3, a2 = pcall(b.isAssembled)
                if ok2 and ok3 and a2 then notes[#notes + 1] = name .. ": was disassembled - assembled"
                else
                    local _, why = pcall(b.getLastAssemblyError or function() return e end)
                    notes[#notes + 1] = name .. ": NOT assembled (" .. tostring(why or e) .. ")"
                end
            end
        end
    end
    return notes
end

function M.bootJobs(range)
    local j = {}
    j[#j + 1] = function() for _, n in ipairs(M.keepBearings()) do log("%s", n) end end
    for _, name in ipairs(M.found.optical) do
        local o = P[name]
        j[#j + 1] = function() pcall(o.setRange, range or 64) end
    end
    return j
end

-- the gyro bearing's own facing in the as-built frame (used to detect a rotated paste)
function M.gyroNormal()
    local pr = M.cfg.props and M.cfg.props[1]
    local g = pr and P[pr.gyro] or (M.found.gyro[1] and P[M.found.gyro[1]])
    if not g then return nil end
    local ok, n = pcall(g.getBlockNormal)
    if ok and type(n) == "table" then return {n[1], n[2], n[3]} end
    return nil
end

return M

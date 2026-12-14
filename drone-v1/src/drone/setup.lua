-- setup.lua: `drone setup` - works out which peripheral is which, saves drone.cfg.
-- Run it with the drone held on the arm (or sitting where it can't fly off): it spins
-- each motor slowly for a moment.
--   1. each motor: which gyro bearing starts turning (a prop) or which bearing angle moves
--      (an elevon). Props: you say left or right. Elevons: the side comes from which way...
--      you say left or right too (the wing tip it is on, looking from behind, dorsal up).
--   2. elevon springs and clutch relays: turn each off/on and see which elevon stops;
--      prop clutch relays the same way (which gyro stops).
--   3. optical sensors: cover each one when asked (or skip).
--   4. the docking connector and the relay that powers it.
local V = require("vec")
local S = {}

local function ask(prompt, default)
    write(prompt .. (default and (" [" .. default .. "]") or "") .. ": ")
    local a = read()
    if a == "" then a = default end
    return a
end

local function main(fns) if #fns > 0 then parallel.waitForAll(table.unpack(fns)) end end

local function spin(hw, name, rpm)
    local m = hw.p(name)
    if not m then return end
    if m.setGeneratedSpeed then pcall(m.setGeneratedSpeed, rpm)
    elseif m.setTargetSpeed then pcall(m.setTargetSpeed, rpm) end          -- 0 from a computer is 0
end

local function readAll(hw)
    local r = {gyro = {}, bearing = {}}
    for _, g in ipairs(hw.found.gyro) do
        local ok, v = pcall(hw.p(g).getRotationSpeed)
        r.gyro[g] = ok and tonumber(v) or 0
    end
    for _, b in ipairs(hw.found.bearing) do
        local ok, v = pcall(hw.p(b).getAngle)
        r.bearing[b] = ok and tonumber(v) or 0
    end
    return r
end

function S.run(hw, cfg, model)
    cfg = cfg or {}
    print("Drone setup. Found:")
    for k, v in pairs(hw.found) do
        if type(v) == "table" then print(string.format("  %-9s %d", k, #v)) else print(string.format("  %-9s %s", k, tostring(v))) end
    end
    local motors = {}
    for _, m in ipairs(hw.found.motor) do motors[#motors + 1] = m end
    for _, m in ipairs(hw.found.rsc) do motors[#motors + 1] = m end
    -- clutches engaged, springs open while pairing
    for _, r in ipairs(hw.found.relay) do hw.relayAll(r, false) end
    for _, sp in ipairs(hw.found.spring) do pcall(hw.p(sp).setLimit, 90) end
    sleep(0.5)
    -- elevon bearings: never place blocks when stopped, and assembled (they're read below)
    for _, n in ipairs(hw.keepBearings()) do print("  " .. n) end

    cfg.props, cfg.elevons = cfg.props or {}, cfg.elevons or {}
    print("\n1. Motors (each spins at 8 rpm for 2 s)")
    print("   LEFT/RIGHT: stand behind the TAIL looking toward the NOSE (the way the props face),")
    print("   belly (docking connector side) DOWN - left and right are yours from there.")
    local sideOf = {}
    for _, m in ipairs(motors) do
        local before = readAll(hw)
        spin(hw, m, 8)
        sleep(2)
        local after = readAll(hw)
        spin(hw, m, 0)
        local gy, bm, best = nil, nil, 0
        for g, v in pairs(after.gyro) do if math.abs(v - (before.gyro[g] or 0)) > 1 then gy = g end end
        for b, a in pairs(after.bearing) do
            local d = V.wrap180(a - (before.bearing[b] or 0))
            if math.abs(d) > math.abs(best) and math.abs(d) > 2 then bm, best = b, d end
        end
        if gy then
            local side = ask(string.format("  %s turns gyro %s - is that prop on the LEFT or RIGHT wing? (l/r)", m, gy), "l")
            local i = side:sub(1, 1):lower() == "r" and 2 or 1
            if sideOf["prop" .. i] then print("  WARNING: two props on the same side - re-run setup") end
            sideOf["prop" .. i] = m
            -- which way the gyro turns says nothing about which way the blades push: keep the
            -- sign a launch (or 'bench props') learned for this motor, else +1 until one checks it
            local old = cfg.props[i]
            local sign = (old and old.motor == m and old.sign) or 1
            cfg.props[i] = {motor = m, gyro = gy, sign = sign}
            print(string.format("  prop %d: motor %s gyro %s sign %d%s", i, m, gy, sign,
                (old and old.motor == m) and " (kept)" or " (launch checks it)"))
        elseif bm then
            local side = ask(string.format("  %s moves bearing %s by %.0f deg - which elevon, LEFT or RIGHT? (l/r)", m, bm, best), "l")
            local i = side:sub(1, 1):lower() == "r" and 2 or 1
            if sideOf["elevon" .. i] then print("  WARNING: two elevons on the same side - re-run setup") end
            sideOf["elevon" .. i] = m
            cfg.elevons[i] = cfg.elevons[i] or {}
            cfg.elevons[i].motor, cfg.elevons[i].bearing = m, bm
            cfg.elevons[i].sign = best > 0 and 1 or -1
            print(string.format("  elevon %d: motor %s bearing %s sign %d", i, m, bm, cfg.elevons[i].sign))
        else
            print("  " .. m .. ": nothing moved (no stress? clutch?) - skipped")
        end
        sleep(1)
    end

    print("\n2. Springs and clutch relays")
    for i = 1, 2 do
        local el = cfg.elevons[i]
        if el and el.motor then
            el.spring, el.relay = nil, nil                  -- found again (a re-run after a rebuild)
            for _, sp in ipairs(hw.found.spring) do
                -- limit 0 on this spring: if it is this elevon's, the bearing won't move
                for _, o in ipairs(hw.found.spring) do pcall(hw.p(o).setLimit, o == sp and 0 or 90) end
                local a0 = readAll(hw).bearing[el.bearing]
                spin(hw, el.motor, 8) sleep(1.5) spin(hw, el.motor, 0)
                local a1 = readAll(hw).bearing[el.bearing]
                if math.abs(V.wrap180(a1 - a0)) < 1 then el.spring = sp print(string.format("  elevon %d spring %s", i, sp)) end
                sleep(1.5)
            end
            for _, r in ipairs(hw.found.relay) do
              if not el.relay then
                hw.relayAll(r, true)                         -- a powered clutch disengages
                local a0 = readAll(hw).bearing[el.bearing]
                for _, o in ipairs(hw.found.spring) do pcall(hw.p(o).setLimit, 90) end
                spin(hw, el.motor, 8) sleep(1.5) spin(hw, el.motor, 0)
                local a1 = readAll(hw).bearing[el.bearing]
                hw.relayAll(r, false)
                if math.abs(V.wrap180(a1 - a0)) < 1 then el.relay = r print(string.format("  elevon %d clutch relay %s", i, r)) end
                sleep(1.5)
              end
            end
        end
    end
    -- prop clutches (engine/RSC build): the relay that stops a prop's gyro is its clutch
    local usedR = {}
    for i = 1, 2 do if cfg.elevons[i] and cfg.elevons[i].relay then usedR[cfg.elevons[i].relay] = true end end
    for i = 1, 2 do
        local pr = cfg.props[i]
        if pr and pr.motor and pr.gyro then
            pr.relay = nil
            for _, r in ipairs(hw.found.relay) do
                if not usedR[r] and not pr.relay then
                    hw.relayAll(r, true)
                    spin(hw, pr.motor, 8) sleep(2)
                    local ok, v = pcall(hw.p(pr.gyro).getRotationSpeed)
                    spin(hw, pr.motor, 0)
                    hw.relayAll(r, false)
                    if ok and math.abs(tonumber(v) or 0) < 1 then
                        pr.relay, usedR[r] = r, true
                        print(string.format("  prop %d clutch relay %s", i, r))
                    end
                    sleep(1.5)
                end
            end
        end
    end
    for _, sp in ipairs(hw.found.spring) do pcall(hw.p(sp).setLimit, 0) end

    print("\n3. Optical sensors (" .. #hw.found.optical .. ")")
    cfg.sensors = cfg.sensors or {}
    for _, o in ipairs(hw.found.optical) do pcall(hw.p(o).setRange, 64) end
    local roles = {}
    for _, sd in ipairs(model.sensors or {}) do roles[#roles + 1] = sd.role end   -- a list of {role, pos, dir}
    table.sort(roles)
    for _, role in ipairs(roles) do
        local a = ask(string.format("  cover the %s sensor (hand or block close in front), then Enter - or 's' to skip", role), "")
        if a ~= "s" then
            local best, bestD = nil, 1e9
            for _, o in ipairs(hw.found.optical) do
                local ok, hit = pcall(hw.p(o).hasHit)
                if ok and hit then
                    local okd, d = pcall(hw.p(o).getDistance)
                    if okd and d and d < bestD then best, bestD = o, d end
                end
            end
            if best then cfg.sensors[role] = best print(string.format("  %s = %s (%.1f)", role, best, bestD))
            else print("  nothing saw anything close") end
        end
    end

    print("\n4. Docking connector")
    cfg.connector = hw.found.connector[1]
    print("  connector: " .. tostring(cfg.connector))
    local used = {}
    for i = 1, 2 do
        if cfg.elevons[i] and cfg.elevons[i].relay then used[cfg.elevons[i].relay] = true end
        if cfg.props[i] and cfg.props[i].relay then used[cfg.props[i].relay] = true end
    end
    -- a docking connector locks only while it is redstone-powered: it needs a relay of its own
    cfg.connRelay = nil
    local spare = 0
    for _, r in ipairs(hw.found.relay) do
        if not used[r] then
            spare = spare + 1
            print("  powering relay " .. r .. " for 2 s - watch the connector")
            hw.relayAll(r, true)
            sleep(2)
            hw.relayAll(r, false)
            local a = ask("  did the connector extend? (y/n)", "y")
            if a:sub(1, 1):lower() == "y" then cfg.connRelay = r break end
        end
    end
    if not cfg.connRelay then
        print(spare == 0 and "  NO spare relay: put a redstone relay (cabled to the network) touching only the"
            or "  none of the spare relays moved it: put a relay touching only the")
        print("  connector and run setup again - an unpowered connector never locks.")
    else print("  connector relay: " .. cfg.connRelay) end
    print("\nDone. Next: station 'dock' (move the drone into the arm's reach), then")
    print("'bench props' and 'bench elevons' while docked.")
    return cfg
end

return S

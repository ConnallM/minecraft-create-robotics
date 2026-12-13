-- setuptest.lua: `drone setup` against fake v6 hardware (4 RSCs, 4 clutch relays, 2 gyro
-- props, 2 spring+bearing elevons, stressometer, barrels) that moves with time:
--   gyro rpm = RSC rpm while its clutch is engaged; bearing angle turns rpm x 6 deg/s up to
--   the torsion spring's limit, while its clutch is engaged.
--   python -I runlua.py setuptest.lua [v]
local say = print
local CC = dofile(SIMDIR .. "ccstub.lua")
package.path = SIMDIR .. "../../../6dof-v2/src/master/?.lua;" .. package.path
local verbose = arg and arg[1] == "v"
local realDofile = dofile
dofile = function(p) if p == "model.lua" then return realDofile(SRCDIR .. "model.lua") end return realDofile(p) end
CC.addModem()

local rsc, free, lim, ang, lastT = {0, 0, 0, 0}, {false, false, false, false}, {0, 0}, {0, 0}, 0
local function advance()
    local dt = CC.T - lastT
    lastT = CC.T
    for i = 1, 2 do
        if not free[2 + i] and rsc[2 + i] ~= 0 then
            local a = ang[i] + rsc[2 + i] * 6 * dt
            ang[i] = math.max(-lim[i], math.min(lim[i], a))
        else                                                  -- input stopped: the spring returns
            ang[i] = ang[i] - math.max(-90 * dt, math.min(90 * dt, ang[i]))
        end
    end
end
local asm, bmode = {false, true}, {"rotate_place", "rotate_place_returned"}
local function add(name, ty, obj) CC.periph[name] = {type = ty, obj = obj} end
for i = 1, 4 do
    add("rsc_" .. i, "Create_RotationSpeedController", {setTargetSpeed = function(r) advance() rsc[i] = r end,
        getTargetSpeed = function() return rsc[i] end})
    add("relay_" .. i, "redstone_relay", {setOutput = function(_, on) advance() free[i] = on end, getInput = function() return false end})
end
for i = 1, 2 do
    add("gyro_" .. i, "gyro", {setManualTarget = function() end, getBlockNormal = function() return {1, 0, 0} end,
        getRotationSpeed = function() return free[i] and 0 or rsc[i] end})
    add("spring_" .. i, "torsion_spring", {setLimit = function(l) advance() lim[i] = l end, isRunning = function() return true end})
    add("bearing_" .. i, "mechanical_bearing", {getAngle = function() advance() return ang[i] end,
        assemble = function() asm[i] = true end, isAssembled = function() return asm[i] end,
        getRotationMode = function() return bmode[i] end, setRotationMode = function(m) bmode[i] = m end})
end
add("stressometer_0", "Create_Stressometer", {getStress = function() return 0 end, getStressCapacity = function() return 14336 end})
add("connector_0", "docking_connector", {getConnectedName = function() return "" end})
add("relay_9", "redstone_relay", {setOutput = function() end, getInput = function() return false end})   -- the connector's
add("barrel_0", "minecraft:barrel", {size = function() return 27 end, list = function() return {} end})

-- answers: the 4 motors in name order (rsc_1 prop left, rsc_2 prop right, rsc_3 elevon left,
-- rsc_4 elevon right), then skip the 4 sensor prompts
CC.lines = {{0, "l"}, {0, "r"}, {0, "l"}, {0, "r"}, {0, "s"}, {0, "s"}, {0, "s"}, {0, "s"}, {0, "y"}}
local ok, err = CC.run(function() loadfile(SRCDIR .. "drone.lua")("setup") end, 400)
if verbose then for _, l in ipairs(CC.out or {}) do say(l) end end
local cfg = textutils.unserialise(CC.files["drone.cfg"] or "") or {}
local function check(name, cond, extra) say(string.format("%-40s %s %s", name, cond and "PASS" or "FAIL", extra or "")) return cond end
local all = check("setup ran", ok, tostring(err or ""))
local p, e = cfg.props or {}, cfg.elevons or {}
all = check("props: rsc_1/gyro_1 left, rsc_2/gyro_2 right", p[1] and p[1].motor == "rsc_1" and p[1].gyro == "gyro_1" and p[2] and p[2].motor == "rsc_2" and p[2].gyro == "gyro_2") and all
all = check("prop clutch relays relay_1, relay_2", p[1] and p[1].relay == "relay_1" and p[2] and p[2].relay == "relay_2",
    string.format("%s %s", tostring(p[1] and p[1].relay), tostring(p[2] and p[2].relay))) and all
all = check("elevons: rsc_3/bearing_1, rsc_4/bearing_2", e[1] and e[1].motor == "rsc_3" and e[1].bearing == "bearing_1" and e[2] and e[2].motor == "rsc_4" and e[2].bearing == "bearing_2") and all
all = check("elevon springs spring_1, spring_2", e[1] and e[1].spring == "spring_1" and e[2] and e[2].spring == "spring_2",
    string.format("%s %s", tostring(e[1] and e[1].spring), tostring(e[2] and e[2].spring))) and all
all = check("elevon clutch relays relay_3, relay_4", e[1] and e[1].relay == "relay_3" and e[2] and e[2].relay == "relay_4",
    string.format("%s %s", tostring(e[1] and e[1].relay), tostring(e[2] and e[2].relay))) and all
all = check("elevon bearings never place + assembled", bmode[1] == "rotate_never_place" and bmode[2] == "rotate_never_place"
    and asm[1] and asm[2]) and all
all = check("connector found", cfg.connector == "connector_0") and all
all = check("connector relay relay_9", cfg.connRelay == "relay_9", tostring(cfg.connRelay)) and all
all = check("everything stopped at the end", rsc[1] == 0 and rsc[2] == 0 and rsc[3] == 0 and rsc[4] == 0,
    table.concat(rsc, ",")) and all
say(all and "ALL PASS" or "SOME FAILED")

-- viewtest.lua: draw the station monitor pages for a few made-up situations and save each
-- screen as raw cells (char/fg/bg per row) for tools/sim/viewpng.py to turn into a picture.
--   python -I runlua.py viewtest.lua <outdir> [w h]
local CC = dofile(SIMDIR .. "ccstub.lua")
local out = arg[1] or "."
local w, h = tonumber(arg[2]) or 100, tonumber(arg[3]) or 52
local mon = CC.addMonitor(w, h)
os.clock = function() return CC.T end
local view = require("view")
view.init(mon)

local dock = {-240, 74, 1808}
local home = {dock = dock, belly = 270}          -- belly west: the arm is west of the dock spot
local function S0(t)
    t.home = home
    t.fuelFrac, t.stress = t.fuelFrac or 0.84, t.stress or {gen = 0.63}
    return {tele = t, teleAge = 0.2, home = home, plan = nil, trail = {}, obs = {}, events = {"mode GOTO -> ORBIT"},
        arm = {t = CC.T, busy = false, holding = t.conn and 124 or nil, powered = true}, dockHist = {}, script = nil}
end

local scenes = {}
-- 1. flying out to an orbit, wing flight (nose forward), the script then goes home
scenes[#scenes + 1] = {"map_goto_orbit", "map", function()
    local S = S0({mode = "GOTO", phase = "cruise", p = {-200, 90, 1820}, v = {10, 0, 3}, speed = 10.4, pitch = 20,
        heading = 75, belly = 75, goal = {-140, 90, 1878}, after = "ORBIT", orbit = {c = {-110, 90, 1898}, r = 36, dir = 1}})
    S.plan = {from = {-235, 90, 1810}, path = {{-200, 90, 1820}, {-160, 90, 1850}}, goal = {-140, 90, 1878}}
    S.script = {lines = {"launch", "orbit -110 1898 36", "waitfor ORBIT", "wait 40", "rth"}, i = 3}
    return S
end}
-- 2. in the orbit, no script: shows the way home
scenes[#scenes + 1] = {"map_orbit", "map", function()
    return S0({mode = "ORBIT", p = {-110, 90, 1862}, v = {0, 0, -8}, speed = 8, pitch = 30, heading = 0, belly = 0,
        orbit = {c = {-110, 90, 1898}, r = 36, dir = 1}, fuelFrac = 0.21})
end}
-- 3. hovering near the arm, held then about to launch
scenes[#scenes + 1] = {"map_docked", "map", function()
    return S0({mode = "DOCKED", conn = true, p = {-240, 74, 1808}, v = {0, 0, 0}, speed = 0, pitch = 88, heading = 0, belly = 270})
end}
scenes[#scenes + 1] = {"map_rth", "map", function()
    local S = S0({mode = "GOTO", phase = "approach", p = {-215, 80, 1812}, v = {-3, 0, 0}, speed = 3, pitch = 80, heading = 0,
        belly = 270, goal = {-228, 74, 1808}, after = "DOCKHOLD"})
    return S
end}
-- dock page: far, closing, in position, latched
local function dockScene(name, p, conn, ready, hist)
    scenes[#scenes + 1] = {name, "dock", function()
        local S = S0({mode = conn and "DOCKED" or "DOCKHOLD", p = p, v = {0.1, 0, 0.05}, speed = 0.1, pitch = 85, belly = 270,
            heading = 0, conn = conn, ready = ready, connOn = true})
        for i = 0, 60 do S.dockHist[#S.dockHist + 1] = {CC.T - 30 + i * 0.5, hist(i / 60)} end
        S.job = {name = "recover", step = "waiting for the drone to settle"}
        return S
    end}
end
dockScene("dock_far", {-236, 75.5, 1809.5}, false, false, function(u) return 6 - 2 * u end)
dockScene("dock_close", {-239.3, 74.4, 1808.3}, false, false, function(u) return 3.5 * (1 - u) + 0.8 end)
dockScene("dock_inpos", {-239.9, 74.05, 1808.1}, false, true, function(u) return math.max(0.1, 3 * (1 - u)) end)
dockScene("dock_latched", {-240, 74, 1808}, true, true, function(u) return math.max(0.02, 3 * (1 - u * 1.3)) end)

CC.T = 100
for _, sc in ipairs(scenes) do
    view.page = sc[2]
    view.center, view.auto, view.pick = nil, true, nil
    local S = sc[3]()
    view.draw(S)
    local f = assert(io.open(out .. "/" .. sc[1] .. ".cells", "w"))
    for y = 1, h do
        local r = mon.rows[y]
        local a, b, c = {}, {}, {}
        for x = 1, w do a[x] = string.format("%02x", r[x][1]:byte()) b[x] = r[x][2] c[x] = r[x][3] end
        f:write(table.concat(a), " ", table.concat(b), " ", table.concat(c), "\n")
    end
    f:close()
    print("wrote " .. sc[1])
end

-- Test markers for the clutch arm demos, in WORLD block coordinates.
-- Single source of truth: the clarmpoints datapack (/function clarm:...) is
-- generated from this file by tools/markers.py, and the demos aim at the same
-- blocks. Change a marker here, regenerate the datapack, /reload.
--
-- The arm's J1 axis is at world x -272.5, z 1808.5; its base sits on the
-- sandstone at y 56. For the clarm5 build, tool-down reach at ground level is
-- a ring 5.25-12.25 blocks out from that axis (3-11 at 6 blocks up), so
-- everything lives in that ring, on the side away from the builds at x <= -288.
local M = {}

M.points = {   -- red concrete: the `points` demo touches each one (tools/layout.py, seed 7)
    {-269, 60, 1810, "east, 4 out, 4 up"},
    {-273, 61, 1796, "north, 12 out, 5 up"},
    {-270, 56, 1804, "northeast, 5 out, on the ground"},
    {-286, 72, 1809, "west, 13 out, 16 up"},
    {-277, 67, 1823, "south, 16 out, 11 up"},
    {-265, 66, 1821, "southeast, 15 out, 10 up"},
    {-276, 60, 1817, "south, 9 out, 4 up"},
}

-- Concentric circle and square (side = diameter), centred on J1. A shift toward the front (east)
-- does not fit: the base sticks out 5.5 blocks west, the east corners would leave reach. tools/layout.py.
M.square = {cx = -272.5, y = 56, cz = 1808.5, half = 8.0}   -- lime outline, traced through its block centres
M.circle = {cx = -272.5, y = 56, cz = 1808.5, r = 8.0}        -- light blue ring

-- Blocks of the square outline: {x, y, z}
function M.squareCells()
    local s, out = M.square, {}
    for dx = -s.half, s.half do                 -- block centres sit at cx + dx
        for dz = -s.half, s.half do
            if math.abs(dx) == s.half or math.abs(dz) == s.half then
                out[#out + 1] = {math.floor(s.cx + dx), s.y, math.floor(s.cz + dz)}
            end
        end
    end
    return out
end

-- Blocks of the ring: every cell whose centre is within half a block of radius r.
function M.circleCells()
    local c, out = M.circle, {}
    local n = math.ceil(c.r + 1)
    for bx = math.floor(c.cx) - n, math.floor(c.cx) + n do
        for bz = math.floor(c.cz) - n, math.floor(c.cz) + n do
            local dx, dz = bx + 0.5 - c.cx, bz + 0.5 - c.cz
            if math.abs(math.sqrt(dx * dx + dz * dz) - c.r) < 0.5 then out[#out + 1] = {bx, c.y, bz} end
        end
    end
    return out
end

-- Ferry stations (filled in by tools/stations.py): the end computer's cube
-- cell x y z, the tool's axis dx dz, and the side lx lz its platform is on.
M.stations = {   -- ferry stations, chosen by tools/stations.py
    {name = "orange", colour = "orange", x = -258, y = 62, z = 1800, dx = 1, dz = 0, lx = 0, lz = 1},
    {name = "yellow", colour = "yellow", x = -266, y = 62, z = 1823, dx = 0, dz = 1, lx = -1, lz = 0},
    {name = "cyan", colour = "cyan", x = -264, y = 62, z = 1793, dx = 0, dz = -1, lx = 1, lz = 0},
    {name = "blue", colour = "blue", x = -280, y = 64, z = 1821, dx = 0, dz = 1, lx = -1, lz = 0},
    {name = "magenta", colour = "magenta", x = -288, y = 65, z = 1804, dx = -1, dz = 0, lx = 0, lz = -1},
    {name = "purple", colour = "purple", x = -277, y = 63, z = 1793, dx = 0, dz = -1, lx = 1, lz = 0},
}

-- The platform beside a station: 3 blocks out from the cube, 2 wide (starting
-- level with the cube, toward the tool's tip), top flush with the cube's top.
function M.padCells(st)
    local out = {}
    for k = 1, 3 do
        for m = 0, 1 do
            out[#out + 1] = {st.x + st.lx * k + st.dx * m, st.y, st.z + st.lz * k + st.dz * m}
        end
    end
    return out
end

-- Every marker block, tagged, for the collision checker.
-- Which groups of placed blocks count as obstacles. Turn a group off after
-- removing its blocks (/function clarm:platforms_clear etc.) and every move gets
-- that space back. Saved in obstacles.cfg so it survives restarts.
M.enabled = {platforms = true, points = true, shapes = true}
M.CFG = "obstacles.cfg"
pcall(function()
    if fs and fs.exists(M.CFG) then
        local h = fs.open(M.CFG, "r")
        local t = textutils.unserialise(h.readAll() or "")
        h.close()
        if type(t) == "table" then for k, v in pairs(t) do if M.enabled[k] ~= nil then M.enabled[k] = v and true or false end end end
    end
end)
function M.saveEnabled()
    local h = fs.open(M.CFG, "w")
    h.write(textutils.serialise(M.enabled))
    h.close()
end

function M.all()
    local out = {}
    if M.enabled.platforms then
        for _, st in ipairs(M.stations) do
            for _, b in ipairs(M.padCells(st)) do out[#out + 1] = {b[1], b[2], b[3], st.name .. " platform"} end
        end
    end
    if M.enabled.points then
        for _, p in ipairs(M.points) do out[#out + 1] = {p[1], p[2], p[3], "red marker"} end
    end
    if M.enabled.shapes then
        for _, b in ipairs(M.squareCells()) do out[#out + 1] = {b[1], b[2], b[3], "square marker"} end
        for _, b in ipairs(M.circleCells()) do out[#out + 1] = {b[1], b[2], b[3], "circle marker"} end
    end
    return out
end

return M

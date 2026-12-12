-- map.lua: what the drone has seen, and routes around it.
--
-- A 2.5-D height map: the world split into CELL x CELL columns, each holding the highest
-- block top any optical sensor has hit in it. Saved to map.dat (shared with the station,
-- which draws it). Routes: straight line if the column tops along it are all below the
-- cruise altitude minus CLEAR, otherwise A* over the columns (8-way), shortened by
-- line-of-sight. Small and bounded so it fits a CC computer: the search box is the two
-- end points plus a margin, and expansions are capped.
local V = require("vec")
local M = {}

M.CELL = 4
M.CLEAR = 6                -- blocks of clearance above anything seen
M.FILE = "map.dat"
M.MAX_EXPAND = 3000
M.cells = {}               -- ["cx,cz"] = top y
M.count = 0
M.dirty = false
M.fresh = {}               -- hits since the last report (for dr_obs)

local function key(cx, cz) return cx .. "," .. cz end
local function cellOf(x, z) return math.floor(x / M.CELL), math.floor(z / M.CELL) end
M.cellOf = cellOf

function M.load()
    if not fs.exists(M.FILE) then return 0 end
    local h = fs.open(M.FILE, "r")
    local t = h and textutils.unserialise(h.readAll() or "")
    if h then h.close() end
    if type(t) == "table" and type(t.cells) == "table" then
        M.cells = t.cells
        M.count = 0
        for _ in pairs(M.cells) do M.count = M.count + 1 end
    end
    return M.count
end

function M.save()
    if not M.dirty then return end
    local h = fs.open(M.FILE, "w")
    if h then h.write(textutils.serialise({cell = M.CELL, cells = M.cells})) h.close() end
    M.dirty = false
end

-- an optical hit at world point p (block surface)
function M.hit(p)
    local cx, cz = cellOf(p[1], p[3])
    local k = key(cx, cz)
    local y = math.floor(p[2] + 0.999)
    local old = M.cells[k]
    if not old then M.count = M.count + 1 end
    if not old or y > old then
        M.cells[k] = y
        M.dirty = true
        if #M.fresh < 200 then M.fresh[#M.fresh + 1] = {p[1], y, p[3]} end
    end
end

function M.top(x, z)
    local cx, cz = cellOf(x, z)
    return M.cells[key(cx, cz)]
end

function M.takeFresh() local f = M.fresh M.fresh = {} return f end

-- highest thing seen along the segment a -> b (x, z), sampled every half cell
function M.maxAlong(a, b, widen)
    local dx, dz = b[1] - a[1], b[3] - a[3]
    local d = math.sqrt(dx * dx + dz * dz)
    local n = math.max(1, math.ceil(d / (M.CELL / 2)))
    local best = nil
    local w = widen or 0
    for i = 0, n do
        local x, z = a[1] + dx * i / n, a[3] + dz * i / n
        for ox = -w, w, M.CELL do for oz = -w, w, M.CELL do
            local t = M.top(x + ox, z + oz)
            if t and (not best or t > best) then best = t end
        end end
    end
    return best
end

-- the altitude to cruise at between a and b: at least `minAlt`, and CLEAR above anything seen
function M.cruiseAlt(a, b, minAlt)
    local t = M.maxAlong(a, b, M.CELL)
    return math.max(minAlt, (t or -1e9) + M.CLEAR)
end

-- ------------------------------------------------------------------ A*
local function heapPush(h, item, f)
    h[#h + 1] = {item, f}
    local i = #h
    while i > 1 do
        local p = math.floor(i / 2)
        if h[p][2] <= h[i][2] then break end
        h[p], h[i] = h[i], h[p]
        i = p
    end
end
local function heapPop(h)
    local top = h[1]
    local last = table.remove(h)
    if #h > 0 then
        h[1] = last
        local i = 1
        while true do
            local l, r, m = 2 * i, 2 * i + 1, i
            if l <= #h and h[l][2] < h[m][2] then m = l end
            if r <= #h and h[r][2] < h[m][2] then m = r end
            if m == i then break end
            h[m], h[i] = h[i], h[m]
            i = m
        end
    end
    return top and top[1]
end

local function blocked(cx, cz, alt)
    local t = M.cells[key(cx, cz)]
    return t ~= nil and t + M.CLEAR > alt
end

local function clearLine(a, b, alt)
    local t = M.maxAlong(a, b, M.CELL)
    return not t or t + M.CLEAR <= alt
end

-- route from a to b at altitude alt: list of {x, y, z} waypoints (b last), or nil
function M.route(a, b, alt)
    if clearLine(a, b, alt) then return {{b[1], alt, b[3]}}, "direct" end
    local sx, sz = cellOf(a[1], a[3])
    local gx, gz = cellOf(b[1], b[3])
    local margin = 16
    local x0, x1 = math.min(sx, gx) - margin, math.max(sx, gx) + margin
    local z0, z1 = math.min(sz, gz) - margin, math.max(sz, gz) + margin
    local open, g, from = {}, {}, {}
    local sk = key(sx, sz)
    g[sk] = 0
    local function h(cx, cz) local dx, dz = cx - gx, cz - gz return math.sqrt(dx * dx + dz * dz) end
    heapPush(open, {sx, sz}, h(sx, sz))
    local n, found = 0, false
    local closed = {}
    while #open > 0 and n < M.MAX_EXPAND do
        local c = heapPop(open)
        local ck = key(c[1], c[2])
        if not closed[ck] then
            closed[ck] = true
            n = n + 1
            if c[1] == gx and c[2] == gz then found = true break end
            for dx = -1, 1 do for dz = -1, 1 do
                if dx ~= 0 or dz ~= 0 then
                    local nx, nz = c[1] + dx, c[2] + dz
                    if nx >= x0 and nx <= x1 and nz >= z0 and nz <= z1 and not blocked(nx, nz, alt) then
                        local nk = key(nx, nz)
                        local ng = g[ck] + ((dx ~= 0 and dz ~= 0) and 1.4142 or 1)
                        if not g[nk] or ng < g[nk] then
                            g[nk], from[nk] = ng, ck
                            heapPush(open, {nx, nz}, ng + h(nx, nz))
                        end
                    end
                end
            end end
        end
    end
    if not found then return nil, "no route (" .. n .. " cells searched)" end
    -- back out the cells, then keep only the corners that line of sight needs
    local cells = {}
    local k = key(gx, gz)
    while k do
        local cx, cz = k:match("(-?%d+),(-?%d+)")
        table.insert(cells, 1, {(tonumber(cx) + 0.5) * M.CELL, alt, (tonumber(cz) + 0.5) * M.CELL})
        k = from[k]
    end
    cells[#cells] = {b[1], alt, b[3]}
    local out, i = {}, 1
    local cur = {a[1], alt, a[3]}
    while i <= #cells do
        local j = #cells
        while j > i and not clearLine(cur, cells[j], alt) do j = j - 1 end
        out[#out + 1] = cells[j]
        cur = cells[j]
        i = j + 1
    end
    return out, string.format("A* %d cells, %d legs", n, #out)
end

return M

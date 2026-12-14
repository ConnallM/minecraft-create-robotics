-- view.lua: the station's monitor (advanced monitor, text scale 0.5, 2x3 subpixels
-- per cell via gfx.lua). Row 1 = tabs + mode + KILL, last row = latest event.
--
-- Pages (touch a tab):
--   MAP      top-down X/Z, EAST up (the monitor faces east; south is right): the route still
--            to fly (yellow, dotted; orbits as circles with a tangent exit to the next move:
--            the next queued script move, else home), the drone as a chevron (belly direction
--            in a hover, nose in wing flight), the arm pointing at the dock spot (or at the
--            drone it holds), speed / height / heading / fuel / power in the corners.
--            Touch the map to pick a point, then GO / ORBIT / HOLD / X.
--            Auto: zoomed to keep the drone, the arm and the route in frame.
--            + / - zoom by hand, C back to auto.
--   PROFILE  distance along the route vs height: obstacles near the route
--            (terrain), planned height, actual track, the drone.
--   FLIGHT   mode/phase/status, speeds, attitude, prop rpm (cmd vs actual), elevons,
--            optical ranges, link, loop timing, learned model.
--   DOCK     head-on view of the drone against the dock spot (3 blocks each way), coloured
--            by distance (red far .. yellow .. lime in position, green latched), the distance
--            over the last 30 s, readiness, arm state, connector state.
local gfx = require("gfx")
local W = {}

W.page = "map"
W.zoom = 1.0          -- blocks per pixel on the map
W.auto = true         -- zoom to keep the drone and the dock point (the arm) in frame
W.center = nil        -- nil = follow (auto: between drone and arm, else the drone); else {x, z}
W.pick = nil          -- {x, z} picked on the map, waiting for GO/ORBIT/HOLD
W.killArm = nil       -- os.clock() of the first KILL touch (second within 3 s kills)
W.buttons = {}        -- {x1, x2, y, action}

local mon, g, CW, CH
local PAGES = {"map", "profile", "flight", "dock"}
local MODE_COL = {DOCKED = colors.gray, PRELAUNCH = colors.orange, LAUNCH = colors.orange, HOLD = colors.lime,
    GOTO = colors.lightBlue, ORBIT = colors.purple, DOCKHOLD = colors.green, LATCHED = colors.green,
    DESCEND = colors.yellow, KILL = colors.red}

function W.init(m)
    mon = m
    if not mon then return false end
    pcall(mon.setTextScale, 0.5)
    CW, CH = mon.getSize()
    g = gfx.new(CW, CH)
    mon.setBackgroundColor(colors.black)
    mon.clear()
    return true
end

local function fmt(v, f) return v and string.format(f or "%.1f", v) or "-" end
local function button(x, y, label, fg, bg, action)
    g:text(x, y, label, fg, bg)
    W.buttons[#W.buttons + 1] = {x1 = x, x2 = x + #label - 1, y = y, action = action}
    return x + #label + 1
end

-- ---------------------------------------------------------------- map
-- Only what matters for flying it: the route still to fly (yellow, dotted), orbits as circles
-- with a smooth (tangent) exit to whatever comes next, the drone as a chevron pointing the way
-- it faces (the belly in a hover, the nose in wing flight), the arm with its boom pointing at
-- the dock spot (or at the drone while it holds it), and a few numbers in the corners.
local ROUTE, ARMC = colors.yellow, colors.lightBlue

local function mapArea() return 0, 3, CW * 2 - 1, (CH - 1) * 3 - 1 end   -- pixel box (rows 2..CH-1)

local function dockOf(S)
    local t = S.tele
    local h = (t and t.home) or S.home
    return h and h.dock, h and h.belly
end

-- compass degrees (0 N, 90 E) -> world (dx, dz)
local function compass(deg) local r = math.rad(deg) return math.sin(r), -math.cos(r) end
local function compassName(deg)
    return ({"N", "NE", "E", "SE", "S", "SW", "W", "NW"})[math.floor(((deg % 360) + 22.5) / 45) % 8 + 1]
end
local function dist2(a, b) return math.sqrt((a[1] - b[1]) ^ 2 + (a[2] - b[2]) ^ 2) end

local ATTACHED = {DOCKED = true, PRELAUNCH = true, LATCHED = true, PARKED = true}
local AIRBORNE = {LAUNCH = true, HOLD = true, GOTO = true, ORBIT = true, DOCKHOLD = true, DESCEND = true}

-- ---- the route, in world (x, z): {lines = {{a, b}...}, circles = {{c, r}...}, goal = {x, z}, togo = blocks}
-- Built fresh every frame from the drone's telemetry, its plan and the moves still queued in a
-- remote script, so a new command, a cancelled orbit or a new orbit shows at once.
local function tangentExit(o, dest)
    -- the point where a drone going round o (direction o.dir) leaves along a tangent toward dest
    local cx, cz, r = o.c[1], o.c[3], o.r
    local dx, dz = dest[1] - cx, dest[2] - cz
    local d = math.sqrt(dx * dx + dz * dz)
    if d <= r + 0.5 then
        if d < 1e-6 then return {cx + r, cz} end
        return {cx + dx / d * r, cz + dz / d * r}
    end
    local th, al = math.atan2(dz, dx), math.acos(r / d)
    local best
    for _, a in ipairs({th + al, th - al}) do
        local rx, rz = math.cos(a), math.sin(a)
        local px, pz = cx + rx * r, cz + rz * r
        local tx, tz = -rz * (o.dir or 1), rx * (o.dir or 1)       -- direction of travel (nav.lua)
        if (dest[1] - px) * tx + (dest[2] - pz) * tz > 0 then best = {px, pz} end
    end
    return best or {cx + dx / d * r, cz + dz / d * r}
end

local function buildRoute(S)
    local t = S.tele or {}
    local R = {lines = {}, circles = {}, togo = 0}
    if not t.p then return R end
    local dock, belly = dockOf(S)
    local cur = {pt = {t.p[1], t.p[3]}}           -- where the drone will be: a point or an orbit
    local counting = true                          -- still on the current leg (distance to go)
    local function seg(a, b)
        R.lines[#R.lines + 1] = {a, b}
        if counting then R.togo = R.togo + dist2(a, b) end
    end
    local function goTo(p)
        local a = cur.orbit and tangentExit(cur.orbit, p) or cur.pt
        seg(a, p)
        cur = {pt = p}
    end
    local function orbit(o)
        local c = {o.c[1], o.c[3]}
        if cur.orbit then
            -- orbit to orbit: leave toward the new circle's nearest point
            local d = dist2(cur.orbit.c and {cur.orbit.c[1], cur.orbit.c[3]} or c, c)
            local from = {cur.orbit.c[1], cur.orbit.c[3]}
            local e = d > 1e-6 and {c[1] + (from[1] - c[1]) / d * o.r, c[2] + (from[2] - c[2]) / d * o.r} or {c[1] + o.r, c[2]}
            goTo(e)
        elseif dist2(cur.pt, c) > 1e-6 then
            local d = dist2(cur.pt, c)
            local e = {c[1] + (cur.pt[1] - c[1]) / d * o.r, c[2] + (cur.pt[2] - c[2]) / d * o.r}
            if math.abs(d - o.r) > 1 then goTo(e) end
        end
        R.circles[#R.circles + 1] = {o.c[1], o.c[3], o.r}
        cur = {orbit = o}
    end
    local function home()
        if not dock then return end
        local bx, bz = compass(belly or 0)
        goTo({dock[1] - bx * 12, dock[3] - bz * 12})      -- the approach point (nav.lua rth)
        goTo({dock[1], dock[3]})
    end

    -- the leg being flown (or waiting for launch)
    local m = t.mode
    if m == "ORBIT" and t.orbit then
        orbit(t.orbit)
    elseif m == "DOCKHOLD" and dock then
        goTo({dock[1], dock[3]})
    elseif t.goal and (m == "GOTO" or (ATTACHED[m] and m ~= "PARKED") or m == "LAUNCH") then
        local g = {t.goal[1], t.goal[3]}
        local pl = S.plan
        if m == "GOTO" and pl and pl.goal and dist2({pl.goal[1], pl.goal[3]}, g) < 1 and pl.path and #pl.path > 0 then
            -- the waypoints still ahead: everything after the plan segment nearest the drone
            local pts = {}
            if pl.from then pts[1] = {pl.from[1], pl.from[3]} end
            for _, q in ipairs(pl.path) do pts[#pts + 1] = {q[1], q[3]} end
            pts[#pts + 1] = g
            local bestI, bestD = 1, 1e18
            for i = 1, #pts - 1 do
                local a, b = pts[i], pts[i + 1]
                local ex, ez = b[1] - a[1], b[2] - a[2]
                local L2 = ex * ex + ez * ez
                local u = L2 > 0 and math.max(0, math.min(1, ((cur.pt[1] - a[1]) * ex + (cur.pt[2] - a[2]) * ez) / L2)) or 0
                local d = (cur.pt[1] - a[1] - ex * u) ^ 2 + (cur.pt[2] - a[2] - ez * u) ^ 2
                if d < bestD then bestD, bestI = d, i end
            end
            for i = bestI + 1, #pts do goTo(pts[i]) end
        else
            goTo(g)
        end
        if t.orbit and t.after == "ORBIT" then orbit(t.orbit)       -- the circle marks the goal
        elseif t.after == "DOCKHOLD" and dock then goTo({dock[1], dock[3]})
        else R.goal = g end
    end
    counting = false

    -- then the moves still queued in a remote script
    local queued = false
    local sc = S.script
    if sc and sc.lines then
        for i = sc.i + 1, #sc.lines do
            local w = {}
            for a in sc.lines[i]:gmatch("%S+") do w[#w + 1] = a end
            local c, n = (w[1] or ""):lower(), function(k) return tonumber(w[k]) end
            if c == "goto" and n(2) and n(3) then goTo(n(4) and {n(2), n(4)} or {n(2), n(3)}) queued = true
            elseif c == "fly" and n(2) and n(3) then goTo({n(2), n(3)}) queued = true
            elseif c == "orbit" and n(2) and n(3) then
                orbit({c = {n(2), 0, n(3)}, r = n(4) or 24, dir = 1}) queued = true
            elseif c == "rth" or c == "home" or c == "recover" or c == "dock" then home() queued = true break
            elseif c == "hold" or c == "hover" or c == "kill" or c == "descend" then break end
        end
    end
    -- an orbit goes on until told otherwise; that is nearly always back to the arm
    if not queued and cur.orbit and AIRBORNE[m] then home() end
    return R
end

-- ---- view: auto = everything that matters in frame (drone, arm, route); power-of-2 zoom
local function mapCenter(S, R)
    if W.center then return W.center[1], W.center[2] end
    local t, dock = S.tele, dockOf(S)
    local x0, z0, x1, z1 = 1e18, 1e18, -1e18, -1e18
    local function add(x, z, r)
        r = r or 0
        if x - r < x0 then x0 = x - r end if x + r > x1 then x1 = x + r end
        if z - r < z0 then z0 = z - r end if z + r > z1 then z1 = z + r end
    end
    if t and t.p then add(t.p[1], t.p[3]) end
    if W.auto then
        if dock then add(dock[1], dock[3], 6) end
        for _, l in ipairs(R.lines) do add(l[1][1], l[1][2]) add(l[2][1], l[2][2]) end
        for _, c in ipairs(R.circles) do add(c[1], c[2], c[3]) end
    end
    if x0 > x1 then return 0, 0 end
    return (x0 + x1) / 2, (z0 + z1) / 2, x1 - x0, z1 - z0
end

local function autoZoom(S, R)
    if not (W.auto and W.center == nil) then return end
    local _, _, sx, sz = mapCenter(S, R)
    if not sx then return end
    local x0, y0, x1, y1 = mapArea()
    -- east up: world x runs up the screen, z across. Leave room for the corner text.
    local need = math.max(sz / (0.75 * (x1 - x0)), sx / (0.7 * (y1 - y0)))
    local z = 0.25
    while z < need and z < 64 do z = z * 2 end
    W.zoom = z
end

-- east up, south right: screen right = world +z, screen up = world +x
local VIEW = {cx = 0, cz = 0}
local function toPx(x, z)
    local x0, y0, x1, y1 = mapArea()
    return (x0 + x1) / 2 + (z - VIEW.cz) / W.zoom, (y0 + y1) / 2 - (x - VIEW.cx) / W.zoom
end
local function fromPx(px, py)
    local x0, y0, x1, y1 = mapArea()
    return VIEW.cx - (py - (y0 + y1) / 2) * W.zoom, VIEW.cz + (px - (x0 + x1) / 2) * W.zoom
end
-- a world direction (dx, dz) as a screen direction
local function dirPx(dx, dz) return dz, -dx end

-- dotted polyline in PIXELS: a 2-on / 2-off pattern that carries on across corners
local function dotted(pts, col, phase)
    phase = phase or 0
    for i = 1, #pts - 1 do
        local a, b = pts[i], pts[i + 1]
        local L = math.sqrt((b[1] - a[1]) ^ 2 + (b[2] - a[2]) ^ 2)
        if L > 4000 then L = 4000 end
        local n = math.max(1, math.floor(L * 2))
        for k = 0, n - 1 do
            local s = phase + k * 0.5
            if s % 5 < 2.5 then
                local u = k / n
                local x, y = a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u
                local hl = VIEW.hole
                -- keep clear of the drone's chevron (a cell holds only 2 colours)
                if not hl or (x - hl[1]) ^ 2 + (y - hl[2]) ^ 2 > hl[3] * hl[3] then g:pixel(x, y, col) end
            end
        end
        phase = phase + L
    end
    return phase
end

local function drawRoute(R)
    for _, l in ipairs(R.lines) do
        local ax, ay = toPx(l[1][1], l[1][2])
        local bx, by = toPx(l[2][1], l[2][2])
        dotted({{ax, ay}, {bx, by}}, ROUTE)
    end
    for _, c in ipairs(R.circles) do
        local cx, cy = toPx(c[1], c[2])
        local r = c[3] / W.zoom
        local n = math.max(24, math.min(240, math.floor(r * 1.5)))
        local pts = {}
        for i = 0, n do
            local a = i / n * 2 * math.pi
            pts[#pts + 1] = {cx + math.cos(a) * r, cy + math.sin(a) * r}
        end
        dotted(pts, ROUTE)
        g:pixel(cx, cy, ROUTE)                 -- the centre
    end
    if R.goal then
        local gx, gy = toPx(R.goal[1], R.goal[2])
        g:ellipse(gx, gy, 4, 4, ROUTE)
    end
end

-- the drone: a filled chevron, tip toward (ux, uy) on screen
local function chevron(px, py, ux, uy, col)
    local L, Wd = 7, 5
    local vx, vy = -uy, ux
    local function P(f, s) return {px + ux * f + vx * s, py + uy * f + vy * s} end
    g:poly({P(L, 0), P(-L, Wd), P(-L * 0.3, 0), P(-L, -Wd)}, col)
end

-- the arm: a base on the belly side, a boom pointing at the spot it docks/launches at, a claw
local function armIcon(px, py, ux, uy, gap)
    -- (ux, uy) = screen direction from the spot toward the arm base; gap = room left at the spot
    gap = gap or 4
    local vx, vy = -uy, ux
    local bx, by = px + ux * (gap + 8), py + uy * (gap + 8)
    g:poly({{bx - 2, by - 2}, {bx + 2.5, by - 2}, {bx + 2.5, by + 2.5}, {bx - 2, by + 2.5}}, ARMC)
    local tx, ty = px + ux * gap, py + uy * gap            -- the claw sits just short of the spot
    g:line(bx, by, tx, ty, ARMC)
    g:line(tx + vx * 3, ty + vy * 3, tx - vx * 3, ty - vy * 3, ARMC)
    g:line(tx + vx * 3, ty + vy * 3, tx + vx * 3 - ux * 2, ty + vy * 3 - uy * 2, ARMC)
    g:line(tx - vx * 3, ty - vy * 3, tx - vx * 3 - ux * 2, ty - vy * 3 - uy * 2, ARMC)
    return bx, by
end

local function cross(x, y, col, r)
    r = r or 2
    g:line(x - r, y - r, x + r, y + r, col) g:line(x - r, y + r, x + r, y - r, col)
end

local function pctCol(v, lo, mid)
    if not v then return colors.gray end
    return v < lo and colors.red or v < mid and colors.orange or colors.lime
end

local function drawMap(S)
    local t = S.tele or {}
    local x0, y0, x1, y1 = mapArea()
    local R = buildRoute(S)
    autoZoom(S, R)
    VIEW.cx, VIEW.cz = mapCenter(S, R)
    VIEW.hole = nil
    if t.p then local hx, hy = toPx(t.p[1], t.p[3]) VIEW.hole = {hx, hy, 10} end
    g:setClip(x0, y0, x1, y1)
    drawRoute(R)
    -- the arm: pointing at the drone it holds, else at the dock spot it will catch it at
    local dock, hbelly = dockOf(S)
    local held = t.p and t.belly and (t.conn or ATTACHED[t.mode]) and t.mode ~= "PARKED"
    local spot, sb = nil, nil
    if held then spot, sb = t.p, t.belly elseif dock then spot, sb = dock, hbelly end
    local armBase
    if spot then
        local px, py = toPx(spot[1], spot[3])
        local dx, dz = compass(sb or 0)
        local ux, uy = dirPx(dx, dz)
        if not held then g:pixel(px, py, ARMC) end
        armBase = {armIcon(px, py, ux, uy, held and 9 or 4)}
    end
    -- the drone
    local face
    if t.p then
        local px, py = toPx(t.p[1], t.p[3])
        local hover = (t.pitch or 90) >= 45
        face = hover and t.belly or t.heading
        local dx, dz = compass(face or 0)
        local ux, uy = dirPx(dx, dz)
        chevron(px, py, ux, uy, t.mode == "KILL" and colors.red or colors.white)
    end
    if W.pick then
        local px, py = toPx(W.pick[1], W.pick[2])
        cross(px, py, colors.magenta, 3)
    end
    g:setClip()

    -- compass letters at the edges (east is up: the monitor faces east)
    local my = math.floor((CH + 1) / 2)
    g:text(math.floor(CW / 2), 2, "E", colors.gray)
    g:text(1, my, "N", colors.gray)
    g:text(CW, my, "S", colors.gray)
    g:text(math.floor(CW / 2), CH - 1, "W", colors.gray)
    if armBase then
        local ax, ay = math.floor(armBase[1] / 2) + 3, math.floor(armBase[2] / 3) + 1
        if ay > 2 and ay < CH - 2 and ax < CW - 4 then g:text(ax, ay, "ARM", ARMC) end
    end

    -- top left: speed, height, facing
    local function kv(x, y, k, v, col) g:text(x, y, k, colors.lightGray) g:text(x + #k + 1, y, v, col or colors.white) end
    kv(2, 2, "SPD", t.speed and string.format("%4.1f b/s", t.speed) or "-")
    kv(2, 3, "ALT", t.p and string.format("%4.0f  %+.1f", t.p[2], t.v and t.v[2] or 0) or "-")
    kv(2, 4, "HDG", face and string.format("%03.0f %s%s", face, compassName(face), (t.pitch or 90) >= 45 and " belly" or "") or "-")
    -- top right: fuel and power
    local st = t.stress or {}
    local gen = st.gen or (st.cap and st.capMax and st.capMax > 0 and st.cap / st.capMax)
    local function pct(v) return v and string.format("%3.0f%%", v * 100) or "  ?" end
    kv(CW - 9, 2, "FUEL", pct(t.fuelFrac), pctCol(t.fuelFrac, 0.1, 0.25))
    kv(CW - 9, 3, "PWR ", pct(gen), pctCol(gen, 0.25, 0.5))
    if st.over then g:text(CW - 10, 4, "OVERSTRESS", colors.red) end

    -- bottom left: what it is doing, how far to go
    if W.pick then
        local y = CH - 1
        local x = 2
        g:text(x, y - 1, string.format("pick %.0f %.0f", W.pick[1], W.pick[2]), colors.magenta)
        x = button(x, y, " GO ", colors.black, colors.lime, {cmd = string.format("goto %.0f %.0f", W.pick[1], W.pick[2])})
        x = button(x, y, " ORBIT ", colors.black, colors.purple, {cmd = string.format("orbit %.0f %.0f", W.pick[1], W.pick[2])})
        x = button(x, y, " HOLD HERE ", colors.black, colors.green, {cmd = "hold"})
        button(x, y, " X ", colors.white, colors.red, {unpick = true})
    else
        local m = (S.teleAge or 99) > 2 and "NO LINK" or (t.mode or "?")
        g:text(2, CH - 2, m .. (t.phase and (" " .. t.phase) or ""), (S.teleAge or 99) > 2 and colors.red or (MODE_COL[t.mode] or colors.white))
        local info
        if t.mode == "ORBIT" and t.orbit and t.p then
            info = string.format("orbit r %.0f round %.0f %.0f", t.orbit.r, t.orbit.c[1], t.orbit.c[3])
        elseif R.togo > 0.5 then
            local sp = math.max(t.speed or 0, 1)
            info = string.format("%.0f blk to go  ~%.0f s", R.togo, R.togo / sp)
        elseif t.mode == "HOLD" then info = "holding" end
        if info then g:text(2, CH - 1, info, colors.white) end
    end

    -- bottom right: scale bar + zoom buttons
    local L = 1
    for _, v in ipairs({1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000}) do if v / W.zoom <= 36 then L = v end end
    local lab = string.format("%d blk", L)
    local barPx = L / W.zoom
    local bxr = (CW - 1) * 2
    local by = (CH - 3) * 3 + 1
    g:line(bxr - barPx, by, bxr, by, colors.lightGray)
    g:line(bxr - barPx, by - 1, bxr - barPx, by + 1, colors.lightGray)
    g:line(bxr, by - 1, bxr, by + 1, colors.lightGray)
    g:text(math.floor((bxr - barPx) / 2) - #lab, CH - 2, lab, colors.lightGray)
    local bx2 = CW - 11
    g:text(bx2 - 5, CH - 1, W.center and "fixed" or W.auto and " auto" or "", colors.gray)
    button(bx2, CH - 1, " + ", colors.black, colors.lightGray, {zoom = 0.5})
    button(bx2 + 4, CH - 1, " - ", colors.black, colors.lightGray, {zoom = 2})
    button(bx2 + 8, CH - 1, " C ", colors.black, colors.lightGray, {follow = true})
end

-- ---------------------------------------------------------------- profile
-- distance along a polyline of the point nearest p (and the distance off it)
local function along(pts, p)
    local best, bestD, acc = 0, 1e18, 0
    for i = 1, #pts - 1 do
        local a, b = pts[i], pts[i + 1]
        local ex, ez = b[1] - a[1], b[3] - a[3]
        local L2 = ex * ex + ez * ez
        local L = math.sqrt(L2)
        local u = L2 > 0 and math.max(0, math.min(1, ((p[1] - a[1]) * ex + (p[3] - a[3]) * ez) / L2)) or 0
        local qx, qz = a[1] + ex * u, a[3] + ez * u
        local d = (p[1] - qx) ^ 2 + (p[3] - qz) ^ 2
        if d < bestD then bestD, best = d, acc + u * L end
        acc = acc + L
    end
    return best, math.sqrt(bestD), acc
end

local function drawProfile(S)
    local t = S.tele or {}
    local pl = S.plan
    local x0, y0, x1, y1 = mapArea()
    x0, x1, y0, y1 = x0 + 8, x1 - 2, y0 + 6, y1 - 2
    local pts = {}
    if pl and pl.goal then
        if pl.from then pts[1] = pl.from end
        for _, p in ipairs(pl.path or {}) do pts[#pts + 1] = p end
        pts[#pts + 1] = pl.goal
    end
    if #pts < 2 then
        g:text(3, 4, "No route: the profile shows the current GOTO leg.", colors.lightGray)
        return
    end
    local _, _, total = along(pts, pts[1])
    total = math.max(total, 10)
    -- height range from the route, obstacles near it and the track
    local lo, hi = 1e9, -1e9
    local function rng(y) if y < lo then lo = y end if y > hi then hi = y end end
    for _, p in ipairs(pts) do rng(p[2] or pl.alt or 0) end
    local near = {}
    for _, o in pairs(S.obs) do
        local d, off = along(pts, o)
        if off < 6 then near[#near + 1] = {d, o[2]} rng(o[2]) end
    end
    for _, p in ipairs(S.trail) do if p.leg == S.planVersion then rng(p[2]) end end
    if t.p then rng(t.p[2]) end
    lo, hi = math.floor(lo - 4), math.ceil(hi + 4)
    local function P(d, y) return x0 + (x1 - x0) * d / total, y1 - (y1 - y0) * (y - lo) / math.max(1, hi - lo) end
    -- axes
    g:line(x0, y1, x1, y1, colors.gray)
    g:line(x0, y0, x0, y1, colors.gray)
    g:text(1, 3, string.format("%d", hi), colors.lightGray)
    g:text(1, CH - 2, string.format("%d", lo), colors.lightGray)
    g:text(CW - 8, CH - 1, string.format("%.0f blk", total), colors.lightGray)
    -- terrain/obstacles under the route
    for _, n in ipairs(near) do
        local px, py = P(n[1], n[2])
        g:line(px, py, px, y1, colors.brown)
    end
    -- planned height
    local acc, lx, ly = 0, nil, nil
    for i, p in ipairs(pts) do
        if i > 1 then acc = acc + math.sqrt((p[1] - pts[i - 1][1]) ^ 2 + (p[3] - pts[i - 1][3]) ^ 2) end
        local px, py = P(acc, p[2] or pl.alt or lo)
        if lx then g:line(lx, ly, px, py, colors.yellow) end
        lx, ly = px, py
    end
    -- actual track on this leg
    lx = nil
    for _, p in ipairs(S.trail) do
        if p.leg == S.planVersion then
            local d = along(pts, p)
            local px, py = P(d, p[2])
            if lx then g:line(lx, ly, px, py, MODE_COL[p.m] or colors.white) end
            lx, ly = px, py
        end
    end
    if t.p then
        local d = along(pts, t.p)
        local px, py = P(d, t.p[2])
        g:ellipse(px, py, 2, 2, colors.white)
    end
    g:text(3, 2, string.format("route %.0f blocks, cruise alt %s", total, fmt(pl.alt, "%.0f")), colors.white)
end

-- ---------------------------------------------------------------- flight
local function bar(x, y, w, v, vmax, col, signed)
    g:fill(x, y, w, colors.gray)
    if not v then return end
    if signed then
        local mid = x + math.floor(w / 2)
        local n = math.floor(math.min(1, math.abs(v) / vmax) * w / 2 + 0.5)
        if v >= 0 then g:fill(mid, y, n, col) else g:fill(mid - n, y, n, col) end
        g:text(mid, y, "|", colors.white, (n > 0 and v >= 0) and col or colors.gray)
    else
        g:fill(x, y, math.min(w, math.max(0, v / vmax * w)), col)
    end
end

local function drawFlight(S)
    local t = S.tele or {}
    local y = 3
    local function line(label, text, col)
        g:text(2, y, label, colors.lightGray) g:text(14, y, text, col or colors.white) y = y + 1
    end
    line("mode", string.format("%s %s", t.mode or "?", t.phase or ""), MODE_COL[t.mode])
    line("status", (t.status or ""):sub(1, CW - 15))
    line("ready", t.ready and "yes" or "no", t.ready and colors.lime or colors.gray)
    y = y + 1
    line("speed", fmt(t.speed) .. " b/s")
    line("climb", t.v and fmt(t.v[2]) .. " b/s" or "-")
    line("height", t.p and fmt(t.p[2], "%.1f") or "-")
    line("pitch", fmt(t.pitch, "%.0f") .. " deg  (90 = nose up)")
    line("heading", fmt(t.heading, "%.0f") .. "  belly " .. fmt(t.belly, "%.0f"))
    if t.vcmd then line("v cmd", string.format("%.1f %.1f %.1f", t.vcmd[1], t.vcmd[2], t.vcmd[3])) end
    line("att err", fmt(t.att, "%.1f") .. " deg   pred err " .. fmt(S.predErr, "%.1f"))
    y = y + 1
    for i = 1, 2 do
        g:text(2, y, "prop " .. i, colors.lightGray)
        bar(14, y, 20, t.rot and t.rot[i], 256, colors.orange)
        g:text(36, y, string.format("%s / %s rpm", fmt(t.rot and t.rot[i], "%.0f"), fmt(t.rpm and t.rpm[i], "%.0f")), colors.white)
        y = y + 1
    end
    for i = 1, 2 do
        g:text(2, y, "elevon " .. i, colors.lightGray)
        bar(14, y, 20, t.elm and t.elm[i], 30, colors.lightBlue, true)
        g:text(36, y, string.format("%s / %s deg", fmt(t.elm and t.elm[i], "%.0f"), fmt(t.el and t.el[i], "%.0f")), colors.white)
        y = y + 1
    end
    y = y + 1
    local s = t.sens or {}
    for _, k in ipairs({"fwd_left", "fwd_nose", "fwd_right", "down"}) do
        g:text(2, y, k, colors.lightGray)
        local v = s[k]
        bar(14, y, 20, v, 64, (v and v < 12) and colors.red or colors.green)
        g:text(36, y, v and string.format("%.1f", v) or "clear", colors.white)
        y = y + 1
    end
    y = y + 1
    line("link", string.format("drone heard %s s ago, it heard us %s s ago", fmt(S.teleAge, "%.1f"), fmt(t.link, "%.1f")),
        (S.teleAge or 99) > 2 and colors.red or colors.white)
    line("loop", string.format("%s ms/tick, %s late ticks", fmt(t.tickMs, "%.0f"), fmt(t.late, "%d")))
    -- power: bar + percent. Generation = capacity / every engine (2048 SU each); use = load / capacity
    local st = t.stress or {}
    local function pct(v) return v and string.format("%3.0f%%", v * 100) or "  ?" end
    local gen = st.gen or (st.cap and st.capMax and st.capMax > 0 and st.cap / st.capMax)
    local use = st.use or (st.load and st.cap and st.cap > 0 and st.load / st.cap)
    g:text(2, y, "generation", colors.lightGray)
    bar(14, y, 20, gen, 1, (gen and gen < 0.5) and colors.orange or colors.yellow)
    g:text(36, y, string.format("%s  %s / %s SU  %s/%s engines", pct(gen), fmt(st.cap, "%.0f"), fmt(st.capMax, "%.0f"),
        fmt(t.lit, "%d"), fmt(t.engines, "%d")), colors.white)
    y = y + 1
    local hot = st.over or (use and use > 0.85)
    g:text(2, y, "stress use", colors.lightGray)
    bar(14, y, 20, use, 1, hot and colors.red or colors.green)
    g:text(36, y, string.format("%s  %s SU, props max %s rpm%s", pct(use), fmt(st.load, "%.0f"),
        fmt(st.propMax, "%.0f"), st.over and "  OVERSTRESSED" or ""), hot and colors.red or colors.white)
    y = y + 1
    local ff = t.fuelFrac
    g:text(2, y, "fuel", colors.lightGray)
    bar(14, y, 20, ff, 1, (ff and ff < 0.1) and colors.red or (ff and ff < 0.25) and colors.orange or colors.lime)
    g:text(36, y, string.format("%s  %s s (+engines %s s), %s items stored", pct(ff), fmt(t.fuel, "%.0f"),
        fmt(t.fuelAll, "%.0f"), fmt(t.fuelItems, "%d")), (t.fuel and t.fuel < 300) and colors.orange or colors.white)
    y = y + 1
    line("model", string.format("kT %s kA %s  learned cT %s cA %s  %s", fmt(t.kT, "%.2f"), fmt(t.kA, "%.2f"),
        fmt(t.cT, "%.2f"), fmt(t.cA, "%.2f"), t.learn and "learning" or "fixed"))
    -- attitude: the nose in side view (right half of the screen)
    local cx, cy = CW * 2 - 30, 30
    if cx > 120 and t.pitch then
        g:ellipse(cx, cy, 20, 20, colors.gray)
        g:line(cx - 22, cy, cx + 22, cy, colors.brown)
        local a = math.rad(t.pitch)
        g:line(cx, cy, cx + math.cos(a) * 18, cy - math.sin(a) * 18, colors.white)
        g:text(math.floor(cx / 2) - 2, math.floor((cy + 24) / 3), "nose", colors.lightGray)
    end
end

-- ---------------------------------------------------------------- dock
-- One head-on view: from behind the drone looking along the approach at the arm. The cross in
-- the middle is the dock spot; the drone's dot sits where it is left/right and up/down of it and
-- grows as it closes in. Colour = how far it is (all three axes): red far, orange, yellow, lime
-- in position, green latched. Underneath, the distance over the last 30 s.
local DOCK_TOL = 0.25
local function distCol(d, latched)
    if latched then return colors.green end
    if not d then return colors.gray end
    return d < DOCK_TOL and colors.lime or d < 1 and colors.yellow or d < 3 and colors.orange or colors.red
end

local function drawDock(S)
    local t = S.tele or {}
    local dock, belly = dockOf(S)
    if not dock then
        g:text(3, 4, "No dock point (setdock on the drone while it sits on the arm).", colors.lightGray)
        return
    end
    local latched = t.conn and true or false
    -- approach frame: f = toward the arm (the belly at the dock), right = f x up, up
    local fx, fz = compass(belly or 0)
    local rx, rz = -fz, fx
    local rel = t.p and {t.p[1] - dock[1], t.p[2] - dock[2], t.p[3] - dock[3]}
    local dist, ahead, side, up
    if rel then
        dist = math.sqrt(rel[1] ^ 2 + rel[2] ^ 2 + rel[3] ^ 2)
        ahead = -(rel[1] * fx + rel[3] * fz)            -- still to come in (+ = short of the spot)
        side = rel[1] * rx + rel[3] * rz                 -- + = right of it (as seen from behind)
        up = rel[2]
    end
    local col = distCol(dist, latched)

    -- layout: view top left, numbers top right, distance graph along the bottom
    local graphRows = math.max(6, math.floor(CH * 0.28))
    local vTop, vBot = 2, CH - graphRows - 1                 -- rows of the view
    local PW = CW * 2
    local vw = math.floor(PW * 0.58)
    local py0, py1 = (vTop - 1) * 3 + 2, vBot * 3 - 1
    local cx, cy = math.floor(vw / 2), math.floor((py0 + py1) / 2)
    local half = math.min(vw / 2, (py1 - py0) / 2) - 3
    local RANGE = 3                                           -- blocks from the middle to the edge
    local sc = half / RANGE
    g:setClip(0, py0, vw, py1)
    -- frame: cross hairs, 1-block ring, the tolerance ring in green
    g:line(cx - half, cy, cx + half, cy, colors.gray, true)
    g:line(cx, cy - half, cx, cy + half, colors.gray, true)
    g:ellipse(cx, cy, sc, sc, colors.gray, true)
    g:ellipse(cx, cy, 2 * sc, 2 * sc, colors.gray, true)
    g:ellipse(cx, cy, math.max(2, DOCK_TOL * sc), math.max(2, DOCK_TOL * sc), colors.green)
    if rel then
        local ox, oy = side * sc, -up * sc
        local off = math.sqrt(ox * ox + oy * oy)
        local lim = half - 2
        if off > lim then
            -- off the edge: an arrow on the rim pointing the way to it
            local ux, uy = ox / off, oy / off
            local ex, ey = cx + ux * lim, cy + uy * lim
            g:poly({{ex + ux * 3, ey + uy * 3}, {ex - ux * 3 - uy * 3, ey - uy * 3 + ux * 3},
                    {ex - ux * 3 + uy * 3, ey - uy * 3 - ux * 3}}, col)
        else
            -- closer = bigger, like something coming at you
            local r = math.max(2.5, math.min(half * 0.3, 2.5 + 9 / (1 + math.max(0, ahead or 0))))
            g:disc(cx + ox, cy + oy, r, col)
        end
    end
    g:setClip()
    g:text(2, vTop, "HEAD-ON  (from behind the drone)", colors.lightGray)
    g:text(math.floor((cx + sc) / 2) + 1, math.floor(cy / 3) + 1, "1", colors.gray)
    g:text(math.floor((cx + 2 * sc) / 2) + 1, math.floor(cy / 3) + 1, "2", colors.gray)

    -- numbers
    local x = math.floor(vw / 2) + 3
    local y = 3
    local headline = latched and "LATCHED" or (dist and dist < DOCK_TOL and (t.ready and "IN POSITION" or "SETTLING"))
        or (dist and dist < 3 and "CLOSING") or (dist and "FAR") or "NO POSITION"
    g:text(x, y, headline, colors.black, col) y = y + 2
    local function line(k, v, c) g:text(x, y, k, colors.lightGray) g:text(x + 12, y, v, c or colors.white) y = y + 1 end
    line("distance", dist and string.format("%.2f blk", dist) or "-", col)
    line("to come in", ahead and string.format("%+.2f", ahead) or "-")
    line(side and (side >= 0 and "right" or "left") or "left/right", side and string.format("%.2f", math.abs(side)) or "-")
    line(up and (up >= 0 and "high" or "low") or "up/down", up and string.format("%.2f", math.abs(up)) or "-")
    line("drift", t.v and string.format("%.2f b/s", math.sqrt(t.v[1] ^ 2 + t.v[2] ^ 2 + t.v[3] ^ 2)) or "-")
    y = y + 1
    line("drone", (t.mode or "?") .. (t.ready and " steady" or ""), MODE_COL[t.mode])
    line("connector", latched and "LATCHED" or (t.connOn and "on, open" or "off"), latched and colors.green or colors.white)
    local A = S.arm
    local armTxt = A.t and (os.clock() - A.t < 3 and ((A.holding and "holding" or A.busy and "moving" or "idle")
        .. (A.powered == false and ", power off" or "")) or "LOST") or "not heard"
    line("arm", armTxt, (A.t and os.clock() - A.t < 3) and (A.holding and colors.green or colors.white) or colors.red)
    if S.job then line("job", (S.job.name .. ": " .. (S.job.step or "")):sub(1, CW - x - 12)) end

    -- distance over the last 30 s (top of the strip = 3 blocks)
    local hist = S.dockHist
    local sy0, sy1 = (CH - graphRows) * 3 + 2, (CH - 1) * 3 - 1
    g:text(2, CH - graphRows, "distance, last 30 s  (top = 3 blk, green line = in position)", colors.lightGray)
    local gx0, gx1 = 2, PW - 3
    local ty = sy1 - (sy1 - sy0) * DOCK_TOL / 3
    g:line(gx0, ty, gx1, ty, colors.green, true)
    g:line(gx0, sy1, gx1, sy1, colors.gray)
    if #hist > 1 then
        local now = os.clock()
        local lx, ly
        for _, e in ipairs(hist) do
            local px = gx0 + (gx1 - gx0) * (1 - (now - e[1]) / 30)
            local py = sy1 - (sy1 - sy0) * math.min(1, e[2] / 3)
            if lx then g:line(lx, ly, px, py, distCol(e[2], false)) end
            lx, ly = px, py
        end
    end
end

-- ---------------------------------------------------------------- frame
function W.draw(S)
    if not g then return end
    g:clear()
    W.buttons = {}
    local x = 1
    for _, p in ipairs(PAGES) do
        local on = W.page == p
        x = button(x, 1, " " .. p:upper() .. " ", on and colors.black or colors.white, on and colors.white or colors.gray, {page = p})
    end
    local t = S.tele or {}
    local stale = (S.teleAge or 99) > 2
    local m = stale and "NO LINK" or (t.mode or "?")
    g:text(x + 1, 1, m, stale and colors.red or (MODE_COL[t.mode] or colors.white))
    local armed = W.killArm and os.clock() - W.killArm < 3
    local kl = armed and " KILL? " or " KILL "
    button(CW - #kl + 1, 1, kl, colors.white, armed and colors.orange or colors.red, {kill = true})
    if W.page == "map" then drawMap(S)
    elseif W.page == "profile" then drawProfile(S)
    elseif W.page == "flight" then drawFlight(S)
    elseif W.page == "dock" then drawDock(S) end
    local last = S.events[#S.events]
    if last then g:text(1, CH, last:sub(1, CW), colors.lightGray) end
    g:flush(mon)
end

-- touch: returns an action table for station.lua, or nil
function W.touch(S, cx, cy)
    for _, b in ipairs(W.buttons) do
        if cy == b.y and cx >= b.x1 and cx <= b.x2 then
            local a = b.action
            if a.page then W.page = a.page return nil end
            if a.zoom then W.auto = false W.zoom = math.max(0.125, math.min(64, W.zoom * a.zoom)) return nil end
            if a.follow then W.center = nil W.auto = true return nil end
            if a.unpick then W.pick = nil return nil end
            if a.kill then
                if W.killArm and os.clock() - W.killArm < 3 then W.killArm = nil return {cmd = "kill"} end
                W.killArm = os.clock()
                return nil
            end
            if a.cmd then W.pick = nil return a end
        end
    end
    if W.page == "map" and cy > 1 and cy < CH then
        local x, z = fromPx((cx - 1) * 2 + 1, (cy - 1) * 3 + 1)
        W.pick = {x, z}
        if W.center == nil then W.center = {VIEW.cx, VIEW.cz} end   -- hold the view still
    end
    return nil
end

return W

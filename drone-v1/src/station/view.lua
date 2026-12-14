-- view.lua: the station's monitor (advanced monitor, text scale 0.5, 2x3 subpixels
-- per cell via gfx.lua). Row 1 = tabs + mode + KILL, last row = latest event.
--
-- Pages (touch a tab):
--   MAP      top-down X/Z, EAST up (the monitor faces east; south is right): mapped obstacles (shaded by height against the
--            drone), dock point + belly direction, planned route (yellow), predicted
--            path (cyan, dashed), actual track coloured by mode, drone + velocity,
--            goal. Touch the map to pick a point, then GO / ORBIT / HOLD / X.
--            Auto: centred between the drone and the dock point (the arm) and zoomed
--            out to keep both in frame. + / - zoom by hand, C back to auto.
--   PROFILE  distance along the route vs height: obstacles near the route
--            (terrain), planned height, actual track, the drone.
--   FLIGHT   mode/phase/status, speeds, attitude, prop rpm (cmd vs actual), elevons,
--            optical ranges, link, loop timing, learned model.
--   DOCK     drone vs dock point (top and side views, 3 blocks each way), the
--            distance over the last 30 s, readiness, arm state, connector state.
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
local function mapArea() return 0, 3, CW * 2 - 1, (CH - 1) * 3 - 1 end   -- pixel box (rows 2..CH-1)

local function dockOf(S)
    local t = S.tele
    local h = (t and t.home) or S.home
    return h and h.dock
end

local function mapCenter(S)
    if W.center then return W.center[1], W.center[2] end
    local t = S.tele
    local d = dockOf(S)
    if t and t.p and d and W.auto then return (t.p[1] + d[1]) / 2, (t.p[3] + d[3]) / 2 end
    if t and t.p then return t.p[1], t.p[3] end
    if d then return d[1], d[3] end
    return 0, 0
end

-- auto zoom: the smallest power-of-2 blocks/pixel (from 0.5) that keeps the drone and the
-- dock point inside the middle 80% of the map (east up: x runs up the screen, z across)
local function autoZoom(S)
    local t, d = S.tele, dockOf(S)
    if not (W.auto and W.center == nil and t and t.p and d) then return end
    local x0, y0, x1, y1 = mapArea()
    local need = math.max(math.abs(t.p[3] - d[3]) / (0.8 * (x1 - x0)), math.abs(t.p[1] - d[1]) / (0.8 * (y1 - y0)))
    local z = 0.5
    while z < need and z < 64 do z = z * 2 end
    W.zoom = z
end

-- east up, south right: screen right = world +z, screen up = world +x
local function toPx(S, x, z)
    local x0, y0, x1, y1 = mapArea()
    local cx, cz = mapCenter(S)
    return (x0 + x1) / 2 + (z - cz) / W.zoom, (y0 + y1) / 2 - (x - cx) / W.zoom
end
local function fromPx(S, px, py)
    local x0, y0, x1, y1 = mapArea()
    local cx, cz = mapCenter(S)
    return cx - (py - (y0 + y1) / 2) * W.zoom, cz + (px - (x0 + x1) / 2) * W.zoom
end
-- a world direction (dx, dz) as a screen offset
local function dirPx(dx, dz) return dz, -dx end

local function polyline(S, pts, col, dash)
    local lx, ly
    for _, p in ipairs(pts) do
        local x, y = toPx(S, p[1], p[3])
        if lx then g:line(lx, ly, x, y, col, dash) end
        lx, ly = x, y
    end
end

local function cross(x, y, col, r)
    r = r or 2
    g:line(x - r, y - r, x + r, y + r, col) g:line(x - r, y + r, x + r, y - r, col)
end

local function drawMap(S)
    local t = S.tele or {}
    local x0, y0, x1, y1 = mapArea()
    autoZoom(S)
    -- grid: a dot every 16, 64 or 256 blocks
    local step = W.zoom <= 1 and 16 or W.zoom <= 4 and 64 or 256
    local ax, az = fromPx(S, x0, y0)
    local bx, bz = fromPx(S, x1, y1)
    if ax > bx then ax, bx = bx, ax end
    if az > bz then az, bz = bz, az end
    if (bx - ax) / step < 40 and (bz - az) / step < 60 then
        for gx = math.floor(ax / step) * step, bx, step do
            for gz = math.floor(az / step) * step, bz, step do
                local px, py = toPx(S, gx, gz)
                g:pixel(px, py, colors.gray)
            end
        end
    end
    -- obstacles: shaded by height against the drone (red = above it)
    local dy = t.p and t.p[2] or 1e9
    for _, o in pairs(S.obs) do
        local px, py = toPx(S, o[1], o[3])
        if px >= x0 and px <= x1 and py >= y0 and py <= y1 then
            local c = colors.gray
            if o[2] > dy - 2 then c = colors.red elseif o[2] > dy - 8 then c = colors.orange end
            g:pixel(px, py, c)
            if W.zoom < 0.5 then g:pixel(px + 1, py, c) g:pixel(px, py + 1, c) g:pixel(px + 1, py + 1, c) end
        end
    end
    -- dock point + where the belly faces (the arm is on that side)
    local h = t.home or S.home
    if h and h.dock then
        local px, py = toPx(S, h.dock[1], h.dock[3])
        g:ellipse(px, py, 3, 3, colors.green)
        if h.belly then
            local a = math.rad(h.belly)
            local ddx, ddy = dirPx(math.sin(a), -math.cos(a))
            g:line(px, py, px + ddx * 6, py + ddy * 6, colors.green)
        end
    end
    -- actual track, coloured by mode
    local lx, ly
    for _, p in ipairs(S.trail) do
        local px, py = toPx(S, p[1], p[3])
        if lx and (math.abs(px - lx) + math.abs(py - ly)) < 40 then g:line(lx, ly, px, py, MODE_COL[p.m] or colors.white) end
        lx, ly = px, py
    end
    -- planned route
    local pl = S.plan
    if pl and pl.goal then
        local pts = {}
        if pl.from then pts[1] = pl.from end
        for _, p in ipairs(pl.path or {}) do pts[#pts + 1] = p end
        pts[#pts + 1] = pl.goal
        polyline(S, pts, colors.yellow)
        local gx, gy = toPx(S, pl.goal[1], pl.goal[3])
        cross(gx, gy, colors.magenta)
    end
    -- predicted path
    if S.pred and #S.pred > 1 then polyline(S, S.pred, colors.cyan, true) end
    -- the drone: ring + 2 s velocity vector
    if t.p then
        local px, py = toPx(S, t.p[1], t.p[3])
        g:ellipse(px, py, 2, 2, MODE_COL[t.mode] or colors.white)
        if t.v then
            local vx, vy = dirPx(t.v[1], t.v[3])
            g:line(px, py, px + vx * 2 / W.zoom, py + vy * 2 / W.zoom, colors.white)
        end
    end
    -- picked point
    if W.pick then
        local px, py = toPx(S, W.pick[1], W.pick[2])
        cross(px, py, colors.magenta, 3)
    end
    -- overlay text
    local scale = 20 * W.zoom
    g:text(2, 2, string.format("E^ S> %.0f blk/20px %s", scale, W.center and "fixed" or W.auto and "auto" or "follow"), colors.lightGray)
    local bx2 = CW - 8
    button(bx2, 2, " + ", colors.black, colors.lightGray, {zoom = 0.5})
    button(bx2 + 3, 2, " - ", colors.black, colors.lightGray, {zoom = 2})
    button(bx2 + 6, 2, " C", colors.black, colors.lightGray, {follow = true})
    if t.p then g:text(2, 3, string.format("%.0f %.0f %.0f", t.p[1], t.p[2], t.p[3]), colors.white) end
    if W.pick then
        local y = CH - 1
        local x = 2
        g:text(x, y - 1, string.format("pick %.0f %.0f", W.pick[1], W.pick[2]), colors.magenta)
        x = button(x, y, " GO ", colors.black, colors.lime, {cmd = string.format("goto %.0f %.0f", W.pick[1], W.pick[2])})
        x = button(x, y, " ORBIT ", colors.black, colors.purple, {cmd = string.format("orbit %.0f %.0f", W.pick[1], W.pick[2])})
        x = button(x, y, " HOLD HERE ", colors.black, colors.green, {cmd = "hold"})
        button(x, y, " X ", colors.white, colors.red, {unpick = true})
    end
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
local function drawDock(S)
    local t = S.tele or {}
    local h = t.home or S.home
    if not (h and h.dock) then
        g:text(3, 4, "No dock point (setdock on the drone while it sits on the arm).", colors.lightGray)
        return
    end
    local d = h.dock
    local rel = t.p and {t.p[1] - d[1], t.p[2] - d[2], t.p[3] - d[3]}
    -- the belly axis: positive = toward the arm
    local a = math.rad(h.belly or 0)
    local bx, bz = math.sin(a), -math.cos(a)
    local x0, y0, x1, y1 = mapArea()
    local half = math.floor((x1 - x0) / 4)
    local R = 3                                  -- blocks each way
    local sc = (half - 4) / R
    -- top view (left) and side view along the belly (right)
    local c1x, c2x, cy = x0 + half, x0 + 3 * half, math.floor((y0 + y1) / 2) - 10
    for _, c in ipairs({c1x, c2x}) do
        g:line(c - R * sc, cy, c + R * sc, cy, colors.gray, true)
        g:line(c, cy - R * sc, c, cy + R * sc, colors.gray, true)
        g:ellipse(c, cy, 0.25 * sc, 0.25 * sc, colors.green)
    end
    g:text(math.floor(c1x / 2) - 4, 3, "TOP (N up)", colors.lightGray)
    g:text(math.floor(c2x / 2) - 6, 3, "SIDE (arm right)", colors.lightGray)
    local function clampR(v) return math.max(-R, math.min(R, v)) end
    if rel then
        local col = t.ready and colors.lime or colors.yellow
        local px, py = c1x + clampR(rel[1]) * sc, cy + clampR(rel[3]) * sc
        g:ellipse(px, py, 2, 2, col)
        if t.v then g:line(px, py, px + t.v[1] * sc, py + t.v[3] * sc, colors.white) end
        g:line(c1x, cy, c1x + bx * 2 * sc, cy + bz * 2 * sc, colors.green)
        local ax = rel[1] * bx + rel[3] * bz
        local qx, qy = c2x + clampR(ax) * sc, cy - clampR(rel[2]) * sc
        g:ellipse(qx, qy, 2, 2, col)
    end
    -- numbers
    local y = math.floor((cy + R * sc) / 3) + 2
    local function line(label, text, col) g:text(2, y, label, colors.lightGray) g:text(16, y, text, col or colors.white) y = y + 1 end
    if rel then
        local dist = math.sqrt(rel[1] ^ 2 + rel[2] ^ 2 + rel[3] ^ 2)
        line("offset", string.format("%+.2f %+.2f %+.2f  (%.2f)", rel[1], rel[2], rel[3], dist), dist < 0.25 and colors.lime or colors.white)
        line("drift", t.v and string.format("%.2f b/s", math.sqrt(t.v[1] ^ 2 + t.v[2] ^ 2 + t.v[3] ^ 2)) or "-")
    end
    line("drone", string.format("%s  ready %s  connector %s%s", t.mode or "?", t.ready and "yes" or "no",
        t.conn and "LATCHED" or "open", t.dockArm and " (armed)" or ""), t.conn and colors.lime or colors.white)
    local A = S.arm
    line("arm", A.t and string.format("%s%s%s  heard %.0f s ago", A.busy and "busy" or "idle",
        A.holding and (" holding " .. tostring(A.holding)) or "", A.powered and "" or " (power off)", os.clock() - A.t) or "not heard",
        A.t and colors.white or colors.red)
    line("job", S.job and (S.job.name .. ": " .. (S.job.step or "")) or "-")
    -- distance strip, last 30 s
    local hist = S.dockHist
    if #hist > 1 then
        local sy0, sy1 = (y + 1) * 3, (CH - 1) * 3 - 2
        if sy1 - sy0 > 8 then
            local now = os.clock()
            local lx, ly
            for _, e in ipairs(hist) do
                local px = x0 + (x1 - x0) * (1 - (now - e[1]) / 30)
                local py = sy1 - (sy1 - sy0) * math.min(1, e[2] / 3)
                if lx then g:line(lx, ly, px, py, e[2] < 0.25 and colors.lime or colors.yellow) end
                lx, ly = px, py
            end
            local py = sy1 - (sy1 - sy0) * 0.25 / 3
            g:line(x0, py, x1, py, colors.green, true)
            g:text(2, math.floor(sy0 / 3), "dist (3 blk top, 30 s)", colors.lightGray)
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
        local x, z = fromPx(S, (cx - 1) * 2 + 1, (cy - 1) * 3 + 1)
        W.pick = {x, z}
        if W.center == nil then local mx, mz = mapCenter(S) W.center = {mx, mz} end   -- hold the view still
    end
    return nil
end

return W

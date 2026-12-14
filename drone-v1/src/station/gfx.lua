--[[ gfx.lua -- subpixel drawing for CC monitors
     (copied from the air-defence dashboard, computer 77; text() takes a
     background colour here, and fill() paints whole cells for bars/buttons)

     CC's font has drawing characters at 128..159 that split every cell into a
     2x3 grid, so a monitor addresses 2W x 3H pixels -- about 328x243 on a full
     8x6 board at text scale 0.5. Enough for smooth arcs and real circles
     instead of dotted approximations.

     Three things shape the design:

     1. TWO COLOURS PER CELL. A character has one foreground and one
        background, so the 6 pixels of a cell can only show 2 colours. Where
        differently-coloured geometry overlaps, one wins. Sparse tactical
        symbology barely notices.

     2. THE GLYPHS ONLY COVER 32 PATTERNS. 128..159 encode the 5 patterns with
        the bottom-right pixel CLEAR. A pattern with it set is drawn as the
        COMPLEMENT with foreground and background swapped, which is why cells
        carry their own background here rather than assuming black.

     3. CONVERSION COSTS. Packing all ~13k cells every frame would be far too
        slow in CC Lua, so cells are tracked SPARSELY -- only those actually
        drawn into get converted, a few hundred on a mostly-empty map.

     Written for Lua 5.2 (CC's Cobalt): no //, >>, or | operators anywhere.

     Text is written into the cell grid and overrides subpixels, since labels
     read far better as real characters.
]]

local M = {}

-- CC blit encoding: "0" is WHITE and "f" is BLACK. Getting this the
-- wrong way round paints the whole display white.
local BLACK = "f"

local blitOf = setmetatable({}, { __index = function(t, c)
  local v = colors.toBlit and colors.toBlit(c) or "f"
  rawset(t, c, v) return v
end })

-- pixel value inside a cell:   1  2
--                              4  8
--                             16 32
local PVAL = { 1, 2, 4, 8, 16, 32 }

--- One instance per monitor: each needs its own cell map and its own
--- previous-frame rows, or two displays sharing state would each think the
--- other's output was already on screen and skip drawing.
function M.new(w, h)
  local g = { W = w, H = h, PW = w * 2, PH = h * 3,
              cells = {}, chars = {}, fgs = {}, bgs = {}, prev = {} }
  for y = 1, h do
    g.chars[y], g.fgs[y], g.bgs[y] = {}, {}, {}
    g.prev[y] = false
  end
  return setmetatable(g, { __index = M })
end

function M:size() return self.PW, self.PH end
function M:clear() self.cells = {} self.clip = nil end

--- Limit pixel drawing to a box (pixel coords, inclusive); nil = whole screen. Text is not clipped.
function M:setClip(x0, y0, x1, y1) self.clip = x0 and {x0, y0, x1, y1} or nil end

--- Set one subpixel. x,y are PIXEL coordinates, origin top-left.
function M:pixel(x, y, col)
  x, y = math.floor(x), math.floor(y)
  if x < 0 or y < 0 or x >= self.PW or y >= self.PH then return end
  local k = self.clip
  if k and (x < k[1] or y < k[2] or x > k[3] or y > k[4]) then return end
  local key = math.floor(y / 3) * self.W + math.floor(x / 2)
  local c = self.cells[key]
  if not c then c = { v = 0, col = col } self.cells[key] = c end
  if c.ch then return end                 -- text owns this cell
  local bitv = PVAL[(y % 3) * 2 + (x % 2) + 1]
  if math.floor(c.v / bitv) % 2 == 0 then c.v = c.v + bitv end
  c.col = col                             -- last writer wins within a cell
end

function M:line(x0, y0, x1, y1, col, dash)
  x0, y0 = math.floor(x0), math.floor(y0)
  x1, y1 = math.floor(x1), math.floor(y1)
  local dx, dy = math.abs(x1-x0), -math.abs(y1-y0)
  local ex, ey = x0 < x1 and 1 or -1, y0 < y1 and 1 or -1
  local err, n = dx + dy, 0
  while true do
    if (not dash) or (n % 4) < 2 then self:pixel(x0, y0, col) end
    n = n + 1
    if x0 == x1 and y0 == y1 then break end
    local e2 = 2 * err
    if e2 >= dy then err = err + dy x0 = x0 + ex end
    if e2 <= dx then err = err + dx y0 = y0 + ey end
    if n > 2000 then break end
  end
end

--- Ellipse. A subpixel is not square: a cell is ~2x taller than wide and is
--- split 2 across but 3 down, so pixels run about 4:3 tall. Callers pass
--- separate radii rather than one radius plus a fudge.
function M:ellipse(cx, cy, rx, ry, col, dash)
  if rx < 1 and ry < 1 then return end
  local steps = math.max(24, math.floor(math.max(rx, ry) * 6))
  for i = 0, steps do
    if (not dash) or (i % 3) < 2 then
      local a = (i / steps) * math.pi * 2
      self:pixel(cx + math.cos(a) * rx, cy + math.sin(a) * ry, col)
    end
  end
end

--- Filled convex/concave polygon (pixel coords {{x,y},...}), even-odd rule.
function M:poly(pts, col)
  local x0, y0, x1, y1 = 1e9, 1e9, -1e9, -1e9
  for _, p in ipairs(pts) do
    if p[1] < x0 then x0 = p[1] end if p[1] > x1 then x1 = p[1] end
    if p[2] < y0 then y0 = p[2] end if p[2] > y1 then y1 = p[2] end
  end
  local n = #pts
  for y = math.floor(y0), math.ceil(y1) do
    for x = math.floor(x0), math.ceil(x1) do
      local px, py, inside, j = x + 0.5, y + 0.5, false, n
      for i = 1, n do
        local a, b = pts[i], pts[j]
        if (a[2] > py) ~= (b[2] > py) and px < (b[1] - a[1]) * (py - a[2]) / (b[2] - a[2]) + a[1] then inside = not inside end
        j = i
      end
      if inside then self:pixel(x, y, col) end
    end
  end
end

--- Filled disc (r in pixels).
function M:disc(cx, cy, r, col)
  for y = math.floor(cy - r), math.ceil(cy + r) do
    for x = math.floor(cx - r), math.ceil(cx + r) do
      if (x + 0.5 - cx) ^ 2 + (y + 0.5 - cy) ^ 2 <= r * r then self:pixel(x, y, col) end
    end
  end
end

--- Text at CHARACTER coordinates (1-based); overrides subpixels in those cells.
function M:text(cx, cy, str, col, bg)
  if cy < 1 or cy > self.H then return end
  for i = 1, #str do
    local x = cx + i - 1
    if x >= 1 and x <= self.W then
      self.cells[(cy - 1) * self.W + (x - 1)] = { ch = str:sub(i, i), col = col, bg = bg }
    end
  end
end

--- Paint w cells from (cx, cy) with a background colour (bars, buttons).
function M:fill(cx, cy, w, bg)
  self:text(cx, cy, string.rep(" ", math.max(0, math.floor(w + 0.5))), colors.white, bg)
end

--- Pack sparse cells into rows, push only rows that changed.
function M:flush(t)
  local W, H = self.W, self.H
  local chars, fgs, bgs = self.chars, self.fgs, self.bgs
  for y = 1, H do
    local cr, fr, br = chars[y], fgs[y], bgs[y]
    for x = 1, W do cr[x] = " " fr[x] = BLACK br[x] = BLACK end
  end

  for key, c in pairs(self.cells) do
    local cy = math.floor(key / W)
    local row, col = cy + 1, (key - cy * W) + 1
    if row >= 1 and row <= H and col >= 1 and col <= W then
      if c.ch then
        chars[row][col] = c.ch
        fgs[row][col]   = blitOf[c.col]
        if c.bg then bgs[row][col] = blitOf[c.bg] end
      elseif c.v > 0 then
        if c.v >= 32 then
          -- bottom-right set: no glyph for it, so draw the COMPLEMENT with
          -- the colours swapped
          chars[row][col] = string.char(128 + (63 - c.v))
          fgs[row][col]   = BLACK
          bgs[row][col]   = blitOf[c.col]
        else
          chars[row][col] = string.char(128 + c.v)
          fgs[row][col]   = blitOf[c.col]
        end
      end
    end
  end

  for y = 1, H do
    local s = table.concat(chars[y])
    local f = table.concat(fgs[y])
    local b = table.concat(bgs[y])
    local k = s .. f .. b
    if k ~= self.prev[y] then
      t.setCursorPos(1, y)
      t.blit(s, f, b)
      self.prev[y] = k
    end
  end
end

return M

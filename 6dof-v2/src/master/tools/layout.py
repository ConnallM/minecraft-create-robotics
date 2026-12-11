"""Lay out the demo markers for the clutch arm from the CURRENT arm model.

    py -I tools/layout.py [seed]          (run from computer 89's folder; needs: pip install lupa)

Rewrites markers.lua (points, square, circle) using the same Lua planners the
arm runs (armkin / ik / cdemo), so every layout it writes is one the arm can
actually do:
  * circle - the widest ring that traces cleanly, tool down, 1 block above it
  * square - side = the circle's diameter, also traced cleanly
  * points - random spots through the whole reachable volume (ground to high,
             near to far), spaced apart, each touchable without hitting
             anything, re-checked with every other marker in place
Then regenerate the datapack (tools/markers.py) and `replan` in clarm.
"""
import math, os, random, sys
import lupa.lua52 as L

SEED = int(sys.argv[1]) if len(sys.argv) > 1 else 7
AXIS = (-272.5, 1808.5)          # J1 axis, world x / z
GROUND = 56                      # marker blocks sit on the sandstone at this y
N_POINTS = 8
MIN_SPACING = 4.0                # blocks between point markers
HOVER = 1.0
SPEED = 1.5

lua = L.LuaRuntime(unpack_returned_tuples=True)
lua.execute(r'''
fs = {exists = function() return false end}
sleep = function() end
kin = dofile("armkin.lua"); ik = dofile("ik.lua"); ik.init(kin)
cd = dofile("cdemo.lua")
WORLDOBS = dofile("worldobs.lua")
local function upv(fn, name)
  local i = 1
  while true do
    local n, v = debug.getupvalue(fn, i)
    if not n then return nil end
    if n == name then return v end
    i = i + 1
  end
end
planTrace = upv(cd.trace, "planTrace")
planDance = upv(cd.dance, "planDance")
local HOME = {0, 0, 0, 0, 0, 0}
-- Everything else the arm does must still be possible with the markers in place.
function everythingElseOk(withTouch)
  -- the joint-space `demo`: single-joint sweeps and its three poses, from home
  local AMP = {45, 20, 30, 45, 30, 90}
  for j = 1, 6 do
    for _, sgn in ipairs({1, -1}) do
      local q = {0, 0, 0, 0, 0, 0} q[j] = sgn * AMP[j]
      local w = kin.poseProblem(q) or kin.pathProblem(HOME, q)
      if w then return "demo J" .. j .. ": " .. w end
    end
  end
  for _, q in ipairs({{30, 15, 25, 30, 20, 45}, {-30, -15, -25, -30, -20, -45}, {0, 20, -30, 45, 25, 90}}) do
    local w = kin.poseProblem(q) or kin.pathProblem(HOME, q)
    if w then return "demo pose: " .. w end
  end
  -- the dance
  local d, why = planDance(32)
  if not d then return "dance: " .. tostring(why) end
  if kin.pathProblem(HOME, d.qs[1]) then return "dance entry" end
  -- every touch: home -> approach -> touch -> approach -> home
  for _, t in ipairs(withTouch or {}) do
    local w = kin.pathProblem(HOME, t.pre) or kin.pathProblem(t.pre, HOME)
    if w then return "point approach from home: " .. w end
  end
  return nil
end
-- ---- swept volume: every world cell any arm block passes through ----
SWEPT = {}
local function mv(A, v) return A[1][1]*v[1] + A[1][2]*v[2] + A[1][3]*v[3], A[2][1]*v[1] + A[2][2]*v[2] + A[2][3]*v[3], A[3][1]*v[1] + A[3][2]*v[2] + A[3][3]*v[3] end
local function sweepPose(q, set)
  local T = kin.transforms(q)
  local B = ik.BASE_W
  local m = kin.OB_MARGIN
  for _, b in ipairs(kin.model.blocks) do
    if b[4] > 0 then
      local tr = T[b[4]]
      local R = tr.R
      local x, y, z = mv(R, {b[1], b[2], b[3]})
      x, y, z = x + tr.t[1] + B[1], y + tr.t[2] + B[2], z + tr.t[3] + B[3]
      local sz = b[5] or 1
      local ex = 0.5 * sz * (math.abs(R[1][1]) + math.abs(R[1][2]) + math.abs(R[1][3])) + m
      local ey = 0.5 * sz * (math.abs(R[2][1]) + math.abs(R[2][2]) + math.abs(R[2][3])) + m
      local ez = 0.5 * sz * (math.abs(R[3][1]) + math.abs(R[3][2]) + math.abs(R[3][3])) + m
      for i = math.floor(x - ex - 0.5), math.floor(x + ex + 0.5) do
        if math.abs(x - (i + 0.5)) < 0.5 + ex then
          for j = math.floor(y - ey - 0.5), math.floor(y + ey + 0.5) do
            if math.abs(y - (j + 0.5)) < 0.5 + ey then
              for k = math.floor(z - ez - 0.5), math.floor(z + ez + 0.5) do
                if math.abs(z - (k + 0.5)) < 0.5 + ez then set[i .. "," .. j .. "," .. k] = true end
              end
            end
          end
        end
      end
    end
  end
end
-- sweep a joint-space path a -> b in steps of at most `step` degrees
local function sweepPath(a, b, set, step)
  step = step or 1
  local maxD = 0
  for i = 1, 6 do maxD = math.max(maxD, math.abs(b[i] - a[i])) end
  local n = math.max(1, math.ceil(maxD / step))
  for k = 0, n do
    local q = {}
    for i = 1, 6 do q[i] = a[i] + (b[i] - a[i]) * k / n end
    sweepPose(q, set)
  end
end
local function sweepChain(qs, set)
  for i = 1, #qs - 1 do sweepPath(qs[i], qs[i + 1], set) end
end
local function count(set) local n = 0 for _ in pairs(set) do n = n + 1 end return n end
-- Sweep everything the arm does apart from the points: traces (with their
-- entries/exits), the dance, and the joint-space demo. Built ONCE per layout.
function buildSweep()
  SWEPT = {}
  for _, shape in ipairs({"circle", "square"}) do
    local plan = planTrace(shape, 1.0, 1.5)
    if plan then
      sweepPath(HOME, plan.above, SWEPT); sweepPath(plan.above, plan.qs[1], SWEPT)
      sweepChain(plan.qs, SWEPT)
      sweepPath(plan.qs[#plan.qs], plan.lift, SWEPT); sweepPath(plan.lift, HOME, SWEPT)
    end
  end
  local d = planDance(32)
  if d then sweepPath(HOME, d.qs[1], SWEPT) sweepChain(d.qs, SWEPT) end
  -- the rides, with the rider standing on the face
  for _, mode in ipairs({"tip", "side"}) do
    local r = cd.planRidePath(mode)
    if r then cd.withRider(mode, function() sweepPath(HOME, r.poses[1], SWEPT) sweepChain(r.poses, SWEPT) end) end
  end
  local AMP = {45, 20, 30, 45, 30, 90}
  for j = 1, 6 do for _, sgn in ipairs({1, -1}) do
    local q = {0, 0, 0, 0, 0, 0} q[j] = sgn * AMP[j] sweepPath(HOME, q, SWEPT)
  end end
  for _, q in ipairs({{30, 15, 25, 30, 20, 45}, {-30, -15, -25, -30, -20, -45}, {0, 20, -30, 45, 25, 90}}) do sweepPath(HOME, q, SWEPT) end
  return count(SWEPT)
end
function inSwept(x, y, z) return SWEPT[x .. "," .. y .. "," .. z] == true end
-- add a point's own approach (home -> pre -> touch -> pre -> home) to the swept set
function sweepTouch(t)
  sweepPath(HOME, t.pre, SWEPT); sweepPath(t.pre, t.touch, SWEPT)
end

function traceEntryOk(shape)
  local plan, why = planTrace(shape, 1.0, 1.5)
  if not plan then return false, why end
  local w = kin.pathProblem(HOME, plan.above) or kin.pathProblem(plan.above, plan.qs[1])
         or kin.pathProblem(plan.qs[#plan.qs], plan.lift) or kin.pathProblem(plan.lift, HOME)
  if w then return false, "trace entry/exit: " .. w end
  return true
end
MK = {points = {}, square = {cx = 0, y = 56, cz = 0, half = 1}, circle = {cx = 0, y = 56, cz = 0, r = 1}}
cd.init({kin = kin, ik = ik, markers = MK, print = function() end, LOG = function() end})
function setObstacles(list)
  local obs = {}
  for _, b in ipairs(list) do obs[#obs + 1] = b end
  for _, b in ipairs(WORLDOBS) do obs[#obs + 1] = b end
  kin.setObstacles(obs, ik.toSchem)
end
''')
g = lua.globals()
BASE_CELLS = [v for v in lua.execute('''
  local out = {}
  for _, b in ipairs(kin.model.blocks) do
    if b[4] == 0 then local w = ik.toWorld({math.floor(b[1]), math.floor(b[2]), math.floor(b[3])}) out[#out + 1] = {w[1], w[2], w[3]} end
  end
  return out''').values()]
BASE_CELLS = [tuple(int(c) for c in t.values()) for t in BASE_CELLS]


def tbl(rows):
    return lua.table_from([lua.table_from(r) for r in rows])


def square_cells(cx, cz, half):
    out = []
    steps = int(round(half * 2))
    for i in range(steps + 1):
        for k in range(steps + 1):
            if i in (0, steps) or k in (0, steps):
                out.append((math.floor(cx - half + i), GROUND, math.floor(cz - half + k)))
    return out


def circle_cells(cx, cz, r):
    out, n = [], math.ceil(r + 1)
    for bx in range(math.floor(cx) - n, math.floor(cx) + n + 1):
        for bz in range(math.floor(cz) - n, math.floor(cz) + n + 1):
            if abs(math.hypot(bx + .5 - cx, bz + .5 - cz) - r) < 0.5:
                out.append((bx, GROUND, bz))
    return out


def plan_trace(shape):
    res = g.planTrace(shape, HOVER, SPEED)      # one value on success, (nil, why) on failure
    if isinstance(res, tuple):
        return res[0], (res[1] if len(res) > 1 else None)
    return res, None


def set_obstacles(blocks):
    g.setObstacles(tbl([[b[0], b[1], b[2], "marker"] for b in blocks]))


def trace_ok(shape, cx, cz, size, others):
    if shape == "circle":
        g.MK.circle = lua.table_from({"cx": cx, "y": GROUND, "cz": cz, "r": size})
        cells = circle_cells(cx, cz, size)
    else:
        g.MK.square = lua.table_from({"cx": cx, "y": GROUND, "cz": cz, "half": size})
        cells = square_cells(cx, cz, size)
    set_obstacles(cells + others)
    res = g.traceEntryOk(shape)               # true, or (false, why)
    ok, why = (res[0], res[1]) if isinstance(res, tuple) else (res, None)
    return bool(ok), cells, why


def reach_band(y):
    """Radial distances from the J1 axis where the tool can point straight down at height y."""
    f = lua.eval('function(x, y, z) local q = ik.solve({x, y, z}, {0, -1, 0}, {}) return q ~= nil end')
    set_obstacles([])
    ok = [d * 0.5 for d in range(2, 44) if f(AXIS[0] + d * 0.5, y, AXIS[1])]
    return (min(ok), max(ok)) if ok else None


def place(shape, size, ang, d):
    cx = AXIS[0] + d * math.cos(math.radians(ang))
    cz = AXIS[1] + d * math.sin(math.radians(ang))
    if shape == "circle":
        return round(cx), round(cz)                    # centre on a block corner
    off = 0.5 if round(size * 2) % 2 == 0 else 0.0     # edges through block centres
    return math.floor(cx) + off, math.floor(cz) + off


def best_shape(shape, angles, others, rmin, rmax, size_cap=None):
    """Widest shape that fits the reach band, confirmed by planning its trace."""
    margin = 0.5
    if shape == "circle":
        size = (rmax - rmin) / 2 - margin
    else:                                              # square: corners reach furthest
        size = size_cap
    size = math.floor(size * 2) / 2
    while size >= 1.5:
        for ang in angles:
            if shape == "circle":
                dists = [(rmin + rmax) / 2]
            else:                                      # inner edge >= rmin, far corners <= rmax
                dists = [d * 0.5 for d in range(int(2 * (rmin + size + margin)), int(2 * rmax) + 1)
                         if math.hypot(d * 0.5 + size, size) <= rmax - margin][-1:]
            for d in dists:
                cx, cz = place(shape, size, ang, d)
                ok, cells, why = trace_ok(shape, cx, cz, size, others)
                if ok and not set(cells) & set(others) and min(math.dist(c, o) for c in cells for o in others or [(1e9, 0, 0)]) > 2:
                    return cx, cz, size, cells
        size -= 0.5
    return None


band = reach_band(GROUND + 1 + HOVER)
print("tool-down reach at trace height: %.1f - %.1f blocks from J1" % band)
rmin, rmax = band
# Big shapes go AROUND the arm: one beside it can't be wider than half the
# reach band. Stay 1 block clear of the base (its furthest block from the axis).
BASE_LOW = [b for b in BASE_CELLS if b[1] <= GROUND + 1]
base_r = max(math.hypot(b[0] + .5 - AXIS[0], b[2] + .5 - AXIS[1]) for b in BASE_CELLS) + 1.0
inner = max(rmin + 0.5, base_r)
outer = rmax - 0.5
# Circle and square share one centre (concentric), pushed toward the FRONT of
# the arm (east, +x: the side positive J2 leans to) as far as both still trace.
FRONT = (1.0, 0.0)
circle = sq = None
MIN_FRONT = 1.0            # at least this far in front; fall back to centred only if nothing fits
H_TOP = math.floor(outer / math.sqrt(2) * 2) / 2
for min_front in (MIN_FRONT, 0.0):
  H = H_TOP
  while H >= inner and not circle:
      half_int = round(H * 2) % 2 == 1                 # square edges must run through block centres
      for d2 in range(int(2 * (outer - inner)), -1, -1):
          d = d2 / 2
          cx = AXIS[0] + FRONT[0] * d
          cz = AXIS[1] + FRONT[1] * d
          if half_int:                                 # centre on a block corner
              if abs(cx - round(cx)) > 1e-9: continue
              cz = math.floor(cz)
          else:                                        # centre on a block centre
              if abs((cx % 1) - 0.5) > 1e-9: continue
          # quick geometry: every circle/square point inside the reach band
          if d < min_front or H - d < rmin + 0.5 or math.hypot(d + H, H) > outer:
              continue
          sq_cells = square_cells(cx, cz, H)
          c_cells = circle_cells(cx, cz, H)
          # marker blocks need a block of air from the base's own blocks (ground level)
          if any(abs(c[0] - b[0]) <= 1 and abs(c[2] - b[2]) <= 1 for c in sq_cells + c_cells for b in BASE_LOW):
              continue
          okc, _, whyc = trace_ok("circle", cx, cz, H, sq_cells)
          oks, _, whys = trace_ok("square", cx, cz, H, c_cells) if okc else (False, None, None)
          if okc and oks:
              circle, sq = (cx, cz, H, c_cells), (cx, cz, H, sq_cells)
              break
          print("  size %.1f, %.1f in front: circle %s, square %s" % (2 * H, d, "ok" if okc else whyc, "ok" if oks else whys))
      if not circle:
          H -= 0.5
  if circle:
    break
if not circle:
    sys.exit("no concentric shapes fit")
ccx, ccz, R, ccells = circle
scx, scz, H, scells = sq
print("circle: centre %.1f %.1f radius %.1f (%d blocks), %.1f blocks in front of J1" % (ccx, ccz, R, len(ccells), ccx - AXIS[0]))
print("square: centre %.1f %.1f side %.1f (%d blocks)" % (scx, scz, 2 * H, len(scells)))

set_obstacles(list(set(ccells) | set(scells)))
import time as _t
_t0 = _t.time()
print("swept volume: %d cells the arm passes through (built in %.1fs)" % (g.buildSweep(), _t.time() - _t0))

# points: random candidates through the reachable volume, each must be touchable
rng = random.Random(SEED)
shape_cells = set(ccells) | set(scells)
points, tries = [], 0
while len(points) < N_POINTS and tries < 4000:
    tries += 1
    r = rng.uniform(3, 16)
    a = rng.uniform(-math.pi, math.pi)
    x = math.floor(AXIS[0] + r * math.cos(a))
    z = math.floor(AXIS[1] + r * math.sin(a))
    y = GROUND + rng.choice([0, 0, rng.randint(1, 8), rng.randint(4, 16), rng.randint(8, 22)])
    p = (x, y, z)
    if p in shape_cells or any(math.dist(p, q[:3]) < MIN_SPACING for q in points):
        continue
    if any(math.dist(p, c) < 2.5 for c in shape_cells):      # keep clear of the traced shapes
        continue
    if g.inSwept(x, y, z):                    # the arm passes through here (traces, dance, demo, other approaches)
        continue
    set_obstacles(list(shape_cells) + [q[:3] for q in points] + [p])
    plan = g.cd.planTouch(lua.table_from(list(p)))
    if plan is None:
        continue
    g.sweepTouch(plan)                       # later points must stay out of this one's approach
    points.append((x, y, z, plan.how, plan))
    print("point %d: %d %d %d (%s, %.1f out, %d up)" % (len(points), x, y, z, plan.how, math.hypot(x + .5 - AXIS[0], z + .5 - AXIS[1]), y - GROUND))

# final check: everything with everything else in place
allb = list(shape_cells) + [q[:3] for q in points]
set_obstacles(allb)
for i, q in enumerate(points):
    if g.cd.planTouch(lua.table_from(list(q[:3]))) is None:
        print("point %d fails with all markers placed - dropping it" % (i + 1))
        points[i] = None
points = [q for q in points if q]
for shape in ("circle", "square"):
    g.MK.circle = lua.table_from({"cx": ccx, "y": GROUND, "cz": ccz, "r": R})
    g.MK.square = lua.table_from({"cx": scx, "y": GROUND, "cz": scz, "half": H})
    plan, why = plan_trace(shape)
    print("final %s trace: %s" % (shape, "ok" if plan else why))


def label(q):
    x, y, z = q[:3]
    dx, dz = x + .5 - AXIS[0], z + .5 - AXIS[1]
    comp = ("north" if dz < -abs(dx) / 2 else "south" if dz > abs(dx) / 2 else "") + \
           ("east" if dx > abs(dz) / 2 else "west" if dx < -abs(dz) / 2 else "")
    h = y - GROUND
    return "%s, %.0f out, %s" % (comp or "centre", math.hypot(dx, dz), "on the ground" if h == 0 else "%d up" % h)


src = open("markers.lua", encoding="utf-8").read()
head, rest = src.split("M.points = {", 1)
rest = rest.split("-- Blocks of the square outline", 1)[1]
body = "M.points = {   -- red concrete: the `points` demo touches each one (tools/layout.py, seed %d)\n" % SEED
for q in points:
    body += '    {%d, %d, %d, "%s"},\n' % (q[0], q[1], q[2], label(q))
body += "}\n\n-- Shapes are centred on a POINT cx, cz. Generated by tools/layout.py: the widest\n"
body += "-- circle that traces cleanly, and a square whose side equals its diameter.\n"
body += "M.square = {cx = %s, y = %d, cz = %s, half = %s}   -- lime outline, traced through its block centres\n" % (scx, GROUND, scz, H)
body += "M.circle = {cx = %s, y = %d, cz = %s, r = %s}        -- light blue ring\n\n" % (ccx, GROUND, ccz, R)
open("markers.lua", "w", encoding="utf-8", newline="\n").write(head + body + "-- Blocks of the square outline" + rest)
print("wrote markers.lua: %d points, circle r %.1f, square side %.1f" % (len(points), R, 2 * H))

# report: everything with everything in place
set_obstacles(list(shape_cells) + [q[:3] for q in points])
print("final check (demo, dance, every point's approach):", g.everythingElseOk(lua.table_from([q[4] for q in points])) or "all clear")

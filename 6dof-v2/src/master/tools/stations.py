"""Choose the ferry stations (coloured platforms) for the clutch arm.

    py -I tools/stations.py          (run from computer 89's folder; needs: pip install lupa)

For each colour below it searches around a preferred direction and height for a
station the arm can hold with a rider standing on the end computer's upward
side face, whose platform doesn't sit in the way of the fixed part of any other demo
(traced shapes, point touches, rides, dance, joint demo - swept from the
saved plans in plans/; the swings between them get re-planned around the
platforms), the markers or the nearby builds. Each station needs direct
trips both ways to at least one other; the ferry goes via other stations where
there's no direct trip. Then it tries every trip between every pair. Writes M.stations into markers.lua;
afterwards run tools/markers.py (datapack) and `replan` in clarm.
"""
import math, sys, time
import lupa.lua52 as L

AXIS = (-272.5, 1808.5)
WANT = [
    # name, colour, platform y, preferred direction, radii to try (blocks out from J1).
    # Long revolute arm (2026-12-08, link +4 / tool +3) face-up reach (rider on board):
    # everywhere y 65-72 out to 18-21, low (y 58-64) only 13+ out. The level-rider wrist
    # FLIPS at y 69-70 (J5 jumps from ~-15 to ~+100) and again at y 76-77: below 69 J5
    # stays on one smooth branch (-16..-135) down to y 58. So every station sits at
    # y 62-65 - trips (lifts up to 3) top out near y 68 and never cross the flip - and
    # 14+ out (clear of the rides at 6.5-11.5 out).
    ("orange",  "orange",  62,    0, [17, 16, 18, 15]),
    ("yellow",  "yellow",  62,   65, [17, 16, 18, 15]),
    ("cyan",    "cyan",    62,  -60, [17, 16, 18, 15, 19]),
    ("blue",    "blue",    64,  120, [16, 15, 17, 14]),
    ("magenta", "magenta", 65,  180, [16, 15, 17, 14]),
    ("purple",  "purple",  63, -120, [16, 15, 17, 14]),
]
VERBOSE = '-v' in sys.argv
ONLY = [a for a in sys.argv[1:] if not a.startswith('-')]
ANGLE_TRIES = [0, 15, -15, 30, -30, 45, -45, 60, -60]

lua = L.LuaRuntime(unpack_returned_tuples=True)
lua.execute(r'''
fs = {exists = function() return false end}
textutils = {unserialise = function() return nil end}
sleep = function() end
kin = dofile("armkin.lua"); ik = dofile("ik.lua"); ik.init(kin)
mk = dofile("markers.lua")
mk.stations = {}
WORLDOBS = dofile("worldobs.lua")
cd = dofile("cdemo.lua")
cd.init({kin = kin, ik = ik, markers = mk, print = function() end, LOG = function() end})
function setObs(extra)
  local obs = mk.all()
  for _, b in ipairs(WORLDOBS) do obs[#obs + 1] = b end
  for _, b in ipairs(extra or {}) do obs[#obs + 1] = b end
  kin.setObstacles(obs, ik.toSchem)
end
-- swept volume of everything else the arm does (from the saved plans)
SWEPT = {}
local function mv(A, v) return A[1][1]*v[1] + A[1][2]*v[2] + A[1][3]*v[3], A[2][1]*v[1] + A[2][2]*v[2] + A[2][3]*v[3], A[3][1]*v[1] + A[3][2]*v[2] + A[3][3]*v[3] end
local function sweepPose(q)
  local T = kin.transforms(q)
  local B = ik.BASE_W
  for _, b in ipairs(kin.model.blocks) do
    if b[4] > 0 then
      local tr = T[b[4]]
      local x, y, z = mv(tr.R, {b[1], b[2], b[3]})
      x, y, z = x + tr.t[1] + B[1], y + tr.t[2] + B[2], z + tr.t[3] + B[3]
      for i = math.floor(x - 1), math.floor(x + 1) do for j = math.floor(y - 1), math.floor(y + 1) do for k = math.floor(z - 1), math.floor(z + 1) do
        if math.abs(x - (i + 0.5)) < 1.1 and math.abs(y - (j + 0.5)) < 1.1 and math.abs(z - (k + 0.5)) < 1.1 then SWEPT[i .. "," .. j .. "," .. k] = true end
      end end end
    end
  end
end
local function sweepPath(a, b)
  local maxD = 0
  for i = 1, 6 do maxD = math.max(maxD, math.abs(b[i] - a[i])) end
  local n = math.max(1, math.ceil(maxD / 1.5))
  for k = 0, n do local q = {} for i = 1, 6 do q[i] = a[i] + (b[i] - a[i]) * k / n end sweepPose(q) end
end
local function chain(qs) for i = 1, #qs - 1 do sweepPath(qs[i], qs[i + 1]) end end
local function loadPlan(name)
  local f = io.open("plans/" .. name .. ".lua") if not f then return nil end
  local t = f:read("*a") f:close() return load("return " .. t)()
end
local HOME = {0, 0, 0, 0, 0, 0}
function buildSweep()
  local n = 0
  for _, nm in ipairs({"trace_circle_h1.00_v1.50", "trace_square_h1.00_v1.50"}) do
    local p = loadPlan(nm)
    if p then
      chain(p.qs)      -- the traced shape itself (entry/exit swings are re-planned around platforms)
      n = n + 1
    end
  end
  local dn = loadPlan("dance_32") if dn then chain(dn.qs) n = n + 1 end
  for _, mode in ipairs({"tip", "side"}) do
    local r = loadPlan("ridepath_" .. mode)
    if r then cd.withRider(mode, function() chain(r.poses) end) n = n + 1 end
  end
  local pt = loadPlan("points")
  if pt then
    for i = 1, #mk.points do      -- the touches (the swings between them are re-planned)
      local l = pt.legs[i]
      if l and #l > 0 then sweepPose(l[#l]) end
    end
    n = n + 1
  end
  local AMP = {45, 20, 30, 45, 30, 90}
  for j = 1, 6 do for _, s in ipairs({1, -1}) do local q = {0,0,0,0,0,0} q[j] = s * AMP[j] sweepPath(HOME, q) end end
  for _, q in ipairs({{30,15,25,30,20,45},{-30,-15,-25,-30,-20,-45},{0,20,-30,45,25,90}}) do sweepPath(HOME, q) end
  return n
end
function inSwept(x, y, z) return SWEPT[x .. "," .. y .. "," .. z] == true end
''')
g = lua.globals()
t0 = time.time()
print("swept volume built from %d saved plans (%.0fs)" % (g.buildSweep(), time.time() - t0))

existing = set()
for b in g.mk.all().values():
    existing.add((int(b[1]), int(b[2]), int(b[3])))
for b in g.WORLDOBS.values():
    existing.add((int(b[1]), int(b[2]), int(b[3])))


def pad_cells(st):
    return [(st["x"] + st["lx"] * k + st["dx"] * m, st["y"], st["z"] + st["lz"] * k + st["dz"] * m) for k in (1, 2, 3) for m in (0, 1)]


def tbl(d):
    return lua.table_from(d)


chosen = []
for name, colour, y, pref, RADII in WANT:
    found = None
    for da in ANGLE_TRIES:
        for r in RADII:
            a = math.radians(pref + da)
            x = math.floor(AXIS[0] + r * math.cos(a))
            z = math.floor(AXIS[1] + r * math.sin(a))
            # tool along the world axis closest to straight out from J1
            ox, oz = x + 0.5 - AXIS[0], z + 0.5 - AXIS[1]
            dx, dz = (1 if ox > 0 else -1, 0) if abs(ox) >= abs(oz) else (0, 1 if oz > 0 else -1)
            for lx, lz in ((-dz, dx), (dz, -dx)):
                st = {"name": name, "colour": colour, "x": x, "y": y, "z": z, "dx": dx, "dz": dz, "lx": lx, "lz": lz}
                cells = pad_cells(st)
                taken = {c for s in chosen for c in pad_cells(s)} | {(s["x"], s["y"], s["z"]) for s in chosen}
                if any(c in existing or c in taken or g.inSwept(*c) for c in cells) or (x, y, z) in existing:
                    if VERBOSE: print("  %s r%d a%+d: platform in the way of %s" % (name, r, da, "another demo" if any(g.inSwept(*c) for c in cells) else "existing blocks"))
                    continue
                extra = [list(c) + [name + " platform"] for s in chosen for c in pad_cells(s)] + [list(c) + [name + " platform"] for c in cells]
                g.setObs(lua.table_from([lua.table_from(e) for e in extra]))
                res = g.cd.stationPose(tbl(st))
                q = res[0] if isinstance(res, tuple) else res
                if q is None:
                    if VERBOSE: print("  %s r%d a%+d: can't hold it (%s)" % (name, r, da, res[1] if isinstance(res, tuple) else "?"))
                    continue
                # the arm must be able to get there from home (and back) without hitting anything
                en, ex = g.cd.stationLegs(tbl(st), q)
                if not en or not ex:
                    if VERBOSE: print("  %s r%d a%+d: no way down from home%s" % (name, r, da, "" if en else " (entry)"))
                    continue
                # it needs direct trips both ways to at least one station chosen so
                # far (the ferry routes the rest via other stations)
                trips_ok = not chosen
                for o in chosen:
                    ro = g.cd.stationPose(tbl(o))
                    qo = ro[0] if isinstance(ro, tuple) else ro
                    both = True
                    for A, B, qA in ((st, o, q), (o, st, qo)):
                        # quick screen: may end on another arm configuration (the final check below is strict)
                        rl = g.cd.planFerryLeg(tbl(A), tbl(B), qA, "any")
                        if isinstance(rl, tuple) and rl[0] is None:
                            if VERBOSE: print("  %s r%d a%+d: trip %s->%s fails (%s)" % (name, r, da, A["name"], B["name"], rl[1]))
                            both = False
                            break
                    if both:
                        trips_ok = True
                        break
                if trips_ok:
                    found = st
                    break
            if found: break
        if found: break
    if found:
        chosen.append(found)
        print("%-8s cube at %d %d %d (%.1f out, %+d deg), tool %+d,%+d, platform side %+d,%+d" % (
            name, found["x"], found["y"], found["z"], math.hypot(found["x"] + .5 - AXIS[0], found["z"] + .5 - AXIS[1]),
            round(math.degrees(math.atan2(found["z"] + .5 - AXIS[1], found["x"] + .5 - AXIS[0]))),
            found["dx"], found["dz"], found["lx"], found["lz"]))
    else:
        print("%-8s NO STATION FOUND near %d deg at y %d" % (name, pref, y))

# every trip between every pair, with all platforms in place
allpads = [list(c) + [s["name"] + " platform"] for s in chosen for c in pad_cells(s)]
g.setObs(lua.table_from([lua.table_from(e) for e in allpads]))
# station poses as the ferry uses them: all on one arm configuration (cdemo ferryStationPoses),
# and each trip has to end exactly on the next station's pose
t0 = time.time()
res = g.cd.ferryStationPoses(lua.table_from([tbl(s) for s in chosen]))
qtab, seed = res if isinstance(res, tuple) else (res, None)
qs = [qtab[i + 1] or None for i in range(len(chosen))]
print("station poses seeded from %s" % (chosen[seed - 1]["name"] if seed else "nothing (no station reachable from home)"))
for s, q in zip(chosen, qs):
    if q is None: print("  %-8s no pose" % s["name"]); continue
    en, ex = g.cd.stationLegs(tbl(s), q)
    print("  %-8s %s%s" % (s["name"], " ".join("%.0f" % q[j] for j in range(1, 7)),
        "" if en and ex else "  (no way in/out from home: ferry starts/ends there via another station)"))
ok, bad = 0, []
for i, A in enumerate(chosen):
    for j, B in enumerate(chosen):
        if i == j: continue
        if qs[i] is None or qs[j] is None: bad.append("%s->%s (no pose)" % (A["name"], B["name"])); continue
        res = g.cd.planFerryLeg(tbl(A), tbl(B), qs[i], qs[j])
        leg = res[0] if isinstance(res, tuple) else res
        if leg is None:
            bad.append("%s->%s (%s)" % (A["name"], B["name"], res[1] if isinstance(res, tuple) else "?"))
        else:
            ok += 1
print("trips: %d planned, %d impossible (%.0fs)%s" % (ok, len(bad), time.time() - t0, "".join("\n  " + b for b in bad)))

src = open("markers.lua", encoding="utf-8").read()
body = "M.stations = {   -- ferry stations, chosen by tools/stations.py\n"
for s in chosen:
    body += '    {name = "%s", colour = "%s", x = %d, y = %d, z = %d, dx = %d, dz = %d, lx = %d, lz = %d},\n' % (
        s["name"], s["colour"], s["x"], s["y"], s["z"], s["dx"], s["dz"], s["lx"], s["lz"])
body += "}"
import re
src = re.sub(r"M\.stations = (M\.stations or \{\}|\{\}|\{.*?\n\})", lambda _: body, src, count=1, flags=re.S)
open("markers.lua", "w", encoding="utf-8", newline="\n").write(src)
print("wrote %d stations to markers.lua" % len(chosen))

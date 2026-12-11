"""Generate the clarmpoints datapack from markers.lua (run on the PC, not in game).

    py -I tools/markers.py markers.lua "<world>/datapacks/clarmpoints"

Needs the lupa package (pip install lupa) to read markers.lua itself, so the
datapack places exactly the blocks the demos aim at. Then /reload in game.
"""
import os, sys
import lupa.lua52 as L

src, out = sys.argv[1], sys.argv[2]
lua = L.LuaRuntime()
mk = lua.execute(open(src, encoding="utf-8").read())

def cells(fn):
    return [(int(c[1]), int(c[2]), int(c[3])) for c in fn().values()]

points = [(int(p[1]), int(p[2]), int(p[3]), p[4]) for p in mk.points.values()]
square = cells(mk.squareCells)
circle = cells(mk.circleCells)

fdir = os.path.join(out, "data", "clarm", "function")
os.makedirs(fdir, exist_ok=True)
with open(os.path.join(out, "pack.mcmeta"), "w", newline="\n") as f:
    f.write('{\n  "pack": {\n    "pack_format": 48,\n    "description": "Clutch arm demo markers: clarm:points / clarm:shapes / clarm:clear"\n  }\n}\n')

HEAD = "# Generated from computer 89's markers.lua by tools/markers.py - edit that, not this.\n"
def write(name, lines):
    with open(os.path.join(fdir, name + ".mcfunction"), "w", newline="\n") as f:
        f.write(HEAD + "\n".join(lines) + "\n")

write("points", ["# red test points for `points` (clutch arm)"] +
      ["setblock %d %d %d red_concrete" % p[:3] for p in points] +
      ['tellraw @s {"text":"Clutch arm: %d red points placed","color":"red"}' % len(points)])
write("points_clear", ["setblock %d %d %d air" % p[:3] for p in points])
write("shapes", ["# lime square + light blue ring for `trace square|circle` (clutch arm)"] +
      ["setblock %d %d %d lime_concrete" % c for c in square] +
      ["setblock %d %d %d light_blue_concrete" % c for c in circle] +
      ['tellraw @s {"text":"Clutch arm: square (%d blocks) and ring (%d blocks) placed","color":"green"}' % (len(square), len(circle))])
write("shapes_clear", ["setblock %d %d %d air" % c for c in square + circle])
stations = [s for s in mk.stations.values()] if mk.stations else []
plat, plat_clear = ["# ferry platforms (clutch arm `ferry`)"], []
for st in stations:
    cells = [(int(c[1]), int(c[2]), int(c[3])) for c in mk.padCells(st).values()]
    colour = st.colour or st.name
    plat += ["setblock %d %d %d %s_concrete" % (x, y, z, colour) for x, y, z in cells]
    plat_clear += ["setblock %d %d %d air" % c for c in cells]
plat.append('tellraw @s {"text":"Clutch arm: %d ferry platforms placed","color":"aqua"}' % len(stations))
write("platforms", plat)
write("platforms_clear", plat_clear or ["# no platforms"])
write("clear", ["function clarm:points_clear", "function clarm:shapes_clear", "function clarm:platforms_clear"])
print("points %d, square %d, ring %d, platforms %d -> %s" % (len(points), len(square), len(circle), len(stations), out))

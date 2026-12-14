"""dronemodel.py - turn the drone's schematic (.nbt) into model.lua for the flight computer.

    py -I tools/dronemodel.py <schematic.nbt> <out model.lua> [--check] [--blades=8]
    (--blades: props saved without blades get N blades in the v3 layout)

Frame: the schematic's own axes ("model frame"), origin = centre of the flight
computer block.  For the flying wing: +x = nose (the way the gyro props face),
+y = dorsal (the way the wing sails face), +z = right wing.

What it finds (and prints, so a wrong guess is easy to spot):
  * every block with its Sable mass (tags read from the mod data, default 1.0)
  * wing sails (Create windmill sails, not on a prop)        -> lift + drag
  * symmetric sails next to a mechanical/swivel bearing       -> elevons
  * other symmetric sails                                     -> fins (fixed)
  * gyroscopic propeller bearings + the blades in front       -> props
  * optical sensors (ray direction from facing/target)        -> sensors
  * docking connector, computer, relays, clutches, motors, springs
The masses are only a first guess: the flight computer reads the real mass,
centre of mass and inertia from cc_sable at boot.
"""
import gzip, struct, sys, math, os

# ---------------------------------------------------------------- NBT
def read_nbt(b):
    pos = [0]
    def r(n):
        v = b[pos[0]:pos[0] + n]; pos[0] += n; return v
    def payload(t):
        if t == 1: return struct.unpack('>b', r(1))[0]
        if t == 2: return struct.unpack('>h', r(2))[0]
        if t == 3: return struct.unpack('>i', r(4))[0]
        if t == 4: return struct.unpack('>q', r(8))[0]
        if t == 5: return struct.unpack('>f', r(4))[0]
        if t == 6: return struct.unpack('>d', r(8))[0]
        if t == 7:
            n = struct.unpack('>i', r(4))[0]; return list(r(n))
        if t == 8:
            n = struct.unpack('>H', r(2))[0]; return r(n).decode('utf-8', 'replace')
        if t == 9:
            et = r(1)[0]; n = struct.unpack('>i', r(4))[0]
            return [payload(et) for _ in range(n)]
        if t == 10:
            d = {}
            while True:
                tt = r(1)[0]
                if tt == 0: return d
                name = payload(8); d[name] = payload(tt)
        if t == 11:
            n = struct.unpack('>i', r(4))[0]; return list(struct.unpack('>%di' % n, r(4 * n)))
        if t == 12:
            n = struct.unpack('>i', r(4))[0]; return list(struct.unpack('>%dq' % n, r(8 * n)))
        raise ValueError(t)
    t = r(1)[0]; payload(8)
    return payload(t)

DIRS = {"east": (1, 0, 0), "west": (-1, 0, 0), "up": (0, 1, 0), "down": (0, -1, 0),
        "south": (0, 0, 1), "north": (0, 0, -1)}

# Sable masses (data/sable/physics_block_properties + block tags), the ones a drone uses
MASS = {
    "create:white_sail": 0.25, "create:sail_frame": 0.25, "minecraft:white_wool": 0.25,
    "create:shaft": 0.5, "create:cogwheel": 0.5, "create:large_cogwheel": 0.5,
    "simulated:swivel_bearing": 0.75, "simulated:docking_connector": 1.0,
    "create:brass_block": 4.0,                                  # in-game kpg (ballast)
    # #sable:light (0.5)
    "minecraft:barrel": 0.5, "create:andesite_funnel": 0.5, "create:brass_funnel": 0.5,
    "create:andesite_encased_shaft": 0.5, "create:andesite_encased_cogwheel": 0.5,
    "create:andesite_encased_large_cogwheel": 0.5, "create:brass_encased_shaft": 0.5,
    "create:brass_encased_cogwheel": 0.5, "create:brass_encased_large_cogwheel": 0.5,
}
def mass_of(name):
    if name in MASS: return MASS[name]
    if name.endswith("_sail") or name.endswith("symmetric_sail"): return 0.25   # #create:windmill_sails
    if name.endswith("_wool"): return 0.25
    return 1.0

def add(a, b): return tuple(x + y for x, y in zip(a, b))
def sub(a, b): return tuple(x - y for x, y in zip(a, b))

def normalise(blocks):
    """Turn the schematic about +y so the gyro props face +x (the model frame's nose):
    a drone saved facing another way gets the same model. Positions, facings, axes and
    direction-named properties (cable sides) all turn with it."""
    g = [p for p, (n, _) in blocks.items() if "gyroscopic_propeller_bearing" in n]
    if not g: return blocks
    f = DIRS[blocks[g[0]][1].get("facing", "east")]
    turns = {(1, 0, 0): lambda v: v, (-1, 0, 0): lambda v: (-v[0], v[1], -v[2]),
             (0, 0, 1): lambda v: (v[2], v[1], -v[0]), (0, 0, -1): lambda v: (-v[2], v[1], v[0])}
    if f not in turns or f == (1, 0, 0): return blocks
    R = turns[f]
    name = {v: k for k, v in DIRS.items()}
    def turnProps(pr):
        out = {}
        for k, v in pr.items():
            if k in DIRS: k = name[R(DIRS[k])]                          # cable sides etc.
            if k in ("facing", "horizontal_facing") and v in DIRS: v = name[R(DIRS[v])]
            elif k == "axis" and v in ("x", "z") and f[2] != 0: v = "z" if v == "x" else "x"
            elif k == "modem" and v.split("_")[0] in DIRS:
                parts = v.split("_"); parts[0] = name[R(DIRS[parts[0]])]; v = "_".join(parts)
            out[k] = v
        return out
    print(f"schematic saved with the props facing {name[f]} - turned so they face east (+x)")
    return {R(p): (n, turnProps(pr)) for p, (n, pr) in blocks.items()}

def hull_boxes(cells):
    """The solid shape as a few boxes (merged runs), for the arm's collision checks."""
    runs = {}
    for (x, y, z) in sorted(cells):
        key = (x, y)
        if key in runs and runs[key][-1][1] == z - 1: runs[key][-1][1] = z
        else: runs.setdefault(key, []).append([z, z])
    boxes = [[x, y, a, x, y, b] for (x, y), rs in runs.items() for a, b in rs]
    merged = True
    while merged:                                   # grow along x, then y, while the faces match
        merged = False
        boxes.sort()
        for i in range(len(boxes)):
            for j in range(len(boxes)):
                A, B = boxes[i], boxes[j]
                if i == j or A is None or B is None: continue
                for ax in (0, 1):
                    o = [k for k in (0, 1, 2) if k != ax]
                    if all(A[k] == B[k] and A[k + 3] == B[k + 3] for k in o) and B[ax] == A[ax + 3] + 1:
                        A[ax + 3] = B[ax + 3]; boxes[j] = None; merged = True; break
            boxes = [b for b in boxes if b is not None]
            if merged: break
    return boxes

def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if len(args) < 2:
        print(__doc__); sys.exit(1)
    root = read_nbt(gzip.open(args[0]).read())
    pal = root["palette"]
    blocks = {}
    for b in root["blocks"]:
        p = pal[b["state"]]
        if p["Name"] == "minecraft:air": continue
        blocks[tuple(b["pos"])] = (p["Name"], p.get("Properties", {}))
    blocks = normalise(blocks)
    def of(kind): return sorted(p for p, (n, _) in blocks.items() if kind in n)

    comp = of("computer_advanced") or of("computer_normal") or of("computer")
    if not comp: sys.exit("no computer in the schematic")
    C = comp[0]
    rel = lambda p: tuple(round(v, 4) for v in sub(p, C))   # block centre relative to computer centre

    gyros = of("gyroscopic_propeller_bearing")
    # --blades=N: a gyro with no blades in the schematic (saved while assembled) gets the v3 disc:
    # wool hub + N/4 sails on each of the 4 arms, in the plane in front of the bearing
    nb = [int(a.split("=")[1]) for a in sys.argv[1:] if a.startswith("--blades=")]
    added = []
    if nb:
        for g in gyros:
            f = DIRS[blocks[g][1].get("facing", "east")]
            hub = add(g, f)
            if hub in blocks: continue
            blocks[hub] = ("minecraft:white_wool", {}); added.append(rel(hub))
            arms = [d for d in DIRS.values() if all(d[i] * f[i] == 0 for i in range(3))]
            for d in arms:
                for k in range(1, nb[0] // 4 + 1):
                    q = tuple(hub[i] + d[i] * k for i in range(3))
                    if q not in blocks: blocks[q] = ("create:white_sail", {"facing": [n for n, v in DIRS.items() if v == f][0]})
    mechb = of("mechanical_bearing") + of("swivel_bearing")
    springs = of("torsion_spring")
    motors = of("creative_motor")
    engines = of("portable_engine")
    rscs = of("rotation_speed_controller")
    relays = of("redstone_relay")
    clutches = of("create:clutch")
    conns = of("docking_connector")
    optic = of("optical_sensor")
    gimbal = of("gimbal_sensor")
    wireless = [p for p in blocks if blocks[p][0] in ("computercraft:wireless_modem_advanced", "computercraft:wireless_modem_normal")]

    # --- prop blades: sails in front of each gyro (on its contraption), not wing
    blade = set()
    props = []
    for g in gyros:
        f = DIRS[blocks[g][1].get("facing", "east")]
        hub = add(g, f)
        disc = set()
        # everything sail/wool in the plane one block in front of the bearing, connected to the hub
        stack = [hub]
        while stack:
            p = stack.pop()
            if p in disc or p not in blocks: continue
            n = blocks[p][0]
            if not ("sail" in n or "wool" in n): continue
            if any(sub(p, hub)[i] * f[i] != 0 for i in range(3)): continue   # stay in the disc plane
            disc.add(p)
            for d in DIRS.values(): stack.append(add(p, d))
        blade |= disc
        nsail = sum(1 for p in disc if "sail" in blocks[p][0])
        radius = max((math.dist(p, hub) for p in disc), default=0)
        props.append({"pos": rel(g), "hub": rel(hub), "axis": f, "sails": nsail, "radius": round(radius, 2), "_g": g})

    # --- control surfaces: symmetric sails connected (via sails) to a bearing's moving face
    surf_of = {}
    surfaces = []
    for b in mechb:
        f = DIRS[blocks[b][1].get("facing", "north")]
        start = add(b, f)
        body, stack = set(), [start]
        while stack:
            p = stack.pop()
            if p in body or p not in blocks: continue
            n = blocks[p][0]
            if "symmetric_sail" not in n: continue
            body.add(p)
            for d in DIRS.values(): stack.append(add(p, d))
        for p in body: surf_of[p] = len(surfaces)
        side = "left" if rel(b)[2] < 0 else "right"
        surfaces.append({"name": "elevon_" + side, "bearing": rel(b), "axis": f, "hinge": rel(b),
                         "sails": sorted(body), "_b": b})

    # --- sails
    sails = []
    for p, (n, pr) in blocks.items():
        if "sail" not in n or p in blade: continue
        if "symmetric" in n:
            ax = pr.get("axis", "y")
            nrm = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}[ax]
            kind = "sym"
        else:
            fac = DIRS[pr.get("facing", "up")]
            nrm = fac
            kind = "wind"
        body = surf_of.get(p)
        sails.append({"pos": rel(p), "n": nrm, "kind": kind,
                      "body": surfaces[body]["name"] if body is not None else ("fin" if kind == "sym" else "wing")})

    # --- sensors
    sensors = []
    for p in optic:
        pr = blocks[p][1]
        tgt = pr.get("target", "wall")
        d = (0, 1, 0) if tgt == "ceiling" else (0, -1, 0) if tgt == "floor" else DIRS[pr.get("facing", "north")]
        r = rel(p)
        role = ("down" if d == (0, -1, 0) else "up" if d == (0, 1, 0) else
                "tail" if d == (-1, 0, 0) else "fwd" if d == (1, 0, 0) else "side")
        if role == "fwd": role = "fwd_left" if r[2] < -1 else "fwd_right" if r[2] > 1 else "fwd_nose"
        sensors.append({"pos": r, "dir": d, "role": role})

    # --- mass properties (first guess)
    M = sum(mass_of(n) for n, _ in blocks.values())
    com = [sum(mass_of(n) * p[i] for p, (n, _) in blocks.items()) / M for i in range(3)]
    I = [[0.0] * 3 for _ in range(3)]
    for p, (n, _) in blocks.items():
        m = mass_of(n); r = [p[i] - com[i] for i in range(3)]; r2 = sum(v * v for v in r)
        for i in range(3):
            for j in range(3):
                I[i][j] += m * ((r2 if i == j else 0) - r[i] * r[j]) + (m / 6 if i == j else 0)
    comRel = tuple(round(c - C[i], 4) for i, c in enumerate(com))

    # --- report
    print(f"schematic {root['size']}  computer at {C}  blocks {len(blocks)}  mass ~{M:.2f}  COM (vs computer) {comRel}")
    wing = [s for s in sails if s["body"] == "wing"]
    fins = [s for s in sails if s["body"] == "fin"]
    print(f"wing sails {len(wing)}  fin sails {len(fins)}  surfaces {[(s['name'], len(s['sails'])) for s in surfaces]}")
    print(f"props {[(p['pos'], p['axis'], p['sails']) for p in props]}")
    print(f"sensors {[(s['role'], s['pos']) for s in sensors]}")
    print(f"motors {len(motors)} engines {len(engines)} rsc {len(rscs)} springs {len(springs)} clutches {len(clutches)} relays {len(relays)} connectors {len(conns)} gimbal {len(gimbal)} wireless {len(wireless)}")
    lift = sum(1 for s in wing if s["kind"] == "wind")
    if lift:
        for p_air in (1.2,):
            V = M * 11 / (0.475 * p_air * lift)
            print(f"estimated level cruise at p={p_air}: {V:.1f} b/s (lift linear in V; ~{lift} lifting sails, mass {M:.1f}, g 11)")

    # warnings
    W = []
    for p in props:
        if p["sails"] == 0: W.append(f"prop at {p['pos']} has NO blades in front of it (assembled when saved? the drone can't fly without them)")
    if added: W.append(f"prop blades ASSUMED (--blades={nb[0]}): hubs {added} - check the real props")
    if not wireless: W.append("NO wireless/ender modem - the drone can't talk to anything or use GPS")
    if not gimbal: W.append("no gimbal sensor (optional)")
    for s in surfaces:
        ns = [x for x in sails if x["body"] == s["name"]]
        bad = [x for x in ns if abs(sum(a * b for a, b in zip(x["n"], (1, 0, 0)))) > 0.9]
        if bad: W.append(f"{s['name']}: {len(bad)} symmetric sails face FORWARD (axis=x) - at bearing angle 0 the elevon is an air brake; lay them flat (axis=y)")
    if not fins: W.append("no fins (vertical symmetric sails, axis=z) - no yaw stability in cruise")
    if not any(s["role"] == "tail" for s in sensors): W.append("no tail-facing optical sensor (height above ground in a hover)")
    if not any(s["role"] == "down" for s in sensors): W.append("no downward (belly) optical sensor")
    for c in conns:
        near = [blocks[add(c, d)][0] for d in DIRS.values() if add(c, d) in blocks]
        if not any("redstone_relay" in n or "computer_" in n for n in near):
            W.append(f"docking connector {c}: nothing that can power it (relay/computer) touches it: {near}")
        if any("optical_sensor" in n for n in near):
            W.append(f"docking connector {c}: an optical sensor touches it - its redstone output can extend the connector")
    # balance (from the flight sim, tools/sim/ctltest.lua with MODEL/COMX/COMY): the COM must
    # sit at the lifting sails' chord station or up to ~0.2 behind it (v3: -1.92 and -2.1 pass,
    # -1.75 fails the cruise turn) and on the prop thrust line (+-0.1), or pitch authority runs
    # out in a hover and the cruise turns diverge. Block masses here are guesses (unknown
    # blocks = 1.0, e.g. CC cables): the drone's `balance` command measures the real COM.
    if lift and props:
        cx = sum(s["pos"][0] for s in wing if s["kind"] == "wind") / lift
        py = sum(p["hub"][1] for p in props) / len(props)
        dx, dy = comRel[0] - cx, comRel[1] - py
        print(f"balance: COM x {comRel[0]:+.2f} vs lifting-sail centroid {cx:+.2f} ({dx:+.2f}); "
              f"COM y {comRel[1]:+.2f} vs prop axles {py:+.2f} ({dy:+.2f})")
        if dx > 0.05 or dx < -0.25:
            W.append(f"COM is {abs(dx):.2f} blocks {'ahead of' if dx > 0 else 'behind'} the lifting sails' centroid "
                     f"(x {cx:+.2f}); move weight {'aft' if dx > 0 else 'forward'} (sim: pass from 0 to 0.2 behind it)")
        if abs(dy) > 0.1:
            W.append(f"COM is {abs(dy):.2f} blocks {'above' if dy > 0 else 'below'} the prop thrust line "
                     f"(y {py:+.2f}); thrust then pitches the drone and uses up the gyro tilt (need +-0.1)")
    # wiring: which peripherals the computer can reach (touching it, or touching a wired
    # modem block with its peripheral switched on that is cabled back to the computer)
    PER = ("creative_motor", "gyroscopic_propeller_bearing", "torsion_spring", "mechanical_bearing", "swivel_bearing",
           "optical_sensor", "docking_connector", "redstone_relay", "wireless_modem", "ender_modem",
           "rotation_speed_controller")   # engines: optional (fuel readout only)
    def isnet(p): return p in blocks and blocks[p][0].split(":")[1] in ("cable", "wired_modem_full")
    # (a cable block with cable=false is a bare modem: it only joins the net through its own side)
    def back(d): return [k for k, v in DIRS.items() if v == tuple(-x for x in d)][0]
    def links(p):
        n, pr = blocks[p]
        for dn, d in DIRS.items():
            q = add(p, d)
            if not isnet(q): continue
            if n.endswith(":cable") and pr.get(dn) != "true": continue
            if blocks[q][0].endswith(":cable") and blocks[q][1].get(back(d)) != "true": continue
            yield q
    net = {add(C, d) for d in DIRS.values() if isnet(add(C, d))}
    stack = list(net)
    while stack:
        for q in links(stack.pop()):
            if q not in net: net.add(q); stack.append(q)
    reach = {add(C, d) for d in DIRS.values() if add(C, d) in blocks}
    for p in net:
        if blocks[p][0].endswith("wired_modem_full") and blocks[p][1].get("peripheral") == "true":
            reach |= {add(p, d) for d in DIRS.values() if add(p, d) in blocks}
        md = blocks[p][1].get("modem", "none")          # a modem on a cable: "<side>_(on|off)[_peripheral]"
        if blocks[p][0].endswith(":cable") and md.endswith("_peripheral"):
            reach.add(add(p, DIRS[md.split("_")[0]]))
    unwired = sorted((blocks[p][0].split(":")[1], rel(p)) for p in blocks if any(k in blocks[p][0] for k in PER) and p not in reach)
    for n, p in unwired:
        W.append(f"not wired to the computer: {n} at {p} (needs a wired modem block touching it, peripheral on, cabled back)")
    # power + fuel (power.lua): engines wired = exact capacity and burn time; fuel stores wired = fuel level
    ew = [rel(p) for p in engines if p in reach]
    stores = [p for p in blocks if blocks[p][0] in ("minecraft:barrel", "minecraft:chest", "create:depot")]
    sw = sorted(blocks[p][0].split(":")[1] for p in stores if p in reach)
    print(f"engines wired {len(ew)}/{len(engines)}{' (capacity + burn time read exactly)' if ew else ' (capacity assumed: 2048 SU per engine; overstress learns it)'}"
          f"; fuel stores wired: {sw or 'none'}")
    if engines and not sw and not ew: W.append("no fuel store or engine is wired - the drone can't see its fuel")
    loose = [rel(p) for p in blocks if isnet(p) and p not in net]
    if loose: W.append(f"cable/modem blocks not connected to the computer's network: {loose}")
    for w in W: print("WARNING:", w)

    # --- write model.lua
    def lv(v): return "{" + ", ".join(f"{x:g}" for x in v) + "}"
    out = []
    out.append("-- generated by tools/dronemodel.py from " + os.path.basename(args[0]) + " - do not edit by hand")
    out.append("-- frame: schematic axes, origin = flight computer block centre (+x nose, +y dorsal, +z right wing)")
    out.append("return {")
    out.append(f"  source = {os.path.basename(args[0])!r},")
    out.append(f"  mass = {M:.3f}, com = {lv(comRel)},")
    out.append("  inertia = {" + ", ".join(lv(tuple(round(v, 3) for v in row)) for row in I) + "},")
    out.append("  sails = {")
    for s in sorted(sails, key=lambda s: (s["body"], s["pos"])):
        out.append(f"    {{pos = {lv(s['pos'])}, n = {lv(s['n'])}, kind = {s['kind']!r}, body = {s['body']!r}}},")
    out.append("  },")
    out.append("  surfaces = {")
    for s in surfaces:
        out.append(f"    {{name = {s['name']!r}, hinge = {lv(s['hinge'])}, axis = {lv(s['axis'])}}},")
    out.append("  },")
    out.append("  props = {")
    for i, p in enumerate(sorted(props, key=lambda p: p["pos"][2])):
        side = "left" if p["pos"][2] < 0 else "right"
        out.append(f"    {{name = {('prop_' + side)!r}, pos = {lv(p['pos'])}, hub = {lv(p['hub'])}, axis = {lv(p['axis'])}, sails = {p['sails']}, radius = {p['radius']}}},")
    out.append("  },")
    out.append("  sensors = {")
    for s in sensors:
        out.append(f"    {{role = {s['role']!r}, pos = {lv(s['pos'])}, dir = {lv(s['dir'])}}},")
    out.append("  },")
    out.append("  connector = " + (f"{{pos = {lv(rel(conns[0]))}, dir = {lv(DIRS[blocks[conns[0]][1].get('facing', 'down')])}}}" if conns else "nil") + ",")
    out.append(f"  engines = {len(engines)},   -- portable engines (power.lua: stress capacity, fuel burn)")
    out.append(f"  gyroFacing = {lv(props[0]['axis']) if props else '{1, 0, 0}'},   -- as built: used to detect a rotated paste")
    hb = hull_boxes({rel(p) for p in blocks})
    out.append(f"  -- solid shape as boxes (block centres lo..hi, inclusive) for the arm's collision checks: {len(hb)}")
    out.append("  hull = {" + ", ".join("{" + ", ".join(f"{v:g}" for v in b) + "}" for b in hb) + "},")
    out.append("  warnings = {" + ", ".join(repr(w) for w in W) + "},")
    out.append("}")
    with open(args[1], "w", encoding="utf-8", newline="\n") as f: f.write("\n".join(out) + "\n")
    print("wrote", args[1])

if __name__ == "__main__":
    main()

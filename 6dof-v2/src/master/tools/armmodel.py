"""Build a kinematic voxel model of the clutch arm from a schematic.

  py -I armmodel.py <clarm.nbt> <out.lua>                  fit to the GPS fixes in `poses`
  py -I armmodel.py <clarm.nbt> <out.lua> --world X Y Z    no fit: the schematic's (0,0,0)
        block is world block X Y Z (read it off the base in game or the region file);
        joints turn + about their bearing's facing (true for every build so far)."""
import gzip, struct, sys, math, itertools
sys.path.insert(0, __file__.rsplit('\\', 1)[0].rsplit('/', 1)[0])
from nbtdump_lib import read_nbt

FACING = {"up": (0, 1, 0), "down": (0, -1, 0), "north": (0, 0, -1), "south": (0, 0, 1),
          "east": (1, 0, 0), "west": (-1, 0, 0)}
COMPUTER_JOINT = {83: 1, 84: 2, 85: 3, 86: 4, 87: 5, 88: 6}

WORLD = None
if len(sys.argv) >= 7 and sys.argv[3] == "--world":
    WORLD = [float(v) for v in sys.argv[4:7]]
# GPS reads this much more than the true world position of the EE computer's
# min corner (the GPS hosts' configured positions; measured 2026-11-30).
GPS_OFF = (0.969, 1.006, 0.026)

data = open(sys.argv[1], 'rb').read()
try: data = gzip.decompress(data)
except Exception: pass
root = read_nbt(data)
pal = root["palette"]

blocks = []   # (x,y,z,name,props,nbt)
for b in root["blocks"]:
    st = pal[b["state"]]
    name = st["Name"].split(":")[-1]
    if name == "air": continue
    blocks.append((tuple(b["pos"]), name, st.get("Properties", {}), b.get("nbt") or {}))
pos_set = {p for p, *_ in blocks}

# glue boxes (world-of-schematic coords: entity pos + from/to)
boxes = []
for e in root["entities"]:
    n = e.get("nbt", {})
    if n.get("id") != "simulated:honey_glue": continue
    px, py, pz = e["pos"]
    f, t = n["From"], n["To"]
    boxes.append(((px + f[0], py + f[1], pz + f[2]), (px + t[0], py + t[1], pz + t[2])))

# --glue x0 y0 z0 x1 y1 z1 (schematic coords, repeatable): extra glue boxes, e.g.
# glue added in game after the schematic was saved
_a = sys.argv
for _i, _v in enumerate(_a):
    if _v == "--glue":
        _g = [float(x) for x in _a[_i + 1:_i + 7]]
        boxes.append(((_g[0], _g[1], _g[2]), (_g[3], _g[4], _g[5])))
        print("extra glue box", _g)

def in_box(p, bx):
    (x0, y0, z0), (x1, y1, z1) = bx
    c = (p[0] + .5, p[1] + .5, p[2] + .5)
    return x0 < c[0] < x1 and y0 < c[1] < y1 and z0 < c[2] < z1

# union boxes that share a block
parent = list(range(len(boxes)))
def find(i):
    while parent[i] != i: parent[i] = parent[parent[i]]; i = parent[i]
    return i
box_blocks = [{p for p in pos_set if in_box(p, bx)} for bx in boxes]
for i, j in itertools.combinations(range(len(boxes)), 2):
    if box_blocks[i] & box_blocks[j]: parent[find(i)] = find(j)
groups = {}
for i in range(len(boxes)): groups.setdefault(find(i), set()).update(box_blocks[i])

# bearings -> joint number via the joint computer on the bearing's parent body
bearings = [(p, FACING[pr["facing"]]) for p, n, pr, _ in blocks if n == "swivel_bearing"]
def group_of(p):
    for g, s in groups.items():
        if p in s: return g
    return None   # base / world

# body for each bearing = the glue group containing its front block
bear_body = {}
for p, f in bearings:
    front = (p[0] + f[0], p[1] + f[1], p[2] + f[2])
    bear_body[p] = group_of(front)

# The body a bearing is MOUNTED on: its glue group - unless that is the same
# group as its front (the glue runs over the bearing into the part it turns):
# then it sits on whatever is below, the base for J1.
def mount_of(p):
    g = group_of(p)
    if g is not None and g == bear_body.get(p):
        print("note: bearing %s is inside its own rotating part's glue - treating it as on the part below" % (p,))
        return None
    return g

# order bearings into a chain base -> tip
chain = []
cur_body = None
while True:
    nxt = [(p, f) for p, f in bearings if mount_of(p) == cur_body and (p, f) not in chain]
    if not nxt: break
    chain.append(nxt[0]); cur_body = bear_body[nxt[0][0]]
assert len(chain) == 6, chain
body_index = {None: 0}
for k, (p, f) in enumerate(chain): body_index[bear_body[p]] = k + 1

# Collision size of a block (1 = full cube). Thin parts - cables, shafts,
# modems - can pass much closer to their neighbours than full blocks.
SIZE = {"cable": 0.4, "shaft": 0.3, "wireless_modem_advanced": 0.4, "wireless_modem_normal": 0.4}
block_size = {p: SIZE.get(n, 1.0) for p, n, pr, nb in blocks}
# A modem is a 3/16-thick plate on the face of the block it's attached to
# (`facing` points at that block): model it at the plate, not the cube.
MODEM_T = 3 / 16
block_shift = {}
for p, n, pr, nb in blocks:
    if n.startswith("wireless_modem") and pr.get("facing") in FACING:
        f = FACING[pr["facing"]]
        k = 0.5 - MODEM_T / 2
        block_shift[p] = (f[0] * k, f[1] * k, f[2] * k)
def centre(p):
    sh = block_shift.get(p, (0, 0, 0))
    return [p[0] + .5 + sh[0], p[1] + .5 + sh[1], p[2] + .5 + sh[2]]

block_body = {}
for p, n, pr, nb in blocks:
    block_body[p] = body_index[group_of(p)]
# Blocks outside every glue box: the base is the loose cluster touching y = 0.
# Any other loose cluster (e.g. an ender modem hanging under a computer) is
# carried by whatever body it is mounted on.
NB6 = [(1,0,0), (-1,0,0), (0,1,0), (0,-1,0), (0,0,1), (0,0,-1)]
loose = {p for p in block_body if block_body[p] == 0}
seen = set()
for start in sorted(loose):
    if start in seen: continue
    comp, stack = set(), [start]
    while stack:
        q = stack.pop()
        if q in comp: continue
        comp.add(q)
        for d in NB6:
            r = (q[0]+d[0], q[1]+d[1], q[2]+d[2])
            if r in loose and r not in comp: stack.append(r)
    seen |= comp
    if min(q[1] for q in comp) == 0: continue          # the base
    votes = {}
    for q in comp:
        for d in NB6:
            r = (q[0]+d[0], q[1]+d[1], q[2]+d[2])
            if r in block_body and block_body[r] > 0: votes[block_body[r]] = votes.get(block_body[r], 0) + 1
    if votes:
        b = max(votes, key=votes.get)
        for q in comp: block_body[q] = b
        print("loose blocks", sorted(comp), "-> body", b)

ee = [p for p, n, pr, nb in blocks if n.startswith("computer") and nb.get("ComputerId") == 90][0]

print("chain:", [(p, f) for p, f in chain])
print("bodies:", {k: sum(1 for v in block_body.values() if v == k) for k in range(7)})
print("EE at", ee, "body", block_body[ee])
for p, n, pr, nb in blocks:
    if n.startswith("computer"): print("  computer", nb.get("ComputerId"), "body", block_body[p])

# ---------- FK ----------
def rot(axis, deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a); x, y, z = axis
    return [[c + x*x*(1-c), x*y*(1-c) - z*s, x*z*(1-c) + y*s],
            [y*x*(1-c) + z*s, c + y*y*(1-c), y*z*(1-c) - x*s],
            [z*x*(1-c) - y*s, z*y*(1-c) + x*s, c + z*z*(1-c)]]
def mm(A, B): return [[sum(A[i][k]*B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
def mv(A, v): return [sum(A[i][k]*v[k] for k in range(3)) for i in range(3)]

def body_transforms(q, signs):
    """List of (R, t) per body 0..6: world = R*p + t (schematic frame)."""
    T = [([[1,0,0],[0,1,0],[0,0,1]], [0,0,0])]
    for k, (p, f) in enumerate(chain):
        Rp, tp = T[-1]
        piv = [p[0] + .5, p[1] + .5, p[2] + .5]
        Rk = rot(f, signs[k] * q[k])          # local rotation about the bearing axis at home
        # body k+1: x -> Tparent( piv + Rk (x - piv) )
        R = mm(Rp, Rk)
        inner = [piv[i] - mv(Rk, piv)[i] for i in range(3)]
        t = [mv(Rp, inner)[i] + tp[i] for i in range(3)]
        T.append((R, t))
    return T

def point(q, signs, p, body):
    R, t = body_transforms(q, signs)[body]
    c = [p[0] + .5, p[1] + .5, p[2] + .5]
    return [mv(R, c)[i] + t[i] for i in range(3)]

if WORLD:
    signs, res, yaw, mirror, ee_off = (1,) * 6, 0.0, 0, 1, [-0.5, -0.5, -0.5]   # ee = min corner
    t = [WORLD[i] + GPS_OFF[i] for i in range(3)]
    print("placed at world", WORLD, "(no GPS fit)")
else:
    # ---------- fit to the demo GPS fixes ----------
    poses = [([30, 15, 25, 30, 20, 45], (-273.685, 85.540, 1806.665)),
             ([-30, -15, -25, -30, -20, -45], (-269.090, 85.335, 1805.695)),
             ([0, 20, -30, 45, 25, 90], (-258.025, 79.185, 1805.520))]
    yaws = {0: [[1,0,0],[0,1,0],[0,0,1]], 90: [[0,0,1],[0,1,0],[-1,0,0]],
            180: [[-1,0,0],[0,1,0],[0,0,-1]], 270: [[0,0,-1],[0,1,0],[1,0,0]]}
    best = []
    for signs in itertools.product([1, -1], repeat=6):
        pts = [point(q, signs, ee, 6) for q, _ in poses]
        for yaw, Y in yaws.items():
            for mirror in (1, -1):
                M = [[Y[i][0]*mirror, Y[i][1], Y[i][2]] for i in range(3)]
                w = [mv(M, p) for p in pts]
                t = [sum(g[i] - w[k][i] for k, (_, g) in enumerate(poses)) / 3 for i in range(3)]
                res = math.sqrt(sum((w[k][i] + t[i] - g[i])**2 for k, (_, g) in enumerate(poses) for i in range(3)) / 3)
                best.append((res, signs, yaw, mirror, t))
    best.sort(key=lambda r: r[0])
    for r in best[:8]: print("fit rms=%.3f signs=%s yaw=%d mirror=%d t=%s" % (r[0], r[1], r[2], r[3], [round(v, 2) for v in r[4]]))

    # Refit with a free GPS-point offset inside the EE body (GPS may not report the
    # block centre): R6*(c+o) + t6 + t = g is linear in (o, t). Least squares 9x6.
    def solve(A, b):
        n = len(A[0])
        M = [[sum(A[r][i]*A[r][j] for r in range(len(A))) for j in range(n)] + [sum(A[r][i]*b[r] for r in range(len(A)))] for i in range(n)]
        for c in range(n):
            piv = max(range(c, n), key=lambda r: abs(M[r][c])); M[c], M[piv] = M[piv], M[c]
            if abs(M[c][c]) < 1e-12: return None
            for r in range(n):
                if r != c:
                    f = M[r][c] / M[c][c]
                    M[r] = [M[r][k] - f*M[c][k] for k in range(n + 1)]
        return [M[i][n] / M[i][i] for i in range(n)]
    refit = []
    for signs_c in itertools.product([1, -1], repeat=6):
        A, b = [], []
        for q, gps in poses:
            R, t6 = body_transforms(q, signs_c)[6]
            c = [ee[0] + .5, ee[1] + .5, ee[2] + .5]
            Rc = mv(R, c)
            for i in range(3):
                A.append([R[i][0], R[i][1], R[i][2]] + [1 if k == i else 0 for k in range(3)])
                b.append(gps[i] - Rc[i] - t6[i])
        x = solve(A, b)
        if not x: continue
        r = math.sqrt(sum((sum(A[k][m]*x[m] for m in range(6)) - b[k])**2 for k in range(9)) / 3)
        if math.sqrt(sum(v*v for v in x[:3])) < 2.0:      # offset must stay within ~the EE block
            refit.append((r, signs_c, x))
    refit.sort(key=lambda r: r[0])
    for r in refit[:6]: print("refit rms=%.3f signs=%s offset=%s t=%s" % (r[0], r[1], [round(v, 2) for v in r[2][:3]], [round(v, 2) for v in r[2][3:]]))
    res, signs, yaw, mirror, t = best[0]
    if refit and refit[0][1] == signs:
        res, ee_off, t = refit[0][0], refit[0][2][:3], refit[0][2][3:]
    else:
        ee_off = [0, 0, 0]
    print("USING signs=%s rms=%.3f ee_off=%s" % (signs, res, [round(v, 2) for v in ee_off]))

# ---------- voxel collision ----------
def world_centers(q):
    T = body_transforms(q, signs)
    out = []
    for p, b in block_body.items():
        R, tt = T[b]
        c = centre(p)
        out.append((mv(R, c)[0] + tt[0], mv(R, c)[1] + tt[1], mv(R, c)[2] + tt[2], b))
    return out

home = world_centers([0] * 6)
contact = set()   # block pairs already touching at home (joint contacts) - never count them
hp = {p: c for p, c in zip(block_body.keys(), home)}
keys = list(block_body.keys())
for i in range(len(keys)):
    for j in range(i + 1, len(keys)):
        a, b = hp[keys[i]], hp[keys[j]]
        if a[3] != b[3] and math.dist(a[:3], b[:3]) < 1.05: contact.add((i, j))
print("home contact pairs:", len(contact))

COLL = 1.0
def collides(q):
    cs = world_centers(q)
    for i in range(len(cs)):
        if cs[i][3] > 0 and cs[i][1] < 0.5: return ("floor", keys[i])
        for j in range(i + 1, len(cs)):
            if cs[i][3] == cs[j][3] or (i, j) in contact: continue
            if math.dist(cs[i][:3], cs[j][:3]) < COLL * (block_size[keys[i]] + block_size[keys[j]]) / 2: return (keys[i], keys[j])
    return None

limits = []
for k in range(6):
    lim = []
    for sgn in (1, -1):
        a = 0
        while a < 180:
            q = [0] * 6; q[k] = sgn * (a + 1)
            if collides(q): break
            a += 1
        lim.append(sgn * a)
    limits.append(lim)
    print("J%d free range %s" % (k + 1, lim))

# ---------- emit Lua model ----------
with open(sys.argv[2], "w") as fo:
    fo.write("-- Generated from %s by armmodel.py: voxel model of the clutch arm.\n" % sys.argv[1].replace("\\", "/").split("/")[-1])
    fo.write("-- Coordinates are schematic-frame block centres at home (all joints 0).\n")
    fo.write("return {\n")
    fo.write("  fit_rms = %.4f,\n" % res)
    fo.write("  signs = {%s},\n" % ", ".join(str(s) for s in signs))
    fo.write("  world = {yaw = %d, mirror = %d, t = {%.4f, %.4f, %.4f}},\n" % (yaw, mirror, *t))
    fo.write("  joints = {\n")
    for p, f in chain:
        fo.write("    {pivot = {%.1f, %.1f, %.1f}, axis = {%d, %d, %d}},\n" % (p[0]+.5, p[1]+.5, p[2]+.5, *f))
    fo.write("  },\n  free = {\n")
    for lo_hi in limits: fo.write("    {%d, %d},\n" % (lo_hi[1], lo_hi[0]))
    fo.write("  },\n  blocks = {\n")
    for p in keys:
        c = centre(p)
        fo.write("    {%.3f, %.3f, %.3f, %d, %.1f},\n" % (c[0], c[1], c[2], block_body[p], block_size[p]))
    fo.write("  },\n  contact = {\n")
    for i, j in sorted(contact): fo.write("    {%d, %d},\n" % (i + 1, j + 1))
    # ee = the point GPS actually reports, in schematic home coords (fitted offset)
    fo.write("  },\n  ee = {%.3f, %.3f, %.3f},\n" % (ee[0]+.5+ee_off[0], ee[1]+.5+ee_off[1], ee[2]+.5+ee_off[2]))
    # the tool: EE computer centre and the direction it points (last bearing's facing)
    # tip = how far the physical end is from the EE centre along d (plus a modem plate on the end)
    d6 = chain[-1][1]
    beyond = (ee[0] + d6[0], ee[1] + d6[1], ee[2] + d6[2])
    tip = 0.5 + (MODEM_T if beyond in block_shift and block_body.get(beyond) == 6 else 0)
    # a docking connector on the end: the working tip is ITS outer face, a whole block further
    if block_body.get(beyond) == 6 and any(p == beyond and n == "docking_connector" for p, n, pr, nb in blocks):
        tip = 1.5
    fo.write("  tool = {c = {%.1f, %.1f, %.1f}, d = {%d, %d, %d}, tip = %.4f},\n" % (ee[0]+.5, ee[1]+.5, ee[2]+.5, *d6, tip))
    if WORLD: fo.write("  base_w = {%d, %d, %d},\n" % tuple(int(v) for v in WORLD))
    fo.write("}\n")
print("wrote", sys.argv[2])

if __name__ == "__main__" and "--test" in sys.argv:
    tests = [[0]*6, [30,15,25,30,20,45], [-30,-15,-25,-30,-20,-45], [0,20,-30,45,25,90],
             [45,0,0,0,0,0], [0,20,0,0,0,0], [0,-20,0,0,0,0], [0,0,30,0,0,0], [0,0,-30,0,0,0],
             [0,0,0,0,30,0], [0,0,0,0,-30,0], [0,90,0,0,0,0], [0,60,90,0,0,0], [0,60,-120,0,0,0],
             [0,0,120,0,0,0], [0,0,0,0,150,0]]
    for q in tests:
        print(q, "->", collides(q) or "clear", " EE", [round(v, 2) for v in (lambda p: [p[i] + t[i] for i in range(3)])(point(q, signs, (ee[0]+ee_off[0], ee[1]+ee_off[1], ee[2]+ee_off[2]), 6))])

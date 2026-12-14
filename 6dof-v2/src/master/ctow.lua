-- Towing for the clutch arm: once `dock ... tow X Y Z` has latched onto a ship,
-- move the ship (its docking connector) to X Y Z, let go, back straight out and
-- go home.
--
--   * LEVEL-ISH (default): the tool moves in a straight line. Preferred: the
--     ship's orientation fixed (dead level, passengers stay on their feet) with
--     the smallest turn about a vertical axis through the connector if needed.
--     If that can't be reached, the ship may tilt up to TILT_MAX degrees from
--     level on the way (a bump that peaks mid-way) and, failing that, arrive up
--     to TILT_MAX off level. A ship that starts tilted is levelled on the way.
--   * FREE (`free` flag): any orientation; the arm picks the easiest pose at the
--     destination and gets there in joint space.
-- Smooth: the path is timed with ramps from the ship's docked dynamics (one
-- ring period of the slowest joint, so the swing a ramp starts cancels out)
-- and every joint is kept under TOW_JMAX deg/s.
--
-- The ship's shape isn't available (cc_sable gives mass, centre of mass and the
-- inertia tensor, not the blocks), so it's estimated as the box with the same
-- mass and inertia, oriented like the ship. Every tow pose is checked against
-- that box: the arm mustn't enter it, and it mustn't hit the ground or any
-- obstacle. A solid box with the same inertia is a little BIGGER than a hollow
-- hull, so the estimate errs on the safe side.
local M = {}
local C, kin, ik, cdemo

M.TOW_V    = 1.0     -- blocks/s along the path (default). Slow tows were steppy: at 1:4 gearing
                     -- 1 RSC RPM = 1.5 deg/s and the RSC only takes whole RPM, so a joint creeping
                     -- at 0-3 RPM jumps between a few coarse speeds. Faster = smoother.
M.TOW_JMAX = 25      -- deg/s, any joint, while carrying a ship
M.TILT_MAX = 30      -- deg from level the ship may tilt (default mode)
M.STEP     = 0.2     -- blocks between planned poses (the joints interpolate smoothly between)
M.RETREAT  = 2       -- blocks to back straight out after letting go
M.YAWS     = {0, 15, -15, 30, -30, 45, -45, 60, -60, 90, -90, 120, -120, 150, -150, 180}
M.HULL_MARGIN = 0.1  -- blocks of air kept between the arm and the estimated hull
M.HULL_SCALE = 0.85  -- the solid box with the ship's inertia is bigger than a (mostly hollow) hull
M.HULL_MAX = 60      -- a box bigger than this along any side = the estimate's nonsense: ignore it

local REF_BODY = {1, 0, 0}   -- a tool-frame direction across the tool axis (fixes the roll)
local SWING = "the arm would have to swing round into a different pose"

function M.init(ctx) C = ctx kin, ik, cdemo = ctx.kin, ctx.ik, ctx.cdemo end

local function add(a, b) return {a[1] + b[1], a[2] + b[2], a[3] + b[3]} end
local function sub(a, b) return {a[1] - b[1], a[2] - b[2], a[3] - b[3]} end
local function mul(a, s) return {a[1] * s, a[2] * s, a[3] * s} end
local function dot(a, b) return a[1] * b[1] + a[2] * b[2] + a[3] * b[3] end
local function len(a) return math.sqrt(dot(a, a)) end
local function sd(a, b) local d = (b - a) % 360 if d > 180 then d = d - 360 end return d end
local function rotY(v, a) local c, s = math.cos(a), math.sin(a) return {c * v[1] + s * v[3], v[2], -s * v[1] + c * v[3]} end
local function mv(R, v) return {R[1][1] * v[1] + R[1][2] * v[2] + R[1][3] * v[3], R[2][1] * v[1] + R[2][2] * v[2] + R[2][3] * v[3], R[3][1] * v[1] + R[3][2] * v[2] + R[3][3] * v[3]} end
local function mtv(R, v) return {R[1][1] * v[1] + R[2][1] * v[2] + R[3][1] * v[3], R[1][2] * v[1] + R[2][2] * v[2] + R[3][2] * v[3], R[1][3] * v[1] + R[2][3] * v[2] + R[3][3] * v[3]} end
local function qrot(q, v)   -- q = {x,y,z,w}
    local x, y, z, w = q.x, q.y, q.z, q.w
    return {(1 - 2*(y*y + z*z))*v[1] + 2*(x*y - z*w)*v[2] + 2*(x*z + y*w)*v[3],
            2*(x*y + z*w)*v[1] + (1 - 2*(x*x + z*z))*v[2] + 2*(y*z - x*w)*v[3],
            2*(x*z - y*w)*v[1] + 2*(y*z + x*w)*v[2] + (1 - 2*(x*x + y*y))*v[3]}
end
local function yield() if C.yield then C.yield() end end
local function unwrapNear(q, near) for _, j in ipairs({1, 4, 6}) do q[j] = near[j] + sd(near[j], q[j]) end return q end

-- ---------- the ship as a box (from its mass properties) ----------
-- Jacobi eigen-decomposition of a symmetric 3x3: values, vectors (columns)
local function eigen3(A)
    local a = {{A[1][1], A[1][2], A[1][3]}, {A[2][1], A[2][2], A[2][3]}, {A[3][1], A[3][2], A[3][3]}}
    local V = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}
    for _ = 1, 50 do
        local p, q, big = 1, 2, math.abs(a[1][2])
        if math.abs(a[1][3]) > big then p, q, big = 1, 3, math.abs(a[1][3]) end
        if math.abs(a[2][3]) > big then p, q, big = 2, 3, math.abs(a[2][3]) end
        if big < 1e-9 then break end
        local th = 0.5 * math.atan2(2 * a[p][q], a[q][q] - a[p][p])
        local c, s = math.cos(th), math.sin(th)
        for k = 1, 3 do
            local akp, akq = a[k][p], a[k][q]
            a[k][p], a[k][q] = c * akp - s * akq, s * akp + c * akq
        end
        for k = 1, 3 do
            local apk, aqk = a[p][k], a[q][k]
            a[p][k], a[q][k] = c * apk - s * aqk, s * apk + c * aqk
        end
        for k = 1, 3 do
            local vkp, vkq = V[k][p], V[k][q]
            V[k][p], V[k][q] = c * vkp - s * vkq, s * vkp + c * vkq
        end
    end
    return {a[1][1], a[2][2], a[3][3]}, V
end

-- Box with the ship's mass and inertia, in the frame of the arm's last body at
-- pose q0 (so it moves with the tool). msg = the beacon's last message.
-- Ships that send their own shape (hull.o = their model origin in the world, hull.boxes =
-- {x0,y0,z0, x1,y1,z1} block-centre boxes in their frame, turned by the message's q): one
-- part per box, and a sample point in every block (ground / obstacle checks). The boxes come
-- only every few messages, so the last ones per ship are kept.
M.shapes = {}
function M.noteShape(msg)
    local h = type(msg) == "table" and msg.hull
    if type(h) == "table" and type(h.boxes) == "table" and msg.id then M.shapes[msg.id] = h.boxes end
end
local function shapeBox(msg, h, boxes, q0)
    local q = {x = msg.qx or 0, y = msg.qy or 0, z = msg.qz or 0, w = msg.qw or 1}
    local T6 = kin.transforms(q0)[6]
    local function toTool(pw) return mtv(T6.R, sub(ik.toSchem(pw), T6.t)) end
    local axW = {qrot(q, {1, 0, 0}), qrot(q, {0, 1, 0}), qrot(q, {0, 0, 1})}
    local axT = {mtv(T6.R, axW[1]), mtv(T6.R, axW[2]), mtv(T6.R, axW[3])}
    local box = {parts = {}, pts = {}, mass = h.mass or 0}
    local lo, hi = {1e9, 1e9, 1e9}, {-1e9, -1e9, -1e9}
    local o = {h.o[1], h.o[2], h.o[3]}
    for _, b in ipairs(boxes) do
        local cM = {(b[1] + b[4]) / 2, (b[2] + b[5]) / 2, (b[3] + b[6]) / 2}
        local cW = add(o, qrot(q, cM))
        box.parts[#box.parts + 1] = {L = {b[4] - b[1] + 1, b[5] - b[2] + 1, b[6] - b[3] + 1}, axes = axT, c = toTool(cW)}
        for x = b[1], b[4] do for y = b[2], b[5] do for z = b[3], b[6] do
            local pW = add(o, qrot(q, {x, y, z}))
            box.pts[#box.pts + 1] = toTool(pW)
            for k = 1, 3 do lo[k], hi[k] = math.min(lo[k], pW[k] - 0.5), math.max(hi[k], pW[k] + 0.5) end
        end end end
    end
    box.L = {hi[1] - lo[1], hi[2] - lo[2], hi[3] - lo[3]}
    box.world = {lo = lo, hi = hi, c = {(lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2, (lo[3] + hi[3]) / 2}}
    return box
end
-- drop the parts the arm already touches where it holds the ship (the blocks round the
-- connectors), and the sample points already in the ground or an obstacle (the ground
-- model is a little off there): what's left is still checked
local ptProblem
function M.pruneBox(q0, box)
    if not (box and box.parts) then return box, 0 end
    local keep, n = {}, 0
    for _, pt in ipairs(box.parts) do
        if M.hullProblem(q0, {parts = {pt}, pts = {}}) then n = n + 1 else keep[#keep + 1] = pt end
    end
    box.parts = keep
    local T6 = kin.transforms(q0)[6]
    local pts = {}
    for _, p0 in ipairs(box.pts) do
        if ptProblem(T6.R, T6.t, p0) then n = n + 1 else pts[#pts + 1] = p0 end
    end
    box.pts = pts
    return box, n
end

function M.hullBox(msg, q0)
    local h = msg and msg.hull
    M.noteShape(msg)
    local boxes = type(h) == "table" and h.o and (h.boxes or M.shapes[msg.id])
    if boxes then return shapeBox(msg, h, boxes, q0) end
    if type(h) ~= "table" or type(h.I) ~= "table" or not h.mass or h.mass <= 0 then return nil, "no mass data from the ship" end
    local I = {{h.I[1], h.I[2], h.I[3]}, {h.I[4], h.I[5], h.I[6]}, {h.I[7], h.I[8], h.I[9]}}
    local lam, V = eigen3(I)
    local L = {}
    for i = 1, 3 do
        local j, k = i % 3 + 1, (i + 1) % 3 + 1
        L[i] = M.HULL_SCALE * math.sqrt(math.max(0.25, 6 * (lam[j] + lam[k] - lam[i]) / h.mass))
        if L[i] > M.HULL_MAX then return nil, string.format("size estimate %.0f blocks - ignored", L[i]) end
    end
    local q = {x = msg.qx or 0, y = msg.qy or 0, z = msg.qz or 0, w = msg.qw or 1}
    local T6 = kin.transforms(q0)[6]
    local cS = ik.toSchem({h.cx, h.cy, h.cz})
    local box = {L = L, axes = {}, c = mtv(T6.R, sub(cS, T6.t)), mass = h.mass}
    for i = 1, 3 do
        local aw = qrot(q, {V[1][i], V[2][i], V[3][i]})      -- principal axis: ship frame -> world
        box.axes[i] = mtv(T6.R, aw)                            -- -> the tool body's frame
    end
    -- world-space bounding box of the estimate, to compare with the real ship (F3)
    local lo, hi = {1e9, 1e9, 1e9}, {-1e9, -1e9, -1e9}
    for _, sx in ipairs({-0.5, 0.5}) do for _, sy in ipairs({-0.5, 0.5}) do for _, sz in ipairs({-0.5, 0.5}) do
        local p = {h.cx, h.cy, h.cz}
        local sg = {sx, sy, sz}
        for i = 1, 3 do
            local aw = qrot(q, {V[1][i], V[2][i], V[3][i]})
            p = add(p, mul(aw, sg[i] * L[i]))
        end
        for k = 1, 3 do lo[k], hi[k] = math.min(lo[k], p[k]), math.max(hi[k], p[k]) end
    end end end
    box.world = {lo = lo, hi = hi, c = {h.cx, h.cy, h.cz}}
    -- surface sample points (tool-body frame), ~300 of them
    local area = 2 * (L[1] * L[2] + L[2] * L[3] + L[1] * L[3])
    local sp = math.max(1, math.sqrt(area / 300))
    box.pts = {}
    for f = 1, 3 do
        local u, v = f % 3 + 1, (f + 1) % 3 + 1
        for _, side in ipairs({-0.5, 0.5}) do
            local nu, nv = math.max(1, math.ceil(L[u] / sp)), math.max(1, math.ceil(L[v] / sp))
            for iu = 0, nu do for iv = 0, nv do
                local co = {0, 0, 0}
                co[f], co[u], co[v] = side * L[f], (iu / nu - 0.5) * L[u], (iv / nv - 0.5) * L[v]
                local p = box.c
                for k = 1, 3 do p = add(p, mul(box.axes[k], co[k])) end
                box.pts[#box.pts + 1] = p
            end end
        end
    end
    return box
end

-- Problem with the ship (box) at arm pose q: arm inside it, it in the ground or an obstacle.
-- off (optional): the ship shifted by this much (world axes), the arm left where it is.
function M.hullProblem(q, box, off)
    if not box then return nil end
    local T = kin.transforms(q)
    local R6, t6 = T[6].R, T[6].t
    if off then t6 = add(t6, off) end
    -- the arm (bodies 0-5) must stay out of the box (every part of it)
    for _, part in ipairs(box.parts or {box}) do
        local c = add(mv(R6, part.c), t6)
        local ax = {}
        for k = 1, 3 do ax[k] = mv(R6, part.axes[k]) end
        for _, b in ipairs(kin.model.blocks) do
            local body = b[4]
            if body < 6 then
                local p = {b[1], b[2], b[3]}
                if body > 0 then p = add(mv(T[body].R, p), T[body].t) end
                local d = sub(p, c)
                local inside = true
                for k = 1, 3 do
                    if math.abs(dot(d, ax[k])) > part.L[k] / 2 + M.HULL_MARGIN + 0.5 * (b[5] or 1) then inside = false break end
                end
                if inside then return string.format("the arm (J%d) would hit the ship", body) end
            end
        end
    end
    -- the ship must stay out of the ground and the obstacles
    for _, p0 in ipairs(box.pts) do
        local why = ptProblem(R6, t6, p0)
        if why then return why end
    end
    return nil
end
ptProblem = function(R6, t6, p0)
    local p = add(mv(R6, p0), t6)
    if kin.FLOOR_Y and p[2] < kin.FLOOR_Y - 0.5 then return "the ship would hit the ground" end   -- FLOOR_Y is a block centre
    local key = math.floor(p[1]) .. "," .. math.floor(p[2]) .. "," .. math.floor(p[3])
    local obs = kin.obstacles or {}
    if obs[key] then return "the ship would hit " .. tostring(obs[key]) end
    return nil
end

-- ---------- planning ----------
-- one pose: tool tip at `tip` (world), axis `dir`, REF_BODY toward `ref`
local function poseAt(tip, dir, ref, prev)
    local q = ik.solve(tip, dir, {ref = prev, fast = true})
    if q then unwrapNear(q, prev) end
    if not q or ik.jointDist(prev, q) > 10 then
        q = ik.solve(tip, dir, {ref = prev})
        if q then unwrapNear(q, prev) end
    end
    if not q then return nil, "the arm can't reach that far" end
    q[6] = ik.rollFaceTo(q, REF_BODY, ref, prev[6])
    q[6] = prev[6] + sd(prev[6], q[6])
    if ik.jointDist(prev, q) > 10 then return nil, SWING end
    return q
end

-- rotation matrices
local function axisRot(k, a)                 -- about unit axis k by a radians (Rodrigues)
    local c, s, t = math.cos(a), math.sin(a), 1 - math.cos(a)
    local x, y, z = k[1], k[2], k[3]
    return {{t*x*x + c, t*x*y - s*z, t*x*z + s*y},
            {t*x*y + s*z, t*y*y + c, t*y*z - s*x},
            {t*x*z - s*y, t*y*z + s*x, t*z*z + c}}
end
local function mm(A, B)
    local R = {}
    for i = 1, 3 do R[i] = {} for j = 1, 3 do R[i][j] = A[i][1] * B[1][j] + A[i][2] * B[2][j] + A[i][3] * B[3][j] end end
    return R
end
local UPW = {0, 1, 0}
local function tiltOf(u) return math.deg(math.acos(math.max(-1, math.min(1, u[2] / math.max(1e-9, len(u)))))) end

-- Straight-line move of the whole tool+ship by `delta` (world) while its
-- orientation follows Rfn(s) (a rotation about `pivot`, s = 0..1). With up0
-- (the ship's up), the ship's tilt from level is kept within tiltMax.
function M.rotPath(q0, delta, pivot, Rfn, box, up0, tiltMax)
    return M.genPath(q0, pivot, function(s) return add(pivot, mul(delta, s)) end, Rfn, box, up0, tiltMax)
end

-- General carried path: the point `pivot` (e.g. the ship's connector) follows
-- posFn(s) while the whole tool+ship turns by Rfn(s).
function M.genPath(q0, pivot, posFn, Rfn, box, up0, tiltMax, minSteps)
    local tip0S, dir0 = ik.tool(q0)
    local tip0 = ik.toWorld(tip0S)
    local ref0 = ik.faceWorld(q0, REF_BODY)
    local r0 = sub(tip0, pivot)
    local delta = {0, 0, 0}
    local function tipAt(s) return add(mv(Rfn(s), r0), posFn(s)) end
    -- path length, for the step count
    local L, last = 0, tip0
    for k = 1, 24 do
        local p = tipAt(k / 24)
        L, last = L + len(sub(p, last)), p
    end
    local n = math.max(2, minSteps or 2, math.ceil(L / M.STEP))
    local poses, tips = {q0}, {tip0}
    local prev, worstTilt = q0, up0 and tiltOf(up0) or 0
    for i = 1, n do
        if i % 5 == 0 then yield() end
        local s = i / n
        local R = Rfn(s)
        if up0 then
            local t = tiltOf(mv(R, up0))
            if t > tiltMax then return nil, string.format("the ship would tilt %.0f deg", t), s end
            worstTilt = math.max(worstTilt, t)
        end
        -- Near poses where two joints line up (J1 and J4, say) a small move needs big
        -- joint motions, which looked like a flip at full step size: split the step
        -- in halves (up to 3 times) first - a real flip stays big however small.
        local function stepTo(sA, qA, sB, depth)
            local RB = Rfn(sB)
            local tip = tipAt(sB)
            local q, why = poseAt(tip, mv(RB, dir0), mv(RB, ref0), qA)
            if q then return {{q, tip}} end
            if depth < 3 and why == SWING then
                local mid = (sA + sB) / 2
                local a1, w1 = stepTo(sA, qA, mid, depth + 1)
                if not a1 then return nil, w1 end
                local a2, w2 = stepTo(mid, a1[#a1][1], sB, depth + 1)
                if not a2 then return nil, w2 end
                for _, e in ipairs(a2) do a1[#a1 + 1] = e end
                return a1
            end
            return nil, why
        end
        local got, why = stepTo((i - 1) / n, prev, s, 0)
        if not got then return nil, why, s end
        for _, e in ipairs(got) do
            local bad = kin.poseProblem(e[1]) or M.hullProblem(e[1], box)
            if bad then return nil, bad, s end
            poses[#poses + 1], tips[#tips + 1] = e[1], e[2]
        end
        prev = got[#got][1]
    end
    return poses, tips, worstTilt
end

-- fixed orientation (+ a turn about the vertical through pivot)
function M.levelPath(q0, delta, yawDeg, pivot, box)
    local yaw = math.rad(yawDeg or 0)
    return M.rotPath(q0, delta, pivot, function(s) return axisRot(UPW, yaw * s) end, box)
end

-- Arc plans: the connector travels round J1's axis (radius, angle and height
-- blended, like the ferry) and the ship turns about the vertical WITH the arm,
-- so its orientation relative to the arm barely changes - the natural way for
-- this arm to carry something. Flat (only levelling a ship that started tilted).
function M.arcPlans(S0, S1, up0, axis)
    local function polar(p) local dx, dz = p[1] - axis[1], p[3] - axis[3] return math.sqrt(dx * dx + dz * dz), math.atan2(dz, dx) end
    local r0, a0 = polar(S0)
    local r1, a1 = polar(S1)
    local da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
    local tilt0 = tiltOf(up0)
    local levAxis = {-up0[3], 0, up0[1]}
    local la = len(levAxis)
    local levAng = math.rad(tilt0)
    if la > 1e-6 then levAxis = mul(levAxis, 1 / la) else levAxis, levAng = {1, 0, 0}, 0 end
    local plans = {}
    for _, longWay in ipairs({false, true}) do
        local d = da
        if longWay then d = da - (da >= 0 and 2 * math.pi or -2 * math.pi) end
        for _, shape in ipairs({{0, 0}, {1.5, 0}, {0, 3}, {1.5, 3}, {3, 0}, {0, 6}}) do
            local bump, pull = shape[1], shape[2]
            plans[#plans + 1] = {yaw = math.floor(math.deg(d) + 0.5), bump = bump, pull = pull, endTilt = 0, longWay = longWay,
                pos = function(s)
                    local r = r0 + (r1 - r0) * s - pull * math.sin(math.pi * s)
                    local a = a0 + d * s
                    return {axis[1] + r * math.cos(a), S0[2] + (S1[2] - S0[2]) * s + bump * math.sin(math.pi * s), axis[3] + r * math.sin(a)}
                end,
                -- turning by d about +Y moves the radial direction a0 -> a0+d in this world's x/z
                fn = function(s) return mm(axisRot(UPW, -d * s), axisRot(levAxis, levAng * s)) end}
        end
    end
    return plans
end

-- Candidate orientation plans for the default mode, flattest first:
-- {label, Rfn}. up0 = the ship's up now.
function M.tiltPlans(up0, delta, facing)
    local plans = {}
    local tilt0 = tiltOf(up0)
    -- levelling: the rotation taking up0 to straight up (fraction f of it)
    local levAxis = {up0[2] * 0 - up0[3] * 1, up0[3] * 0 - up0[1] * 0, up0[1] * 1 - up0[2] * 0}   -- up0 x Y
    local la = len(levAxis)
    local levAng = math.rad(tilt0)
    if la > 1e-6 then levAxis = mul(levAxis, 1 / la) else levAxis, levAng = {1, 0, 0}, 0 end
    local function lev(f, s) return axisRot(levAxis, levAng * f * s) end
    -- tilt bumps: about the horizontal axis across the travel (or across the connector if travel is vertical)
    local h = {-delta[3], 0, delta[1]}
    if len(h) < 1e-3 then h = {-facing[3], 0, facing[1]} end
    if len(h) < 1e-3 then h = {1, 0, 0} end
    h = mul(h, 1 / len(h))
    local h2 = {-h[3], 0, h[1]}                          -- the other horizontal axis
    -- how flat to end: fully, else leave up to 15 / 30 deg (never more than now)
    local ends = {{1, 0}}
    for _, keep in ipairs({15, M.TILT_MAX}) do
        if tilt0 > keep + 0.5 then ends[#ends + 1] = {(tilt0 - keep) / tilt0, keep} end
    end
    if tilt0 > 0.5 and tilt0 <= M.TILT_MAX and #ends == 1 then ends[#ends + 1] = {0, tilt0} end
    local yaws = {0, 15, -15, 30, -30, 45, -45, 60, -60, 90, -90, 120, -120, 180}
    for _, e in ipairs(ends) do
        local f, endTilt = e[1], e[2]
        for _, yaw in ipairs(yaws) do
            local y = math.rad(yaw)
            plans[#plans + 1] = {yaw = yaw, bump = 0, endTilt = endTilt,
                fn = function(s) return mm(axisRot(UPW, y * s), lev(f, s)) end}
        end
        for _, yaw in ipairs({0, 30, -30}) do
            for _, axis in ipairs({h, h2}) do
                for _, b in ipairs({15, -15, M.TILT_MAX, -M.TILT_MAX}) do
                    local y, bb = math.rad(yaw), math.rad(b)
                    plans[#plans + 1] = {yaw = yaw, bump = b, endTilt = endTilt,
                        fn = function(s) return mm(mm(axisRot(UPW, y * s), axisRot(axis, bb * math.sin(math.pi * s))), lev(f, s)) end}
                end
            end
        end
    end
    return plans, tilt0
end

-- Joint-space path q0 -> q1 (free mode), checked every degree.
function M.jointPath(q0, q1, box, tipOf)
    local d, maxD = {}, 0
    for j = 1, 6 do d[j] = q1[j] - q0[j] maxD = math.max(maxD, math.abs(d[j])) end
    local n = math.max(2, math.ceil(maxD))
    local poses, tips = {}, {}
    for i = 0, n do
        if i % 10 == 0 then yield() end
        local q = {}
        for j = 1, 6 do q[j] = q0[j] + d[j] * i / n end
        if i > 0 then
            local bad = kin.poseProblem(q) or M.hullProblem(q, box)
            if bad then return nil, bad, i / n end
        end
        poses[#poses + 1], tips[#tips + 1] = q, tipOf(q)
    end
    return poses, tips
end

-- Time a path (poses + the tool tip's world positions) at V blocks/s with the
-- given ramp, keeping every joint under TOW_JMAX.
function M.timePath(poses, tips, V, ramp)
    local dist = {0}
    for i = 2, #tips do dist[i] = dist[i - 1] + len(sub(tips[i], tips[i - 1])) end
    if dist[#dist] < 1e-3 then return nil end
    for _ = 1, 8 do
        local qs = {}
        cdemo.timeLeg(poses, dist, V, qs, ramp)
        local worst = 0
        for i = 2, #qs do
            for j = 1, 6 do worst = math.max(worst, math.abs(qs[i][j] - qs[i - 1][j]) / cdemo.DT) end
        end
        if worst <= M.TOW_JMAX then return qs, V, (#qs - 1) * cdemo.DT end
        V = V * M.TOW_JMAX / worst * 0.95
    end
    return nil
end

-- Time a path with speed v = vfn(done, total) (blocks/s), accelerating from
-- rest over `accel` (blocks/s^2); joints kept under TOW_JMAX. Used for the glide
-- in (fast, slowing as the connectors meet) and the retreat (slow, speeding up).
function M.timeProfile(poses, tips, vfn, accel)
    local n = #poses
    local dist = {0}
    for i = 2, n do dist[i] = dist[i - 1] + len(sub(tips[i], tips[i - 1])) end
    local total = dist[n]
    if total < 1e-3 then return nil end
    for _ = 1, 6 do
        local tt = {0}
        for i = 2, n do
            local ds = dist[i] - dist[i - 1]
            local mid = (dist[i] + dist[i - 1]) / 2
            local v = math.max(0.02, math.min(vfn(mid, total), math.sqrt(2 * accel * math.max(mid, 1e-3))))
            tt[i] = tt[i - 1] + ds / v
        end
        local qs = {}
        local k = 1
        local T = tt[n]
        local steps = math.max(1, math.ceil(T / cdemo.DT))
        for i = 0, steps do
            local t = math.min(T, i * cdemo.DT)
            while k < n - 1 and tt[k + 1] < t do k = k + 1 end
            local f = (tt[k + 1] > tt[k]) and (t - tt[k]) / (tt[k + 1] - tt[k]) or 0
            f = math.max(0, math.min(1, f))
            local q = {}
            for j = 1, 6 do q[j] = poses[k][j] + (poses[k + 1][j] - poses[k][j]) * f end
            qs[#qs + 1] = q
        end
        local worst = 0
        for i = 2, #qs do for j = 1, 6 do worst = math.max(worst, math.abs(qs[i][j] - qs[i - 1][j]) / cdemo.DT) end end
        if worst <= M.TOW_JMAX then return qs, T end
        local f = M.TOW_JMAX / worst * 0.95
        local old = vfn
        vfn = function(d, tot) return old(d, tot) * f end
    end
    return nil
end

-- The ramp from the ship's docked dynamics: one ring period of the slowest
-- joint. A constant-acceleration ramp lasting a whole period cancels the swing
-- it starts (1.5 periods was a little better for the bare arm's own coarse
-- RPM steps, but with a ship on the end the periods get long - 3 s+).
function M.rampFor(profile)
    local slow = nil
    if profile and profile.joints then
        for _, r in pairs(profile.joints) do
            if r.freq and r.freq > 0 then slow = math.min(slow or math.huge, r.freq) end
        end
    end
    if not slow then return 2.0 end
    return math.max(1.0, math.min(3.0, 1.0 / slow))
end

-- run a timed path; true if it completed
local function run(qs)
    local res = C.runTraj(qs, cdemo.DT, {checked = true})
    return res and C.isPowered()
end

-- ---------- the whole tow ----------
-- a = {q0, S0 (ship connector, world), dest (world), free, speed, profile,
--      box, note(text), dockPose(tr, gap, prev), tr (beacon connector msg), gap}
function M.tow(a)
    local delta = sub(a.dest, a.S0)
    local V = a.speed or M.TOW_V
    local ramp = M.rampFor(a.profile)
    C.say(string.format("Towing the ship %.1f blocks (%s), ramps %.1fs from its dynamics...",
        len(delta), a.free and "free orientation" or "as level as reachable", ramp))
    a.note(string.format("tow delta=%.2f,%.2f,%.2f free=%s ramp=%.2f box=%s", delta[1], delta[2], delta[3],
        tostring(a.free), ramp, a.box and string.format("%.1fx%.1fx%.1f", a.box.L[1], a.box.L[2], a.box.L[3]) or "none"))
    local poses, tips, why
    if not a.free then
        -- the ship's up: its as-built up (+Y) turned by its live orientation
        local m = a.msg or {}
        local up0 = m.qw and qrot({x = m.qx, y = m.qy, z = m.qz, w = m.qw}, {0, 1, 0}) or UPW
        local plans, tilt0 = M.tiltPlans(up0, delta, {a.tr.dx or 1, a.tr.dy or 0, a.tr.dz or 0})
        local tiltMax = math.max(M.TILT_MAX, tilt0 + 1)
        local far = -1
        local ax = a.axis or {-272.5, 0, 1808.5}
        local arcs = M.arcPlans(a.S0, a.dest, up0, ax)
        local all = {}
        for _, pl in ipairs(arcs) do all[#all + 1] = pl end
        for _, pl in ipairs(plans) do all[#all + 1] = pl end
        plans = all
        local endOK = {}
        for k, pl in ipairs(plans) do
            C.ui.task(string.format("Tow: planning (%d/%d)%s%s", k, #plans,
                pl.yaw ~= 0 and string.format(" turn %+d", pl.yaw) or "", pl.bump ~= 0 and string.format(" tilt %+d", pl.bump) or ""))
            local worst
            -- cheap pre-check: can the arm hold the ship at the END of this plan at all?
            local R1 = pl.fn(1)
            local key = string.format("%.3f,%.3f,%.3f", R1[1][1], R1[1][3], R1[3][1])
            local P1 = pl.pos and pl.pos(1) or a.dest
            if endOK[key] == nil then
                local tip0S, dir0 = ik.tool(a.q0)
                local tip0 = ik.toWorld(tip0S)
                local tipE = add(mv(R1, sub(tip0, a.S0)), P1)
                local qe = ik.solve(tipE, mv(R1, dir0), {ref = a.q0})
                endOK[key] = qe and not M.hullProblem(qe, a.box) and true or false
            end
            if not endOK[key] then
                poses, tips, worst = nil, "the arm can't hold the ship at the destination that way", 0
            elseif pl.pos then
                poses, tips, worst = M.genPath(a.q0, a.S0, pl.pos, pl.fn, a.box, up0, tiltMax)
            else
                poses, tips, worst = M.rotPath(a.q0, delta, a.S0, pl.fn, a.box, up0, tiltMax)
            end
            if not poses and (worst or 0) > far then
                far = worst or 0
                local how = {}
                if pl.yaw ~= 0 then how[#how + 1] = string.format("turned %+d deg", pl.yaw) end
                if pl.bump ~= 0 then how[#how + 1] = string.format("tilted %+d deg mid-way", pl.bump) end
                why = string.format("%s %.1f blocks into the %.1f-block tow%s", tostring(tips), far * len(delta), len(delta),
                    #how > 0 and (" (best try: ship " .. table.concat(how, ", ") .. ")") or "")
            end
            if poses then
                local bits = {}
                if pl.pos then bits[#bits + 1] = string.format("swinging it round the arm %+d deg%s", pl.yaw, pl.longWay and " (the long way)" or "")
                elseif pl.yaw ~= 0 then bits[#bits + 1] = string.format("turning it %+d deg", pl.yaw) end
                if worst > 1 then bits[#bits + 1] = string.format("tilting up to %.0f deg on the way", worst) end
                if pl.endTilt > 0.5 then bits[#bits + 1] = string.format("ending %.0f deg off level", pl.endTilt) end
                C.say(#bits == 0 and "Keeping the ship dead level." or ((worst <= 1 and pl.endTilt <= 0.5) and ("Keeping the ship level: " .. table.concat(bits, ", ") .. ".") or ("Keeping the ship as level as reachable: " .. table.concat(bits, ", ") .. ".")))
                a.note(string.format("tow plan %d %s yaw=%d bump=%.1f pull=%.1f endtilt=%.1f worsttilt=%.1f start_tilt=%.1f", k, pl.pos and "arc" or "line",
                    pl.yaw, pl.bump, pl.pull or 0, pl.endTilt, worst, tilt0))
                break
            end
        end
    else
        -- free: the easiest pose at the destination, then a straight joint-space move
        local best
        local n0 = {a.tr.dx, a.tr.dy, a.tr.dz}
        for _, yaw in ipairs({0, 30, -30, 60, -60, 90, -90, 180}) do
            for _, tilt in ipairs({0, 30, -30}) do
                local n = rotY(n0, math.rad(yaw))
                if tilt ~= 0 then
                    -- tilt about the horizontal axis across n
                    local h = {-n[3], 0, n[1]}
                    local hl = len(h)
                    if hl > 1e-6 then
                        h = mul(h, 1 / hl)
                        local t = math.rad(tilt)
                        local c, s = math.cos(t), math.sin(t)
                        local cr = {h[2] * n[3] - h[3] * n[2], h[3] * n[1] - h[1] * n[3], h[1] * n[2] - h[2] * n[1]}
                        n = add(add(mul(n, c), mul(cr, s)), mul(h, dot(h, n) * (1 - c)))
                    end
                end
                local up = a.tr.ux and rotY({a.tr.ux, a.tr.uy, a.tr.uz}, math.rad(yaw)) or nil
                local tr = {x = a.dest[1], y = a.dest[2], z = a.dest[3], dx = n[1], dy = n[2], dz = n[3],
                            ux = up and up[1], uy = up and up[2], uz = up and up[3]}
                local q1 = a.dockPose(tr, a.gap, a.q0)
                if q1 then
                    unwrapNear(q1, a.q0)
                    local cost = ik.jointDist(a.q0, q1)
                    if not best or cost < best.cost then best = {q = q1, cost = cost} end
                end
                yield()
            end
        end
        if best then
            C.ui.task("Tow: checking the free path")
            local where
            poses, tips, where = M.jointPath(a.q0, best.q, a.box, function(q) return ik.tipWorld(q) end)
            if not poses then why = string.format("%s %.0f%% of the way through the move", tostring(tips), (where or 0) * 100) end
        else
            why = "the destination is out of reach"
        end
    end
    if not poses then
        C.err("Can't tow there: " .. tostring(why) .. (a.free and "" or " - add 'free' to allow any orientation (more than 30 deg of tilt)"))
        a.note("tow refused: " .. tostring(why))
        return false
    end
    local qs, Vused, dur = M.timePath(poses, tips, V, ramp)
    if not qs then C.err("Can't time the tow path") return false end
    if Vused < V * 0.99 then C.say(string.format("(slowed to %.2f blocks/s to keep every joint under %d deg/s)", Vused, M.TOW_JMAX)) end
    C.ui.task(string.format("Towing: %.1fs", dur))
    a.note(string.format("tow run %d samples %.1fs V=%.2f", #qs, dur, Vused))
    local ok = run(qs)
    a.note("tow " .. (ok and "done" or "STOPPED"))
    return ok, qs[#qs]
end

-- ---------- orient: turn the held ship so its `n` (e.g. its nose) points straight up ----------
M.ORIENT_DEGS = 10    -- deg/s the ship turns at (a wing 14 blocks out moves ~2.5 blocks/s)
M.ORIENT_SHIFTS = {{0, 0, 0}, {0, 1, 0}, {0, 2, 0}, {0, 3, 0}, {"in", 1.5}, {"out", 1.5}, {"in", 1.5, 1.5}, {"out", 1.5, 1.5}, {0, -1, 0}}
-- a = {q0, pivot (connector, world), n (world), box, profile, axis (J1's), note(text)}
-- returns ok, why, qEnd
function M.orient(a)
    local n = mul(a.n, 1 / math.max(1e-9, len(a.n)))
    local ang = math.acos(math.max(-1, math.min(1, n[2])))
    if math.deg(ang) < 1 then return true, "already pointing up", a.q0 end
    local k = {n[2] * 0 - n[3] * 1, n[3] * 0 - n[1] * 0, n[1] * 1 - n[2] * 0}     -- n x up
    if len(k) < 1e-6 then k = {1, 0, 0} else k = mul(k, 1 / len(k)) end
    local inward = {(a.axis or a.pivot)[1] - a.pivot[1], 0, (a.axis or a.pivot)[3] - a.pivot[3]}
    if len(inward) < 1e-6 then inward = {1, 0, 0} else inward = mul(inward, 1 / len(inward)) end
    local steps = math.ceil(math.deg(ang) / 3)
    local tip0S, dir0 = ik.tool(a.q0)
    local tip0 = ik.toWorld(tip0S)
    local best, far, tries = nil, -1, 0
    local t0 = os.clock()
    for _, yaw in ipairs({0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180}) do
        local y = math.rad(yaw)
        local Rfn = function(s) return mm(axisRot(UPW, y * s), axisRot(k, ang * s)) end
        local R1 = Rfn(1)
        for _, sh in ipairs(M.ORIENT_SHIFTS) do
            local d = sh
            if sh[1] == "in" or sh[1] == "out" then d = add(mul(inward, sh[1] == "in" and sh[2] or -sh[2]), {0, sh[3] or 0, 0}) end
            tries = tries + 1
            C.ui.task(string.format("Orient: planning (%d) turn %+d, shift %.1f %.1f %.1f", tries, yaw, d[1], d[2], d[3]))
            -- cheap pre-check: can the arm hold it there at all?
            local tipE = add(mv(R1, sub(tip0, a.pivot)), add(a.pivot, d))
            local qe = ik.solve(tipE, mv(R1, dir0), {ref = a.q0})
            if qe and not kin.poseProblem(qe) and not M.hullProblem(qe, a.box) then
                local poses, tips, where = M.genPath(a.q0, a.pivot, function(s) return add(a.pivot, mul(d, s)) end, Rfn, a.box, nil, nil, steps)
                if poses then best = {poses = poses, yaw = yaw, d = d} break end
                if (where or 0) > far then far, best = where or 0, {why = tips, yaw = yaw} end
            end
            yield()
            -- the straight turn didn't work: turn it upright where it is in joint space (no
            -- wrist flip half way), before trying other spins and shifts
            if yaw == 0 and tries == 1 and a.face and a.noseB then
                local P0, f0 = a.pivot, a.f0
                local qU, uwhy = M.launchQ(a, {p = P0, u = f0}, false)
                if qU then
                    a.note(string.format("orient in place by joints (deg=%.1f)", math.deg(ang)))
                    local ok, why, qe = M.jointMove(a.q0, {qU}, a.box, a.profile, a.note)
                    if ok then return true, why, qe end
                    a.note("joint turn: " .. tostring(why))
                else
                    a.note("joint turn: " .. tostring(uwhy))
                end
            end
            if os.clock() - t0 > M.ORIENT_BUDGET then break end
        end
        if best and best.poses then break end
        if os.clock() - t0 > M.ORIENT_BUDGET then
            a.note(string.format("planning budget (%ds) used after %d tries", M.ORIENT_BUDGET, tries))
            break
        end
    end
    if not (best and best.poses) then
        local why = best and string.format("%s %.0f%% of the way round (best try: turned %+d deg)", tostring(best.why), far * 100, best.yaw)
            or "the arm can't hold the ship pointing up anywhere near here"
        a.note("orient refused: " .. why)
        return false, why
    end
    -- time it by the turn, not the tip (which hardly moves): ORIENT_DEGS, joints under TOW_JMAX
    local N = #best.poses
    local deg = math.deg(ang)
    local pseudo = {}
    for i = 1, N do pseudo[i] = {deg * (i - 1) / (N - 1), 0, 0} end
    local qs, Vused, dur = M.timePath(best.poses, pseudo, M.ORIENT_DEGS, M.rampFor(a.profile))
    if not qs then return false, "can't time the turn" end
    C.say(string.format("Turning the ship %.0f deg to point up%s%s, %.0fs...", deg,
        best.yaw ~= 0 and string.format(", spun %+d deg", best.yaw) or "",
        len(best.d) > 0.01 and string.format(", connector moved %.1f %.1f %.1f", best.d[1], best.d[2], best.d[3]) or "", dur))
    a.note(string.format("orient deg=%.1f yaw=%d shift=%.1f,%.1f,%.1f poses=%d dur=%.1f", deg, best.yaw, best.d[1], best.d[2], best.d[3], N, dur))
    C.ui.task(string.format("Turning the ship: %.0fs", dur))
    local ok = run(qs)
    return ok, ok and "done" or "stopped", qs[#qs]
end

-- ---------- launch spot ----------
-- A launch spot = where the arm's connector centre goes (world) and the horizontal
-- direction it faces (out from the arm, toward the ship). At the spot the held ship's
-- nose points straight up whatever roll it latched at: the tool's whole orientation is
-- fixed by connector -> out and nose -> up, so it's solved fresh for every launch.
M.LAUNCH_CLIMB = 12     -- blocks straight up the ship must be able to climb clear of the arm
M.LAUNCH_JDEG = 12      -- deg/s (largest joint) moving the ship to the spot
M.ORIENT_BUDGET = 30    -- s of planning before orient gives up looking for more ways round
local function cross(a, b) return {a[2] * b[3] - a[3] * b[2], a[3] * b[1] - a[1] * b[3], a[1] * b[2] - a[2] * b[1]} end
local function unit(a) local l = len(a) if l < 1e-9 then return nil end return mul(a, 1 / l) end
-- rotation R with R*fb = fw and R*nb ~ nw (nb, nw made square to fb, fw)
local function frameFrom(fb, nb, fw, nw)
    local nb2 = unit(sub(nb, mul(fb, dot(nb, fb))))
    local nw2 = unit(sub(nw, mul(fw, dot(nw, fw))))
    if not (nb2 and nw2) then return nil end
    local B = {fb, nb2, cross(fb, nb2)}
    local W = {fw, nw2, cross(fw, nw2)}
    local R = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}
    for i = 1, 3 do for j = 1, 3 do
        R[i][j] = W[1][i] * B[1][j] + W[2][i] * B[2][j] + W[3][i] * B[3][j]
    end end
    return R
end

-- arm pose holding the ship at `spot` ({p = connector centre, u = out}). a = {q0, face
-- (connector normal, tool body frame), noseB (the ship's nose, tool body frame), box}.
-- Returns q or nil, why. climb = also check the ship can rise straight up from there.
function M.launchQ(a, spot, climb)
    local u = unit({spot.u[1], 0, spot.u[3]})
    if not u then return nil, "bad direction" end
    local R = frameFrom(a.face, a.noseB, u, UPW)
    if not R then return nil, "the ship's nose is along the connector" end
    local d = mv(R, ik.TOOL_D)
    local cW = sub(spot.p, u)                                 -- the end computer's centre (world)
    local tip = add(cW, mul(d, ik.TIP))
    local q = ik.solve(tip, d, {ref = a.q0})
    if not q then return nil, "out of reach" end
    -- J6 roll: turn whichever of (connector, nose) lies across the tool axis to where it
    -- belongs (a connector on the tool axis itself - the "top" side - doesn't turn with J6)
    local rb, rw = a.face, u
    if math.abs(dot(a.noseB, ik.TOOL_D)) < math.abs(dot(a.face, ik.TOOL_D)) then rb, rw = a.noseB, UPW end
    q[6] = ik.rollFaceTo(q, rb, rw, a.q0[6])
    q = unwrapNear(q, a.q0)
    -- did it get there?
    local T6 = kin.transforms(q)[6]
    local _, _, c = ik.tool(q)
    local pc = ik.toWorld(add(c, mv(T6.R, a.face)))
    if len(sub(pc, spot.p)) > 0.3 then return nil, string.format("can't reach it (%.1f off)", len(sub(pc, spot.p))) end
    local nose = mv(T6.R, a.noseB)
    if nose[2] < math.cos(math.rad(3)) then return nil, "can't point the nose up there" end
    local bad = kin.poseProblem(q) or M.hullProblem(q, a.box)
    if bad then return nil, bad end
    if climb then
        for dy = 1, M.LAUNCH_CLIMB do
            local b2 = M.hullProblem(q, a.box, {0, dy, 0})
            if b2 then return nil, string.format("no room to climb (%d up: %s)", dy, b2) end
        end
    end
    return q
end

-- The fixed launch pose qf = {J1..J5}: J6 turned so the ship's nose points straight up,
-- checked against the arm, the ground and obstacles (and room to climb). Returns q or nil, why.
function M.launchFixed(a, qf, climb)
    local q = {qf[1], qf[2], qf[3], qf[4], qf[5], 0}
    q[6] = ik.rollFaceTo(q, a.noseB, UPW, a.q0[6])
    q = unwrapNear(q, a.q0)
    local nose = mv(kin.transforms(q)[6].R, a.noseB)
    if nose[2] < math.cos(math.rad(3)) then
        return nil, string.format("J6 can only get the nose to %.0f deg off vertical here (the tool axis isn't level?)", math.deg(math.acos(math.max(-1, math.min(1, nose[2])))))
    end
    local bad = kin.poseProblem(q) or M.hullProblem(q, a.box)
    if bad then return nil, bad end
    if climb then
        for dy = 1, M.LAUNCH_CLIMB do
            local b2 = M.hullProblem(q, a.box, {0, dy, 0})
            if b2 then return nil, string.format("no room to climb (%d up: %s)", dy, b2) end
        end
    end
    return q
end

-- Move the held ship q0 -> each pose in `targets` in turn, straight in joint space (no
-- wrist flips on the way), every degree checked against the arm, the ground and obstacles.
-- All legs are planned before anything moves; it stops at each via pose.
function M.jointMove(q0, targets, box, profile, note)
    local legs, from, total = {}, q0, 0
    for i, t in ipairs(targets) do
        local q1 = unwrapNear({t[1], t[2], t[3], t[4], t[5], t[6]}, from)
        local poses, why, at = M.jointPath(from, q1, box, function() return {0, 0, 0} end)
        if not poses then return false, string.format("leg %d: %s %.0f%% of the way", i, tostring(why), (at or 0) * 100) end
        local pseudo, acc = {{0, 0, 0}}, 0
        for k = 2, #poses do
            local m = 0
            for j = 1, 6 do m = math.max(m, math.abs(poses[k][j] - poses[k - 1][j])) end
            acc = acc + m
            pseudo[k] = {acc, 0, 0}
        end
        if acc >= 0.05 then
            local qs, _, dur = M.timePath(poses, pseudo, M.LAUNCH_JDEG, M.rampFor(profile))
            if not qs then return false, "can't time leg " .. i end
            legs[#legs + 1] = {qs = qs, deg = acc, dur = dur}
            total = total + dur
        end
        from = q1
    end
    if #legs == 0 then return true, "already there", from end
    if note then
        local t = {}
        for i, l in ipairs(legs) do t[i] = string.format("%.0fdeg/%.1fs", l.deg, l.dur) end
        note(string.format("jointmove legs=%d %s total=%.1f", #legs, table.concat(t, " "), total))
    end
    for i, l in ipairs(legs) do
        C.ui.task(string.format("Moving the ship: leg %d/%d, %.0fs", i, #legs, l.dur))
        if not run(l.qs) then return false, "stopped", nil end
    end
    return true, "done", from
end

-- Find a launch spot in front of the arm (J1 = 0 points the arm east, +x): the connector
-- out from the J1 axis, the ship nose-up, clear of the arm, the ground and obstacles,
-- with room to climb straight up. Prefers straight in front, and a spot whose neighbours
-- (a block in or out, up or down) are clear too. a = launchQ's + axis (J1 axis point).
M.LAUNCH_DIRS = {0, 10, -10, 20, -20, 30, -30, 45, -45}
M.LAUNCH_R = {5, 16}     -- blocks out from the J1 axis (connector centre)
M.LAUNCH_DY = {-4, 10}   -- blocks above/below the shoulder
function M.findLaunch(a)
    local tries = 0
    for _, th in ipairs(M.LAUNCH_DIRS) do
        local t = math.rad(th)
        local u = {math.cos(t), 0, math.sin(t)}
        local ok = {}
        local function at(r, dy)
            local k = r .. "," .. dy
            if ok[k] == nil then
                tries = tries + 1
                if tries % 5 == 0 then yield() end
                local spot = {p = {a.axis[1] + u[1] * r, a.axis[2] + dy, a.axis[3] + u[3] * r}, u = u}
                ok[k] = M.launchQ(a, spot, true) ~= nil
            end
            return ok[k]
        end
        local best, bestS
        for r = M.LAUNCH_R[1], M.LAUNCH_R[2] do
            C.ui.task(string.format("Launch spot: looking %+d deg, %d out (%d tried)", th, r, tries))
            for dy = M.LAUNCH_DY[1], M.LAUNCH_DY[2] do
                if at(r, dy) then
                    local n = 0
                    for _, nb in ipairs({{r - 1, dy}, {r + 1, dy}, {r, dy - 1}, {r, dy + 1}}) do
                        if nb[1] >= M.LAUNCH_R[1] and nb[1] <= M.LAUNCH_R[2] and nb[2] >= M.LAUNCH_DY[1] and nb[2] <= M.LAUNCH_DY[2] and at(nb[1], nb[2]) then n = n + 1 end
                    end
                    -- clear all round, then closer in and lower (less reach, quicker to get to)
                    local sc = n * 100 - r * 2 - math.abs(dy - 2)
                    if n == 4 and (not bestS or sc > bestS) then best, bestS = {r = r, dy = dy}, sc end
                end
            end
        end
        if best then
            local spot = {p = {a.axis[1] + u[1] * best.r, a.axis[2] + best.dy, a.axis[3] + u[3] * best.r}, u = u, deg = th, r = best.r, dy = best.dy}
            return spot, tries
        end
    end
    return nil, tries
end

-- Back straight out along the connector's axis (orientation fixed), then home.
function M.leave(q, facing, note)
    C.ui.task("Backing away from the ship")
    local poses, tips = M.levelPath(q, mul(facing, -M.RETREAT), 0, {0, 0, 0}, nil)
    if poses then
        -- slow while the connectors part, then faster as it gets clear
        local qs = M.timeProfile(poses, tips, function(d, tot) return 0.2 + 1.3 * math.min(1, d / 1.0) end, 1.5)
        if qs and not run(qs) then return false end
        q = qs and qs[#qs] or q
    else
        C.warn("Can't back straight out (" .. tostring(tips) .. ") - going home directly")
    end
    C.ui.task("Going home")
    C.sync(1)
    local from = {}
    for j = 1, 6 do from[j] = C.angles[j] or q[j] end
    local legs = cdemo.planHome(from)
    if not legs then C.err("No clear way home from here - move a joint away first (j n deg)") return false end
    for _, l in ipairs(legs) do
        local r = C.move({l[1], l[2], l[3], l[4], l[5], l[6]}, {checked = true})
        if not C.isPowered() or not r or next(r) == nil then return false end
    end
    note("home")
    return true
end

return M

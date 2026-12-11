-- ik: inverse kinematics for the clutch arm (master 89), on top of armkin's
-- voxel model. Numerical (damped least squares on finite differences), so it
-- uses the exact built geometry, offsets and all, instead of an idealised arm.
--
-- Frames
--   schematic: armmodel.lua's coordinates (block centres at x.5).
--   world:     real block coordinates. A block at schematic cell (i, j, k) is the
--              world block (i, j, k) + BASE_W (armmodel.lua's base_w, read off
--              the base in the region file: computer 89 is world -278 56 1807).
--   (The GPS frame used by `where` is offset from the world frame by about one
--   block in x and y - the GPS hosts' configured positions - so targets here are
--   always world coordinates, never GPS readings.)
--
-- The tool is the EE computer (90) on body 6: its centre is TOOL_C, it points
-- along TOOL_D (out of the arm), and its working face - the "tip" - is half a
-- block further on. A pose is asked for as tip position + tool direction; J6
-- (roll about the tool axis) doesn't move the tip and is left as given.
local M = {}
local kin

-- Defaults are the clarm3 build; armmodel.lua's base_w / tool override them.
M.BASE_W = {-278, 56, 1804}
M.TOOL_C = {5.5, 21.5, 1.5}
M.TOOL_D = {0, 1, 0}
M.TIP    = 0.5        -- tip = centre + TIP * direction (model: + the modem plate on the end)

function M.init(k)
    kin = k
    local m = k.model
    if m.base_w then M.BASE_W = m.base_w end
    if m.tool then M.TOOL_C, M.TOOL_D, M.TIP = m.tool.c, m.tool.d, m.tool.tip or M.TIP end
end

local function mv(A, v)
    return {A[1][1]*v[1] + A[1][2]*v[2] + A[1][3]*v[3],
            A[2][1]*v[1] + A[2][2]*v[2] + A[2][3]*v[3],
            A[3][1]*v[1] + A[3][2]*v[2] + A[3][3]*v[3]}
end

function M.toSchem(w) local B = M.BASE_W return {w[1] - B[1], w[2] - B[2], w[3] - B[3]} end
function M.toWorld(s) local B = M.BASE_W return {s[1] + B[1], s[2] + B[2], s[3] + B[3]} end

-- Tool at pose q (schematic frame): tip point, unit direction, centre.
function M.tool(q)
    local T = kin.transforms(q)
    local R, t = T[6].R, T[6].t
    local c = mv(R, M.TOOL_C)
    c = {c[1] + t[1], c[2] + t[2], c[3] + t[3]}
    local d = mv(R, M.TOOL_D)
    return {c[1] + M.TIP * d[1], c[2] + M.TIP * d[2], c[3] + M.TIP * d[3]}, d, c
end

-- J6 roll that lines the tool cube up with the world's block grid, nearest to
-- `near` degrees. J6 spins the cube about the tool axis without moving the tip,
-- so this only changes which way the cube's faces point. A cube looks the same
-- every 90 deg, so there's always an aligned roll within 45 deg of `near`.
-- (If the tool axis itself is tilted off-grid, it lines up as well as it can:
-- the world axis closest to perpendicular to the tool.)
local function dot(a, b) return a[1]*b[1] + a[2]*b[2] + a[3]*b[3] end
local function cross(a, b) return {a[2]*b[3] - a[3]*b[2], a[3]*b[1] - a[1]*b[3], a[1]*b[2] - a[2]*b[1]} end
function M.alignRoll(q, near)
    near = near or 0
    local T = kin.transforms({q[1], q[2], q[3], q[4], q[5], 0})
    local R = T[6].R
    local d = mv(R, M.TOOL_D)                          -- tool axis (= J6 axis)
    local side = (math.abs(M.TOOL_D[1]) < 0.5) and {1, 0, 0} or {0, 1, 0}
    local u = mv(R, side)                              -- a cube face normal across the tool axis
    -- the world axis that lies most nearly across the tool axis
    local best, bestLen = nil, -1
    for _, w in ipairs({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}) do
        local k = dot(w, d)
        local p = {w[1] - k * d[1], w[2] - k * d[2], w[3] - k * d[3]}
        local l = math.sqrt(dot(p, p))
        if l > bestLen then best, bestLen = p, l end
    end
    best = {best[1] / bestLen, best[2] / bestLen, best[3] / bestLen}
    local a = math.deg(math.atan2(dot(cross(u, best), d), dot(u, best)))   -- turn u onto that axis
    -- cube symmetry: any multiple of 90 more is just as aligned; take the one nearest `near`
    local k = math.floor((near - a) / 90 + 0.5)
    return a + 90 * k
end

-- J6 roll that turns a given face of the tool cube (normal `faceBody`, in the
-- EE body frame, across the tool axis) toward world direction `want` (e.g.
-- straight up), nearest to `near` degrees. A single face has no 90 deg
-- symmetry, so only whole turns are interchangeable.
function M.rollFaceTo(q, faceBody, want, near)
    near = near or 0
    local T = kin.transforms({q[1], q[2], q[3], q[4], q[5], 0})
    local R = T[6].R
    local d = mv(R, M.TOOL_D)
    local u = mv(R, faceBody)
    local k = dot(want, d)
    local w = {want[1] - k * d[1], want[2] - k * d[2], want[3] - k * d[3]}
    local l = math.sqrt(dot(w, w))
    if l < 1e-6 then return near end                   -- want is along the tool axis: roll doesn't matter
    w = {w[1] / l, w[2] / l, w[3] / l}
    local a = math.deg(math.atan2(dot(cross(u, w), d), dot(u, w)))
    return a + 360 * math.floor((near - a) / 360 + 0.5)
end

-- World direction a body-frame vector points in at pose q.
function M.faceWorld(q, faceBody)
    local T = kin.transforms(q)
    return mv(T[6].R, faceBody)
end

-- Tip in world coordinates.
function M.tipWorld(q) local tip, d = M.tool(q) return M.toWorld(tip), d end

local function norm180(a) return (a + 180) % 360 - 180 end
M.norm180 = norm180

local function clampLimits(q)
    for i = 1, 6 do
        local l = kin.LIMITS[i]
        if l[1] > -180 or l[2] < 180 then
            if q[i] < l[1] then q[i] = l[1] elseif q[i] > l[2] then q[i] = l[2] end
        end
    end
end

-- Solve n x n linear system A x = b (Gaussian elimination, partial pivoting).
local function solve(A, b, n)
    for c = 1, n do
        local p = c
        for r = c + 1, n do if math.abs(A[r][c]) > math.abs(A[p][c]) then p = r end end
        A[c], A[p] = A[p], A[c]
        b[c], b[p] = b[p], b[c]
        local piv = A[c][c]
        if math.abs(piv) < 1e-12 then return nil end
        for r = c + 1, n do
            local f = A[r][c] / piv
            if f ~= 0 then
                for k = c, n do A[r][k] = A[r][k] - f * A[c][k] end
                b[r] = b[r] - f * b[c]
            end
        end
    end
    local x = {}
    for r = n, 1, -1 do
        local s = b[r]
        for k = r + 1, n do s = s - A[r][k] * x[k] end
        x[r] = s / A[r][r]
    end
    return x
end

M.W_DIR = 8          -- weight of direction error (unit vector) vs tip error (blocks)
M.POS_TOL = 0.004    -- blocks
M.DIR_TOL = 0.002    -- |d - want| (about 0.1 deg)

-- residual (6) for pose q against target tip p (schematic) and direction dw
local function residual(q, p, dw)
    local tip, d = M.tool(q)
    local wd = M.W_DIR
    return {tip[1] - p[1], tip[2] - p[2], tip[3] - p[3],
            wd * (d[1] - dw[1]), wd * (d[2] - dw[2]), wd * (d[3] - dw[3])}, tip, d
end

-- One local solve from `seed`. Returns q (J1..J5 solved, J6 kept), err, dirErr.
function M.solveFrom(seed, p, dw, iters)
    local q = {}
    for i = 1, 6 do q[i] = seed[i] or 0 end
    local lambda = 0.5
    local r, tip, d = residual(q, p, dw)
    local function cost(rr) local s = 0 for i = 1, 6 do s = s + rr[i] * rr[i] end return s end
    local c = cost(r)
    local H = 0.05      -- deg finite difference
    for _ = 1, iters or 60 do
        local pe = math.sqrt(r[1]^2 + r[2]^2 + r[3]^2)
        local de = math.sqrt(r[4]^2 + r[5]^2 + r[6]^2) / M.W_DIR
        if pe < M.POS_TOL and de < M.DIR_TOL then break end
        -- Jacobian (6 x 5), per degree
        local J = {}
        for i = 1, 6 do J[i] = {} end
        for k = 1, 5 do
            local qq = {q[1], q[2], q[3], q[4], q[5], q[6]}
            qq[k] = qq[k] + H
            local r2 = residual(qq, p, dw)
            for i = 1, 6 do J[i][k] = (r2[i] - r[i]) / H end
        end
        -- (J^T J + lambda I) dq = -J^T r
        local improved = false
        for _ = 1, 8 do
            local A, b = {}, {}
            for a = 1, 5 do
                A[a] = {}
                for bb = 1, 5 do
                    local s = 0
                    for i = 1, 6 do s = s + J[i][a] * J[i][bb] end
                    A[a][bb] = s + (a == bb and lambda or 0)
                end
                local s = 0
                for i = 1, 6 do s = s + J[i][a] * r[i] end
                b[a] = -s
            end
            local dq = solve(A, b, 5)
            if not dq then lambda = lambda * 10 else
                local step = 0
                for k = 1, 5 do step = math.max(step, math.abs(dq[k])) end
                local scale = step > 20 and 20 / step or 1      -- at most 20 deg per step
                local qn = {q[1], q[2], q[3], q[4], q[5], q[6]}
                for k = 1, 5 do qn[k] = qn[k] + dq[k] * scale end
                clampLimits(qn)
                local rn, tn, dn = residual(qn, p, dw)
                local cn = cost(rn)
                if cn < c then
                    q, r, tip, d, c = qn, rn, tn, dn, cn
                    lambda = math.max(1e-4, lambda * 0.3)
                    improved = true
                    break
                end
                lambda = lambda * 10
            end
        end
        if not improved then break end
    end
    local pe = math.sqrt(r[1]^2 + r[2]^2 + r[3]^2)
    local de = math.sqrt(r[4]^2 + r[5]^2 + r[6]^2) / M.W_DIR
    for _, i in ipairs({1, 4, 6}) do q[i] = norm180(q[i]) end
    return q, pe, de
end

-- Seeds: the reference pose first, then elbow/wrist families at 8 base headings.
local SHAPES = {
    {40, 60, 0, 60}, {-40, -60, 0, -60}, {60, 40, 0, 90}, {-60, -40, 0, -90},
    {20, 90, 0, 70}, {-20, -90, 0, -70}, {80, -40, 0, 120}, {-80, 40, 0, -120},
}

local function jointDist(a, b)
    local s = 0
    for i = 1, 6 do
        local d = (b[i] or 0) - (a[i] or 0)
        if i == 1 or i == 4 or i == 6 then d = norm180(d) end
        s = s + d * d * (i <= 3 and 1 or 0.3)
    end
    return math.sqrt(s)
end
M.jointDist = jointDist

-- Best collision-free solution for world tip `pw`, tool direction `dir`
-- (unit, world axes). opts.ref = pose to stay close to (default home),
-- opts.check(q) -> nil | reason (extra checks, e.g. obstacles), opts.q6 = roll,
-- opts.fast = only try seeding from ref (for dense path tracking).
function M.solve(pw, dir, opts)
    opts = opts or {}
    local p = M.toSchem(pw)
    local ln = math.sqrt(dir[1]^2 + dir[2]^2 + dir[3]^2)
    local dw = {dir[1] / ln, dir[2] / ln, dir[3] / ln}
    local ref = opts.ref or {0, 0, 0, 0, 0, 0}
    local q6 = opts.q6 or ref[6] or 0
    local seeds = {{ref[1], ref[2], ref[3], ref[4], ref[5], q6}}
    if not opts.fast then
        for h = 0, 7 do
            for _, s in ipairs(SHAPES) do
                seeds[#seeds + 1] = {h * 45 - 180, s[1], s[2], s[3], s[4], q6}
            end
        end
    end
    local best, bestCost, why
    for _, s in ipairs(seeds) do
        if M.yield then M.yield() end   -- CC: long searches must let the computer breathe
        local q, pe, de = M.solveFrom(s, p, dw, opts.iters)
        if pe < M.POS_TOL * 3 and de < M.DIR_TOL * 3 then
            local bad = kin.poseProblem(q) or (opts.check and opts.check(q))
            if bad then why = why or bad
            else
                local c = jointDist(ref, q)
                if not best or c < bestCost then best, bestCost = q, c end
                if opts.fast then break end
            end
        end
    end
    if not best then return nil, why or "out of reach" end
    return best
end

return M

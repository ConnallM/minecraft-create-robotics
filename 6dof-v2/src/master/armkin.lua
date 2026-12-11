-- armkin: kinematics + self-collision guard for the clutch arm (master 89).
--
-- Uses armmodel.lua, generated from the clarm.nbt schematic: every block of
-- the arm with the body (0 = base, 1..6 = the part each joint moves) it rides
-- on, each joint's pivot and axis, and the fit to real GPS fixes (all joints
-- turn + about their bearing's facing, rms 0.009 blocks over 3 demo poses).
--
-- A pose is unsafe if, with every block moved by forward kinematics:
--   * two blocks of DIFFERENT bodies have centres closer than COLLIDE (1 block,
--     scaled down for thin parts by each block's size in the model)
--     (pairs already touching at home - the joint contacts - are ignored), or
--   * an arm block (bodies 1..6) goes below FLOOR_Y (into the ground), or
--   * a joint is outside LIMITS (the model's free single-joint range minus a
--     margin, because block-centre checks are a little optimistic at corners).
-- A move is checked along the way too: the joints share one duration, so the
-- path is close to a straight line in joint space; it is sampled every
-- PATH_STEP degrees of the biggest joint change.
local M = {}
local model = dofile("armmodel.lua")
M.model = model

M.COLLIDE   = 1.0
M.CLEAR     = 0         -- extra centre distance between parts that are not neighbours (set for the rest fold)
M.FLOOR_Y   = 0.5       -- schematic y of the lowest base layer's block centres
M.MARGIN    = 8         -- degrees taken off the model's free range
M.PATH_STEP = 5         -- degrees between path samples
M.PATH_STEP_OB = 1      -- finer when there are obstacles (1 deg = 0.35 blocks at full reach)
M.ESCAPE_DEG = 10      -- deg of motion allowed to ease out of a contact the arm starts in (pathProblem)
M.OB_MARGIN = 0.1       -- blocks of air required between the arm and an obstacle block

-- World obstacles (test markers, nearby builds): schematic-frame block cells.
-- Set with M.setObstacles({{x, y, z}, ...}, toSchem) using world block coords.
M.obstacles, M.nObstacles = {}, 0
function M.setObstacles(list, toSchem)
    M.obstacles, M.nObstacles = {}, 0
    for _, b in ipairs(list) do
        local s = toSchem({b[1], b[2], b[3]})
        local key = s[1] .. "," .. s[2] .. "," .. s[3]
        if not M.obstacles[key] then M.obstacles[key] = b[4] or "block" M.nObstacles = M.nObstacles + 1 end
    end
end

M.LIMITS = {}
for i, r in ipairs(model.free) do
    local lo, hi = r[1], r[2]
    if lo <= -180 and hi >= 180 then
        M.LIMITS[i] = {-180, 180}            -- free roll/yaw
    else
        M.LIMITS[i] = {lo + M.MARGIN, hi - M.MARGIN}
    end
end

-- ---------- small 3x3 math ----------
local function rot(axis, deg)
    local a = math.rad(deg)
    local c, s = math.cos(a), math.sin(a)
    local x, y, z = axis[1], axis[2], axis[3]
    return {
        {c + x*x*(1-c),   x*y*(1-c) - z*s, x*z*(1-c) + y*s},
        {y*x*(1-c) + z*s, c + y*y*(1-c),   y*z*(1-c) - x*s},
        {z*x*(1-c) - y*s, z*y*(1-c) + x*s, c + z*z*(1-c)},
    }
end
local function mm(A, B)
    local C = {}
    for i = 1, 3 do
        C[i] = {}
        for j = 1, 3 do C[i][j] = A[i][1]*B[1][j] + A[i][2]*B[2][j] + A[i][3]*B[3][j] end
    end
    return C
end
local function mv(A, v)
    return {A[1][1]*v[1] + A[1][2]*v[2] + A[1][3]*v[3],
            A[2][1]*v[1] + A[2][2]*v[2] + A[2][3]*v[3],
            A[3][1]*v[1] + A[3][2]*v[2] + A[3][3]*v[3]}
end

-- Per-body transforms for joint angles q (degrees): point_world = R*p + t,
-- in schematic coordinates (home pose = schematic).
function M.transforms(q)
    local T = {[0] = {R = {{1,0,0},{0,1,0},{0,0,1}}, t = {0, 0, 0}}}
    for k, jd in ipairs(model.joints) do
        local P = T[k - 1]
        local Rk = rot(jd.axis, model.signs[k] * (q[k] or 0))
        local piv = jd.pivot
        local rp = mv(Rk, piv)
        local inner = {piv[1] - rp[1], piv[2] - rp[2], piv[3] - rp[3]}
        local ti = mv(P.R, inner)
        T[k] = {R = mm(P.R, Rk), t = {ti[1] + P.t[1], ti[2] + P.t[2], ti[3] + P.t[3]}}
    end
    return T
end

local function place(T, p, body)
    local tr = T[body]
    local r = mv(tr.R, p)
    return r[1] + tr.t[1], r[2] + tr.t[2], r[3] + tr.t[3]
end

-- Predicted GPS reading of the EE computer (90) at pose q, in world coords.
function M.eeWorld(q)
    local T = M.transforms(q)
    local x, y, z = place(T, model.ee, 6)
    local w = model.world.t
    return x + w[1], y + w[2], z + w[3]
end

-- contact pairs (already touching at home) as a lookup
local contact = {}
for _, c in ipairs(model.contact) do
    contact[c[1] * 1000 + c[2]] = true
    contact[c[2] * 1000 + c[1]] = true
end

local function inLimits(q)
    for i = 1, #model.joints do
        local a = q[i] or 0
        local lim = M.LIMITS[i]
        if lim[1] > -180 or lim[2] < 180 then
            if a < lim[1] or a > lim[2] then
                return false, string.format("J%d=%.1f outside %d..%d", i, a, lim[1], lim[2])
            end
        end
    end
    return true
end

-- Half-extent along each world axis of a unit cube rotated by R.
local function extents(R)
    return {0.5 * (math.abs(R[1][1]) + math.abs(R[1][2]) + math.abs(R[1][3])),
            0.5 * (math.abs(R[2][1]) + math.abs(R[2][2]) + math.abs(R[2][3])),
            0.5 * (math.abs(R[3][1]) + math.abs(R[3][2]) + math.abs(R[3][3]))}
end

-- Does an arm block (centre x,y,z, half-extents e) overlap an obstacle cell?
-- Separating-axis test on the world axes only, so it errs on the safe side.
local function hitsObstacle(x, y, z, e)
    local m = M.OB_MARGIN
    for i = math.floor(x - e[1] - m - 0.5), math.floor(x + e[1] + m + 0.5) do
        if math.abs(x - (i + 0.5)) < 0.5 + e[1] + m then
            for j = math.floor(y - e[2] - m - 0.5), math.floor(y + e[2] + m + 0.5) do
                if math.abs(y - (j + 0.5)) < 0.5 + e[2] + m then
                    for k = math.floor(z - e[3] - m - 0.5), math.floor(z + e[3] + m + 0.5) do
                        if math.abs(z - (k + 0.5)) < 0.5 + e[3] + m then
                            local o = M.obstacles[i .. "," .. j .. "," .. k]
                            if o then return o end
                        end
                    end
                end
            end
        end
    end
    return nil
end

-- Returns nil if the pose is clear, or a short reason string.
function M.poseProblem(q)
    local ok, why = inLimits(q)
    if not ok then return why end
    local T = M.transforms(q)
    local blocks = model.blocks
    local grid, pts = {}, {}
    local ext = {}
    if M.nObstacles > 0 then for k = 1, #model.joints do ext[k] = extents(T[k].R) end end
    for i, b in ipairs(blocks) do
        local x, y, z = place(T, {b[1], b[2], b[3]}, b[4])
        pts[i] = {x, y, z, b[4], b[5] or 1}
        if b[4] > 0 and y < M.FLOOR_Y then
            return string.format("J%d's part reaches the ground (block %d at y=%.1f)", b[4], i, y)
        end
        if b[4] > 0 and M.nObstacles > 0 then
            local e, sz = ext[b[4]], b[5] or 1
            if sz < 1 then e = {e[1] * sz, e[2] * sz, e[3] * sz} end   -- thin parts: cables, shafts, modem plates
            local o = hitsObstacle(x, y, z, e)
            if o then return string.format("J%d's part hits %s", b[4], o) end
        end
        local key = math.floor(x) .. "," .. math.floor(y) .. "," .. math.floor(z)
        local cell = grid[key]
        if not cell then cell = {} grid[key] = cell end
        cell[#cell + 1] = i
    end
    local c2 = M.COLLIDE * M.COLLIDE
    for i, p in ipairs(pts) do
        local fx, fy, fz = math.floor(p[1]), math.floor(p[2]), math.floor(p[3])
        for dx = -1, 1 do for dy = -1, 1 do for dz = -1, 1 do
            local cell = grid[(fx + dx) .. "," .. (fy + dy) .. "," .. (fz + dz)]
            if cell then
                for _, j in ipairs(cell) do
                    if j > i then
                        local o = pts[j]
                        if o[4] ~= p[4] and not contact[i * 1000 + j] then
                            local ddx, ddy, ddz = p[1] - o[1], p[2] - o[2], p[3] - o[3]
                            local r = M.COLLIDE * (p[5] + o[5]) / 2      -- thin parts (cables, shafts) pass closer
                            if M.CLEAR > 0 and math.abs(p[4] - o[4]) > 1 then r = r + M.CLEAR end
                            local lim = r * r
                            -- (minus a hair: blocks exactly face to face at 90/180 deg poses must not
                            -- count as hitting because cos(90) rounds to 6e-17)
                            if ddx*ddx + ddy*ddy + ddz*ddz < lim - 1e-6 then
                                local function name(b) return b == 0 and "base" or ("J" .. b .. "'s part") end
                                return string.format("%s hits %s", name(p[4]), name(o[4]))
                            end
                        end
                    end
                end
            end
        end end end
    end
    return nil
end

local function norm180(a) a = (a + 180) % 360 - 180 return a end

-- Check the straight joint-space path from pose a to pose b (both full 6-vectors).
-- Returns nil if clear, or reason + the joint angles where it fails.
function M.pathProblem(a, b)
    local maxD = 0
    local d = {}
    for i = 1, #model.joints do
        d[i] = norm180((b[i] or 0) - (a[i] or 0))
        -- free joints take the shortest way; limited joints go directly
        local lim = M.LIMITS[i]
        if lim[1] > -180 or lim[2] < 180 then d[i] = (b[i] or 0) - (a[i] or 0) end
        maxD = math.max(maxD, math.abs(d[i]))
    end
    local n = math.max(1, math.ceil(maxD / (M.nObstacles > 0 and M.PATH_STEP_OB or M.PATH_STEP)))
    -- The arm can end up inside the safety margin of something (a docked ship
    -- pulling it, a nudge). It IS there, so moving away must be allowed: the
    -- same contact it starts with is tolerated while easing out of it, for the
    -- first ESCAPE_DEG of motion. Anything else is refused as usual.
    local startWhy = M.poseProblem(a)
    local escaping = startWhy ~= nil
    for k = 1, n do
        if M.yield and k % 10 == 0 then M.yield() end   -- CC: fine-grained checks take a while
        local q = {}
        for i = 1, #model.joints do q[i] = (a[i] or 0) + d[i] * k / n end
        local why = M.poseProblem(q)
        if why then
            if not (escaping and why == startWhy and maxD * k / n <= M.ESCAPE_DEG) then return why, q end
        else
            escaping = false
        end
    end
    return nil
end

return M

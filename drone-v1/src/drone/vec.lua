-- vec.lua: small vector / quaternion / matrix helpers for the drone.
-- Vectors are {x, y, z} arrays. Quaternions are {w, x, y, z}.
-- A quaternion q maps BODY -> WORLD: v_world = V.qrot(q, v_body).
local V = {}

function V.new(x, y, z) return {x or 0, y or 0, z or 0} end
function V.copy(a) return {a[1], a[2], a[3]} end
function V.add(a, b) return {a[1] + b[1], a[2] + b[2], a[3] + b[3]} end
function V.sub(a, b) return {a[1] - b[1], a[2] - b[2], a[3] - b[3]} end
function V.scale(a, s) return {a[1] * s, a[2] * s, a[3] * s} end
function V.madd(a, b, s) return {a[1] + b[1] * s, a[2] + b[2] * s, a[3] + b[3] * s} end
function V.dot(a, b) return a[1] * b[1] + a[2] * b[2] + a[3] * b[3] end
function V.cross(a, b) return {a[2] * b[3] - a[3] * b[2], a[3] * b[1] - a[1] * b[3], a[1] * b[2] - a[2] * b[1]} end
function V.len(a) return math.sqrt(a[1] * a[1] + a[2] * a[2] + a[3] * a[3]) end
function V.dist(a, b) return V.len(V.sub(a, b)) end
function V.unit(a, fallback)
    local l = V.len(a)
    if l < 1e-9 then return fallback and V.copy(fallback) or {0, 0, 0} end
    return {a[1] / l, a[2] / l, a[3] / l}
end
function V.clampLen(a, m) local l = V.len(a) if l > m and l > 0 then return V.scale(a, m / l) end return a end
-- component of a perpendicular to unit n
function V.perp(a, n) return V.madd(a, n, -V.dot(a, n)) end
function V.lerp(a, b, t) return {a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t, a[3] + (b[3] - a[3]) * t} end
function V.fmt(a, p) p = p or 2 return string.format("%." .. p .. "f,%." .. p .. "f,%." .. p .. "f", a[1], a[2], a[3]) end

function V.clamp(x, lo, hi) if x < lo then return lo elseif x > hi then return hi end return x end
function V.sign(x) return x > 0 and 1 or x < 0 and -1 or 0 end
function V.smoothstep(x, a, b)
    if b == a then return x >= b and 1 or 0 end
    local t = V.clamp((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)
end
function V.wrap180(d) d = (d + 180) % 360 - 180 return d end

-- ---------------------------------------------------------------- quaternions
function V.qid() return {1, 0, 0, 0} end
function V.qmul(a, b)
    return {a[1] * b[1] - a[2] * b[2] - a[3] * b[3] - a[4] * b[4],
            a[1] * b[2] + a[2] * b[1] + a[3] * b[4] - a[4] * b[3],
            a[1] * b[3] - a[2] * b[4] + a[3] * b[1] + a[4] * b[2],
            a[1] * b[4] + a[2] * b[3] - a[3] * b[2] + a[4] * b[1]}
end
function V.qconj(q) return {q[1], -q[2], -q[3], -q[4]} end
function V.qnorm(q)
    local l = math.sqrt(q[1] * q[1] + q[2] * q[2] + q[3] * q[3] + q[4] * q[4])
    if l < 1e-12 then return {1, 0, 0, 0} end
    return {q[1] / l, q[2] / l, q[3] / l, q[4] / l}
end
function V.qrot(q, v)
    local w, x, y, z = q[1], q[2], q[3], q[4]
    local vx, vy, vz = v[1], v[2], v[3]
    return {(1 - 2 * (y * y + z * z)) * vx + 2 * (x * y - z * w) * vy + 2 * (x * z + y * w) * vz,
            2 * (x * y + z * w) * vx + (1 - 2 * (x * x + z * z)) * vy + 2 * (y * z - x * w) * vz,
            2 * (x * z - y * w) * vx + 2 * (y * z + x * w) * vy + (1 - 2 * (x * x + y * y)) * vz}
end
function V.qrotInv(q, v) return V.qrot(V.qconj(q), v) end
function V.qaxis(axis, ang)            -- rotation of ang radians about unit axis
    local s = math.sin(ang / 2)
    return {math.cos(ang / 2), axis[1] * s, axis[2] * s, axis[3] * s}
end
-- rotation vector (axis * angle, radians) of q, shortest way
function V.qlog(q)
    if q[1] < 0 then q = {-q[1], -q[2], -q[3], -q[4]} end
    local s = math.sqrt(q[2] * q[2] + q[3] * q[3] + q[4] * q[4])
    if s < 1e-9 then return {2 * q[2], 2 * q[3], 2 * q[4]} end
    local ang = 2 * math.atan2(s, q[1])
    return {q[2] / s * ang, q[3] / s * ang, q[4] / s * ang}
end
function V.qexp(r)
    local ang = V.len(r)
    if ang < 1e-9 then return V.qnorm({1, r[1] / 2, r[2] / 2, r[3] / 2}) end
    return V.qaxis(V.scale(r, 1 / ang), ang)
end
-- quaternion whose body axes x, y, z (unit, orthogonal) are the given world vectors
function V.qFromAxes(x, y, z)
    local m00, m01, m02 = x[1], y[1], z[1]
    local m10, m11, m12 = x[2], y[2], z[2]
    local m20, m21, m22 = x[3], y[3], z[3]
    local tr = m00 + m11 + m22
    local q
    if tr > 0 then
        local s = math.sqrt(tr + 1) * 2
        q = {0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s}
    elseif m00 > m11 and m00 > m22 then
        local s = math.sqrt(1 + m00 - m11 - m22) * 2
        q = {(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s}
    elseif m11 > m22 then
        local s = math.sqrt(1 + m11 - m00 - m22) * 2
        q = {(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s}
    else
        local s = math.sqrt(1 + m22 - m00 - m11) * 2
        q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s}
    end
    return V.qnorm(q)
end
-- Sable's {a = w, v = {x, y, z}} or {w, x, y, z} tables -> {w, x, y, z}
function V.fromSable(o)
    if type(o) ~= "table" then return nil end
    if type(o.a) == "number" and type(o.v) == "table" then return V.qnorm({o.a, o.v.x, o.v.y, o.v.z}) end
    if type(o.w) == "number" then return V.qnorm({o.w, o.x, o.y, o.z}) end
    return nil
end
function V.xyz(t) if type(t) ~= "table" then return nil end return {t.x or t[1] or 0, t.y or t[2] or 0, t.z or t[3] or 0} end

-- ---------------------------------------------------------------- 3x3 matrices (row arrays)
function V.mv(M, v)
    return {M[1][1] * v[1] + M[1][2] * v[2] + M[1][3] * v[3],
            M[2][1] * v[1] + M[2][2] * v[2] + M[2][3] * v[3],
            M[3][1] * v[1] + M[3][2] * v[2] + M[3][3] * v[3]}
end
function V.minv(M)
    local a, b, c = M[1][1], M[1][2], M[1][3]
    local d, e, f = M[2][1], M[2][2], M[2][3]
    local g, h, i = M[3][1], M[3][2], M[3][3]
    local A, B, C = e * i - f * h, -(d * i - f * g), d * h - e * g
    local det = a * A + b * B + c * C
    if math.abs(det) < 1e-12 then return nil end
    return {{A / det, -(b * i - c * h) / det, (b * f - c * e) / det},
            {B / det, (a * i - c * g) / det, -(a * f - c * d) / det},
            {C / det, -(a * h - b * g) / det, (a * e - b * d) / det}}
end
-- rotate an inertia tensor: R M R^T with R from quaternion q
function V.mrot(q, M)
    local cols = {V.qrot(q, {1, 0, 0}), V.qrot(q, {0, 1, 0}), V.qrot(q, {0, 0, 1})}
    local R = {{cols[1][1], cols[2][1], cols[3][1]}, {cols[1][2], cols[2][2], cols[3][2]}, {cols[1][3], cols[2][3], cols[3][3]}}
    local out = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}
    for r = 1, 3 do for c = 1, 3 do
        local s = 0
        for k = 1, 3 do for l = 1, 3 do s = s + R[r][k] * M[k][l] * R[c][l] end end
        out[r][c] = s
    end end
    return out
end

-- ---------------------------------------------------------------- linear solve (Gauss, partial pivot)
-- A: n x n (array of rows, copied), b: n -> x or nil
function V.solve(A, b)
    local n = #b
    local M = {}
    for i = 1, n do
        M[i] = {}
        for j = 1, n do M[i][j] = A[i][j] end
        M[i][n + 1] = b[i]
    end
    for k = 1, n do
        local p, best = k, math.abs(M[k][k])
        for i = k + 1, n do if math.abs(M[i][k]) > best then p, best = i, math.abs(M[i][k]) end end
        if best < 1e-12 then return nil end
        M[k], M[p] = M[p], M[k]
        for i = k + 1, n do
            local f = M[i][k] / M[k][k]
            if f ~= 0 then for j = k, n + 1 do M[i][j] = M[i][j] - f * M[k][j] end end
        end
    end
    local x = {}
    for i = n, 1, -1 do
        local s = M[i][n + 1]
        for j = i + 1, n do s = s - M[i][j] * x[j] end
        x[i] = s / M[i][i]
    end
    return x
end

return V

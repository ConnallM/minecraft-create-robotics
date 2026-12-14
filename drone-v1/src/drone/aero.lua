-- aero.lua: the drone's force model, from the mod code (Sable BlockSubLevelLiftProvider,
-- Aeronautics propeller bearing). All in the MODEL (body) frame, about the centre of mass.
--
-- Per sail block, with v = the block's velocity through still air (body v + w x r), n its normal,
-- p the air pressure, k the learned scale (1 = exactly the mod's numbers):
--   windmill sail: F = k*p*( -0.75 (v.n) n - 0.069 v + 0.475 |v| * facing )
--   symmetric sail: F = k*p*( -1.75 (v.n) n - 0.069 v )
-- Prop (gyro bearing), from Aeronautics PropellerBearingBlockEntity + Sable BlockEntityPropeller:
--   T = 0.2 * n^1.5 * rpm * p * clamp(1 - vAxial / airflow, 0, 1),  airflow = 0.05 * sqrt(n) * rpm
--   (n = blade sails, config propellerBearingThrust 0.2 / Airflow 0.05; vAxial = airspeed along the
--   thrust) = kT*p*(rpm - vAxial/kv) with kT = 0.2 n^1.5, kv = 0.05 sqrt(n). Spin-up eases by
--   0.4/sqrt(n) per tick toward the motor speed.
local V = require("vec")
local A = {}

A.COEF = {wind = {cn = 0.75, cl = 0.475, ci = 0.069}, sym = {cn = 1.75, cl = 0, ci = 0.069}}

-- params (learned by sysid, saved in drone.cfg):
--   kA  sail force scale            kT  thrust per (rpm * pressure)
--   kv  airspeed (b/s) per rpm at which thrust is gone (the prop's airflow)
--   kD  extra linear drag per unit mass (Sable's universal drag)
--   kL, kN  lift / face-drag (normal) scales on top of kA. Flight fits (v16, 2026-12-14): the
--       sails lift ~0.48x the mod formula but push back flat ~1.5x - one kA can't hold both
A.params = {kA = 1.0, kT = 4.5, kv = 0.141, kD = 0.0, kL = 1.0, kN = 1.0}
A.CFG_THRUST, A.CFG_AIRFLOW = 0.2, 0.05

local sails, props, surfaces = {}, {}, {}
A.mass, A.I, A.Iinv = 1, {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, nil
A.comModel = {0, 0, 0}        -- centre of mass in the model frame (relative to the computer)

-- build from model.lua; com = centre of mass in model coords (computer-relative)
function A.build(model, com, mass, inertia, elevCfg)
    A.model = model
    A.comModel = com or model.com
    A.mass = mass or model.mass
    A.I = inertia or model.inertia
    A.Iinv = V.minv(A.I)
    sails, props, surfaces = {}, {}, {}
    local surfIdx = {}
    for i, s in ipairs(model.surfaces or {}) do
        local side = (s.hinge[3] < 0) and 1 or 2
        surfaces[side] = {name = s.name, hinge = V.sub(s.hinge, A.comModel), axis = s.axis, sails = {},
                          sign = (elevCfg and elevCfg[side] and elevCfg[side].geomSign) or 1}
        surfIdx[s.name] = side
    end
    for _, s in ipairs(model.sails) do
        local c = A.COEF[s.kind] or A.COEF.wind
        local e = {r = V.sub(s.pos, A.comModel), n = s.n, cn = c.cn, cl = c.cl, ci = c.ci}
        local si = surfIdx[s.body]
        if si then
            e.rel = V.sub(V.sub(s.pos, A.comModel), surfaces[si].hinge)
            table.insert(surfaces[si].sails, e)
        else
            sails[#sails + 1] = e
        end
    end
    local nb = 0
    for i, p in ipairs(model.props or {}) do
        props[i] = {r = V.sub(p.pos, A.comModel), axis = p.axis, name = p.name, sails = p.sails}
        nb = p.sails or nb
    end
    -- the mod's own numbers unless sysid has already learned them (drone.cfg sets A.params later)
    if nb > 0 and not A.params.learned then
        A.params.kT = A.CFG_THRUST * nb ^ 1.5
        A.params.kv = A.CFG_AIRFLOW * math.sqrt(nb)
        A.params.spin = 0.4 / math.sqrt(nb)
    end
    A.props, A.surfaces, A.sails = props, surfaces, sails
end

-- one sail's force + torque, added into F, Tq
local function sailForce(e, r, n, v, w, k, F, Tq, kl, kn)
    local vb = V.add(v, V.cross(w, r))
    local vn = V.dot(vb, n)
    local cn, cl = e.cn * (kn or 1), e.cl * (kl or 1)
    local fx = -cn * vn * n[1] - e.ci * vb[1]
    local fy = -cn * vn * n[2] - e.ci * vb[2]
    local fz = -cn * vn * n[3] - e.ci * vb[3]
    if cl > 0 then
        local sp = V.len(vb)
        fx, fy, fz = fx + cl * sp * n[1], fy + cl * sp * n[2], fz + cl * sp * n[3]
    end
    fx, fy, fz = fx * k, fy * k, fz * k
    F[1], F[2], F[3] = F[1] + fx, F[2] + fy, F[3] + fz
    Tq[1] = Tq[1] + r[2] * fz - r[3] * fy
    Tq[2] = Tq[2] + r[3] * fx - r[1] * fz
    Tq[3] = Tq[3] + r[1] * fy - r[2] * fx
end

-- elevon geometry at deflection deg (rotation about the hinge axis, right-hand * geomSign)
local function surfPose(s, deg, zero)
    local q = V.qaxis(s.axis, math.rad((zero + deg) * s.sign))
    return q
end

-- aerodynamic wrench (body frame) at body velocity v, body rate w, pressure p, elevon degs el[1..2]
-- elZero[i] = the elevon's zero angle (bearing degrees where it lies in its trim position)
function A.aeroWrench(v, w, p, el, elZero)
    local F, Tq = {0, 0, 0}, {0, 0, 0}
    local k, kl, kn = A.params.kA * p, A.params.kL or 1, A.params.kN or 1
    for i = 1, #sails do local e = sails[i] sailForce(e, e.r, e.n, v, w, k, F, Tq, kl, kn) end
    for side = 1, 2 do
        local s = surfaces[side]
        if s then
            local q = surfPose(s, el and el[side] or 0, elZero and elZero[side] or 0)
            for _, e in ipairs(s.sails) do
                local r = V.add(s.hinge, V.qrot(q, e.rel))
                sailForce(e, r, V.qrot(q, e.n), v, w, k, F, Tq, kl, kn)
            end
        end
    end
    if A.params.kD > 0 then
        F = V.madd(F, v, -A.params.kD * A.mass)
    end
    return F, Tq
end

-- thrust force of prop i (body), T along dir (unit, body), applied at the bearing block
function A.propWrench(i, T, dir, F, Tq)
    local pr = props[i]
    if not pr then return end
    local f = V.scale(dir, T)
    F[1], F[2], F[3] = F[1] + f[1], F[2] + f[2], F[3] + f[3]
    local t = V.cross(pr.r, f)
    Tq[1], Tq[2], Tq[3] = Tq[1] + t[1], Tq[2] + t[2], Tq[3] + t[3]
end

-- the whole wrench for actuator vector u = {T1, T2, ay1, az1, ay2, az2, e1, e2}
-- (tilts as direction components: dir = unit(1, ay, az) in each prop's frame = body frame)
function A.wrench(v, w, p, u, elZero)
    local F, Tq = A.aeroWrench(v, w, p, {u[7], u[8]}, elZero)
    for i = 1, 2 do
        local pr = props[i]
        if pr then
            -- tilt components act in the two directions perpendicular to the prop axis
            local ax = pr.axis
            local e1 = math.abs(ax[2]) < 0.9 and V.unit(V.perp({0, 1, 0}, ax)) or V.unit(V.perp({1, 0, 0}, ax))
            local e2 = V.cross(ax, e1)
            local d = V.unit(V.add(ax, V.add(V.scale(e1, u[1 + 2 * i]), V.scale(e2, u[2 + 2 * i]))))
            A.propWrench(i, u[i], d, F, Tq)
        end
    end
    return F, Tq
end

-- prop thrust <-> rpm
function A.thrust(rpm, vAxial, p)
    local P = A.params
    local r = math.abs(rpm)
    if r < 1e-6 then return 0 end
    return P.kT * p * r * V.clamp(1 - vAxial / (P.kv * r), 0, 1)
end
function A.rpmFor(T, vAxial, p)
    local P = A.params
    if T <= 0 then return 0 end
    return T / (P.kT * math.max(p, 0.05)) + math.max(0, vAxial) / P.kv
end
function A.maxThrust(vAxial, p, rpmMax) return A.thrust(rpmMax or 256, vAxial, p) end

return A

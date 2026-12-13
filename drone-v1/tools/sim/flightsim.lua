-- flightsim.lua: 6-DOF sim of the drone for testing the flight code off-line.
--
-- The "truth" is a second copy of aero.lua (same Sable/Aeronautics force laws, its own
-- parameters so the controller's model can be made wrong on purpose), plus the actuator
-- behaviour measured or read from the mods:
--   prop rotation eases toward the motor speed by 0.4/sqrt(n) per tick
--   gyro tilt slews at 2.87 deg/tick inside a 12 deg cone (bench test on computer 123)
--   elevon bearing turns at ELEV_RPM * 0.3 deg/tick (Create: rpm -> deg/tick = rpm * 0.3)
--   commands computed from the pose of tick k act from tick k+1 (mainThread writes)
--   stress (o.capacity, SU): load = arm + 2/rpm per blade x prop rpm + 20/rpm x elevon rpm;
--   over capacity the network seizes - every rpm 0 - until the load drops (Create)
--   elevon rpm per tick from o.elevRpm(i, err) (power.lua's law) or a fixed o.elevRpm
-- Rigid body integrated at 4 substeps per tick.
--
-- Usage (any Lua 5.2+ with package.path covering src/drone and this folder):
--   local S = require("flightsim").new{srcdir = ".../src/drone/", ...}
--   S:tick(cmd) -> pose table in cc_sable's format
local V = require("vec")
local S = {}
S.__index = S

local TICK = 0.05
local SUB = 4
local TILT_RATE = math.rad(2.87)
local TILT_CONE = math.rad(12)

function S.new(o)
    local self = setmetatable({}, S)
    o = o or {}
    self.model = o.model
    local truth = dofile(o.srcdir .. "aero.lua")
    truth.build(o.model, o.model.com, o.model.mass, o.model.inertia, o.elevCfg)
    for k, v in pairs(o.truthParams or {}) do truth.params[k] = v end
    self.A = truth
    self.g = o.g or 11
    self.elZero = o.elZero or {0, 0}
    self.elevRpmFn = type(o.elevRpm) == "function" and o.elevRpm or nil
    self.elRate = (type(o.elevRpm) == "number" and o.elevRpm or 24) * 0.3      -- deg per tick
    self.capacity = o.capacity
    self.over, self.overTicks = false, 0
    self.erpm = {0, 0}
    self.p = V.copy(o.pos or {0, 80, 0})
    self.v = V.copy(o.vel or {0, 0, 0})
    self.q = o.q or V.qid()
    self.w = V.copy(o.w or {0, 0, 0})                      -- body rate
    self.rpm = {0, 0}
    self.dir = {V.copy(truth.props[1].axis), V.copy(truth.props[2].axis)}
    self.el = {0, 0}
    self.t = 0
    self.ground = o.ground or -1e9
    self.pending = nil                                      -- command applied next tick
    self.cmd = {rpm = {0, 0}, dir = {V.copy(self.dir[1]), V.copy(self.dir[2])}, el = {0, 0}}
    self.extF = o.extF                                      -- function(sim) -> world force (gusts, tests)
    self.log = {}
    return self
end

function S:pressure(y) return V.clamp(1.5 - 0.004 * (y - 40), 0.5, 1.6) end

-- rotate unit vector a toward b by at most ang (radians)
local function slew(a, b, ang)
    local c = V.clamp(V.dot(a, b), -1, 1)
    local th = math.acos(c)
    if th <= ang then return V.copy(b) end
    local ax = V.unit(V.cross(a, b), nil)
    if V.len(ax) < 0.5 then return V.copy(b) end
    return V.qrot(V.qaxis(ax, ang), a)
end

local function cone(d, axis, lim)
    local c = V.clamp(V.dot(d, axis), -1, 1)
    if math.acos(c) <= lim then return d end
    local side = V.unit(V.perp(d, axis), nil)
    return V.add(V.scale(axis, math.cos(lim)), V.scale(side, math.sin(lim)))
end

function S:actuators()
    local c = self.cmd
    local A = self.A
    local spin = A.params.spin or 0.14
    -- elevon drive speed this tick, then the network's stress
    for i = 1, 2 do
        local err = (c.el[i] or 0) - self.el[i]
        self.erpm[i] = self.elevRpmFn and self.elevRpmFn(i, err) or self.elRate / 0.3
    end
    if self.capacity then
        local load = 64
        for i = 1, 2 do
            load = load + 2 * (A.props[i].sails or 8) * math.abs(math.floor((c.rpm[i] or 0) + 0.5)) + 20 * self.erpm[i]
        end
        self.load = load
        self.over = load > self.capacity
        if self.over then self.overTicks = self.overTicks + 1 end
    end
    for i = 1, 2 do
        local target = self.over and 0 or math.floor((c.rpm[i] or 0) + 0.5)   -- motors take whole rpm
        self.rpm[i] = self.over and 0 or (self.rpm[i] + (target - self.rpm[i]) * spin)
        local want = cone(V.unit(c.dir[i] or A.props[i].axis, A.props[i].axis), A.props[i].axis, TILT_CONE)
        self.dir[i] = cone(slew(self.dir[i], want, TILT_RATE), A.props[i].axis, TILT_CONE)
        local e = c.el[i] or 0
        local rate = self.over and 0 or self.erpm[i] * 0.3
        self.el[i] = self.el[i] + V.clamp(e - self.el[i], -rate, rate)
    end
end

function S:forces()
    local A = self.A
    local pr = self:pressure(self.p[2])
    local vb = V.qrotInv(self.q, self.v)
    local F, Tq = A.aeroWrench(vb, self.w, pr, self.el, self.elZero)
    self.thrust = {}
    for i = 1, 2 do
        local d = self.dir[i]
        local vax = V.dot(V.add(vb, V.cross(self.w, A.props[i].r)), d)
        local T = A.thrust(self.rpm[i], vax, pr)
        self.thrust[i] = T
        A.propWrench(i, T, d, F, Tq)
    end
    local Fw = V.qrot(self.q, F)
    Fw[2] = Fw[2] - A.mass * self.g
    if self.extF then Fw = V.add(Fw, self.extF(self)) end
    return Fw, Tq
end

function S:step(dt)
    local A = self.A
    local Fw, Tq = self:forces()
    local acc = V.scale(Fw, 1 / A.mass)
    self.acc = acc
    self.v = V.madd(self.v, acc, dt)
    self.p = V.madd(self.p, self.v, dt)
    local Iw = V.mv(A.I, self.w)
    local wdot = V.mv(A.Iinv, V.sub(Tq, V.cross(self.w, Iw)))
    self.w = V.madd(self.w, wdot, dt)
    self.q = V.qnorm(V.qmul(self.q, V.qexp(V.scale(self.w, dt))))
    if self.p[2] < self.ground then
        self.p[2] = self.ground
        if self.v[2] < 0 then self.v = {0, 0, 0} self.w = V.scale(self.w, 0.5) self.crashed = self.crashed or self.t end
    end
end

-- advance one game tick; newCmd (from the controller, seen this tick) acts from the next tick
function S:tick(newCmd)
    if self.pending then self.cmd = self.pending end
    self.pending = newCmd
    self:actuators()
    for _ = 1, SUB do self:step(TICK / SUB) end
    self.t = self.t + TICK
    return self:pose()
end

-- pose in cc_sable's format (rotation point = centre of mass; model frame = plot frame here)
function S:pose()
    local q = self.q
    return {position = {x = self.p[1], y = self.p[2], z = self.p[3]},
            orientation = {a = q[1], v = {x = q[2], y = q[3], z = q[4]}},
            rotationPoint = {x = 0, y = 0, z = 0}}
end

return S

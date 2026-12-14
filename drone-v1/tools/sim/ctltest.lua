-- ctltest.lua: flight controller scenarios in the sim.   python -I runlua.py ctltest.lua [scenario] [verbose]
local V = require("vec")
local A = require("aero")
local C = require("ctl")
local E = require("est")
local FS = require("flightsim")
local SID = require("sysid")
local PW = require("power")
local model = dofile(os.getenv and os.getenv("MODEL") or (SRCDIR .. "model.lua"))   -- MODEL=<file> tests another airframe
if os.getenv and os.getenv("COMY") then model.com[2] = tonumber(os.getenv("COMY")) end
if os.getenv and os.getenv("COMX") then model.com[1] = tonumber(os.getenv("COMX")) end

local which = arg and arg[1] or "all"
local verbose = arg and (arg[2] == "v" or arg[2] == "vv")
local verbose2 = arg and arg[2] == "vv"

-- elevon zero: 0 when the elevon sails are built flat (v5); v1-v3 built them facing forward, so
-- trailing flat was bearing -90 (right, axis +z) / +90 (left). ELZERO=<deg> overrides.
local EL_ZERO = {0, 0}
for _, s in ipairs(model.sails) do
    if s.body == "elevon_left" and math.abs(s.n[1]) > 0.9 then EL_ZERO = {90, -90} break end
end
if os.getenv and os.getenv("ELZERO") then local z = tonumber(os.getenv("ELZERO")) EL_ZERO = {z, -z} end

local function newSim(o)
    o = o or {}
    A.params = {kA = 1, kT = 4.5, kv = 0.141, kD = 0}
    A.build(model, model.com, model.mass, model.inertia)
    C.reset()
    C.elZero = EL_ZERO
    E.reset()
    E.pressureAt = function(y) return V.clamp(1.5 - 0.004 * (y - 40), 0.5, 1.6) end
    -- the stress budget: power.lua sees the engine count from the model/cfg (engines not wired),
    -- the sim's network has o.engines lit (default all 7)
    PW.reset()
    PW.init({engines = 7}, model)
    local sim = FS.new{srcdir = SRCDIR, model = model, elZero = EL_ZERO, pos = o.pos, vel = o.vel, q = o.q, w = o.w,
                       truthParams = o.truth, ground = o.ground, capacity = (o.engines or 7) * PW.ENGINE_SU,
                       elevRpm = function(i, err) return PW.elevRpm(i, err) end}
    if o.knownEngines then PW.engines = o.knownEngines end
    if o.truthMass then sim.A.mass = o.truthMass end
    -- start the props at hover speed if asked
    if o.spun then
        local T = sim.A.mass * 11 / 2
        for i = 1, 2 do sim.rpm[i] = A.rpmFor(T, 0, sim:pressure(sim.p[2])) end
    end
    return sim
end

local NOSE_UP = V.qaxis({0, 0, 1}, math.pi / 2)        -- body x -> world up, belly -> east

local function run(name, sim, dur, guide, check)
    local pose = sim:pose()
    local t = 0
    local worst = {pos = 0, att = 0}
    local stats = {name = name, maxAtt = 0, maxPosErr = 0, minY = 1e9, maxRpm = 0, crashed = false}
    local nextPrint = 0
    while t < dur do
        local s = E.update(pose, t)
        local cmd = nil
        local pst = PW.update({kin = {over = sim.over}}, t)
        C.P.rpm_max = pst.propMax
        if s and s.dt and s.dt > 0 then
            local ref = guide(s, t)
            local dbg
            cmd, dbg = C.update(s, ref, s.dt)
            for i = 1, 2 do cmd.rpm[i] = PW.propRpm(i, cmd.rpm[i]) end
            if sim.learn then
                SID.update(s, dbg.u, C.elZero, s.dt)
                SID.apply(s.dt)
            end
            stats.maxAtt = math.max(stats.maxAtt, t > 1 and dbg.attErr or 0)
            stats.maxRpm = math.max(stats.maxRpm, cmd.rpm[1], cmd.rpm[2])
            if ref.target and t > (ref.settle or 0) then
                stats.maxPosErr = math.max(stats.maxPosErr, V.dist(s.p, ref.target))
            end
            if verbose and t >= nextPrint then
                nextPrint = nextPrint + (verbose2 and 0.05 or 0.5)
                print(string.format("%5.2f p=%s v=%s sp=%5.1f pitch=%5.1f belly=%5.1f hdg=%5.1f att=%5.1f rpm=%4.0f,%4.0f T=%5.0f,%5.0f tilt=%4.1f,%4.1f el=%5.1f,%5.1f wc=%.2f",
                    t, V.fmt(s.p, 1), V.fmt(s.v, 1), s.speed, s.pitch, s.belly, s.heading, dbg.attErr, cmd.rpm[1], cmd.rpm[2],
                    sim.thrust and sim.thrust[1] or 0, sim.thrust and sim.thrust[2] or 0,
                    math.deg(math.acos(V.clamp(V.dot(sim.dir[1], sim.A.props[1].axis), -1, 1))),
                    math.deg(math.acos(V.clamp(V.dot(sim.dir[2], sim.A.props[2].axis), -1, 1))), sim.el[1], sim.el[2], dbg.wc))
            end
            if verbose and verbose2 then
                print(string.format("      xd=%s Freq=%s a=%s Treq=%.0f", V.fmt(dbg.xd, 2), V.fmt(dbg.Freq, 0), V.fmt(dbg.a, 1), dbg.Treq))
                print(string.format("      e=%s wb=%s wd=%s auth=%s tau=%s u=%s", V.fmt(dbg.err, 3), V.fmt(s.wb, 3), V.fmt(dbg.wd, 3),
                    V.fmt(dbg.auth, 0), V.fmt(dbg.tau, 0), table.concat((function() local o = {} for i = 1, 8 do o[i] = string.format("%.2f", dbg.u[i]) end return o end)(), ",")))
            end
            if check then check(s, t, stats, dbg) end
        end
        pose = sim:tick(cmd)
        stats.minY = math.min(stats.minY, sim.p[2])
        t = t + 0.05
        stats.overTicks = sim.overTicks
        stats.maxLoad = math.max(stats.maxLoad or 0, sim.load or 0)
        if sim.crashed then stats.crashed = true break end
        if sim.p[2] ~= sim.p[2] then stats.nan = true break end
    end
    stats.final = E.s
    return stats
end

local function holdAt(target, belly, vmax)
    return function(s, t)
        local d = V.sub(target, s.p)
        return {vcmd = V.clampLen(V.scale(d, 0.8), vmax or 6), belly = belly, target = target, hold = V.len(d) < 4, settle = 6}
    end
end

local results = {}
local function report(st, ok, extra)
    results[#results + 1] = {st.name, ok}
    print(string.format("%-28s %s  maxAtt(after 1s)=%5.1f deg  maxPosErr=%5.2f  minY=%6.1f  maxRpm=%4.0f %s%s",
        st.name, ok and "PASS" or "FAIL", st.maxAtt, st.maxPosErr, st.minY, st.maxRpm, st.crashed and "CRASHED " or "",
        extra or ""))
end

local S = {}

S.hover = function()
    local sim = newSim{pos = {0, 80, 0}, q = NOSE_UP, spun = true}
    local st = run("hover hold", sim, 12, holdAt({0, 80, 0}, 90))
    report(st, not st.crashed and st.maxPosErr < 0.5 and st.maxAtt < 10)
end

S.hover_kick = function()
    local sim = newSim{pos = {0, 80, 0}, q = V.qmul(NOSE_UP, V.qaxis(V.unit({0, 1, 1}), math.rad(25))), w = {0.3, -0.4, 0.5}, spun = true}
    local st = run("hover recover 25deg+spin", sim, 12, holdAt({0, 80, 0}, 90))
    report(st, not st.crashed and st.maxPosErr < 1.5)
end

S.translate = function()
    local sim = newSim{pos = {0, 80, 0}, q = NOSE_UP, spun = true}
    local tgt = {12, 86, -8}
    local st = run("hover translate", sim, 16, holdAt(tgt, 90))
    local e = V.dist(st.final.p, tgt)
    report(st, not st.crashed and e < 0.5, string.format(" final err=%.2f", e))
end

S.yaw = function()
    local sim = newSim{pos = {0, 80, 0}, q = NOSE_UP, spun = true}
    local st = run("hover heading 90->180", sim, 25, holdAt({0, 80, 0}, 180))
    local be = math.abs(V.wrap180(st.final.belly - 180))
    report(st, not st.crashed and be < 5 and st.maxPosErr < 1.0, string.format(" belly err=%.1f", be))
end

S.cruise = function()
    local sim = newSim{pos = {0, 80, 0}, q = NOSE_UP, spun = true}
    local V0 = 22
    local function guide(s, t)
        local vx = V.clamp((t - 1) * 3, 0, V0)
        if t > 25 then vx = V.clamp(V0 - (t - 25) * 3, 0, V0) end
        local vy = V.clamp(0.6 * (80 - s.p[2]), -3, 3)
        return {vcmd = {vx, vy, V.clamp(-0.5 * s.p[3], -3, 3)}, belly = 90}
    end
    local maxDy = 0
    local st = run("hover->cruise 22->hover", sim, 38, guide, function(s, t) maxDy = math.max(maxDy, math.abs(s.p[2] - 80)) end)
    report(st, not st.crashed and maxDy < 4 and st.final.speed < 1.5,
        string.format(" max alt err=%.2f final speed=%.2f x=%.0f", maxDy, st.final.speed, st.final.p[1]))
end

S.turn = function()
    local sim = newSim{pos = {0, 80, 0}, q = NOSE_UP, spun = true}
    local V0 = 22
    local function guide(s, t)
        local sp = V.clamp((t - 1) * 3, 0, V0)
        -- 180 deg turn at 8 deg/s (rolling about the nose is slow), belly toward travel as nav
        -- asks (a belly left behind puts the one-sided sails' lift side down)
        local hdg = t < 10 and 90 or 90 + math.min((t - 10) * 8, 180)
        local d = C.compassVec(hdg)
        local vy = V.clamp(0.6 * (80 - s.p[2]), -3, 3)
        return {vcmd = {d[1] * sp, vy, d[3] * sp}, belly = hdg}
    end
    local maxDy = 0
    local st = run("cruise 180 turn", sim, 40, guide, function(s, t) maxDy = math.max(maxDy, math.abs(s.p[2] - 80)) end)
    report(st, not st.crashed and maxDy < 5 and math.abs(V.wrap180(st.final.belly - 270)) < 20,
        string.format(" max alt err=%.2f final belly=%.0f", maxDy, st.final.belly))
end

S.wrongmodel = function()
    local sim = newSim{pos = {0, 80, 0}, q = NOSE_UP, spun = true, truth = {kT = 4.5 * 0.8, kA = 1.25}, truthMass = model.mass * 1.1}
    local st = run("hover, model 20% off, no learning", sim, 15, holdAt({0, 80, 0}, 90))
    report(st, not st.crashed and st.maxPosErr < 2.5, "  (reference: what learning has to fix)")
    -- the same with learning on, then a cruise leg so the sail scale gets excited too
    sim = newSim{pos = {0, 80, 0}, q = NOSE_UP, spun = true, truth = {kT = 4.5 * 0.8, kA = 1.25}, truthMass = model.mass * 1.1}
    SID.reset()
    sim.learn = true
    st = run("  + learning (hover)", sim, 15, holdAt({0, 80, 0}, 90))
    report(st, not st.crashed and st.maxPosErr < 1.0, "  " .. SID.summary())
    local function guide(s, t)
        local vx = V.clamp(t * 3, 0, 20)
        if t > 20 then vx = V.clamp(20 - (t - 20) * 3, 0, 20) end
        return {vcmd = {vx, V.clamp(0.6 * (80 - s.p[2]), -3, 3), V.clamp(-0.5 * s.p[3], -3, 3)}, belly = 90}
    end
    local maxDy = 0
    st = run("  + learning (cruise leg)", sim, 32, guide, function(s) maxDy = math.max(maxDy, math.abs(s.p[2] - 80)) end)
    report(st, not st.crashed and maxDy < 5, string.format(" max alt err=%.2f  %s  (truth: kT %.2f kA 1.25 mass x1.1)", maxDy, SID.summary(), 4.5 * 0.8))
end

-- stress: 3 of 7 engines lit, and the drone knows it (engines wired): it must fly inside the budget
S.lowpower = function()
    local sim = newSim{pos = {0, 80, 0}, q = NOSE_UP, spun = true, engines = 3, knownEngines = 3}
    local tgt = {12, 86, -8}
    local st = run("translate on 3 engines", sim, 16, holdAt(tgt, 90))
    local e = V.dist(st.final.p, tgt)
    report(st, not st.crashed and e < 1.0 and st.overTicks == 0,
        string.format(" final err=%.2f overstressed %d ticks, max load %.0f / %.0f", e, st.overTicks, st.maxLoad, sim.capacity))
end
-- 4 engines flame out mid-hover and the drone isn't told (engines not wired): it seizes, sheds,
-- learns the capacity and must keep flying
S.flameout = function()
    local sim = newSim{pos = {0, 80, 0}, q = NOSE_UP, spun = true}
    local tgt = {0, 96, 0}                                   -- a hard climb: props near full
    local st = run("flameout 7->3 engines (unseen)", sim, 16, holdAt(tgt, 90), function(s, t)
        if t > 0.6 then sim.capacity = 3 * PW.ENGINE_SU end
    end)
    local e = V.dist(st.final.p, tgt)
    report(st, not st.crashed and e < 1.5 and st.minY > 70,
        string.format(" final err=%.2f overstressed %d ticks, capacity learned %s", e, st.overTicks,
            PW.capLearned and string.format("%.0f", PW.capLearned) or "-"))
end

local order = {"hover", "hover_kick", "translate", "yaw", "cruise", "turn", "wrongmodel", "lowpower", "flameout"}
for _, k in ipairs(order) do
    if which == "all" or which == k then
        local t0 = os.clock()
        S[k]()
        if verbose then print(string.format("  (%.2fs cpu)", os.clock() - t0)) end
    end
end

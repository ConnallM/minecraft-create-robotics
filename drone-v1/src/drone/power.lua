-- power.lua: the drivetrain's stress budget, and fuel.
--
-- Stress (Create): one kinetic network, engines -> gearboxes -> 4 RSCs -> props / elevon springs.
--   capacity = sum over lit engines of 64 SU/rpm x 32 rpm  (portable engine, simulated-server.toml)
--   load     = sum over consumers of impact (SU/rpm) x |their rpm|
--     gyro prop bearing: 2 SU/rpm per blade (Aeronautics: max(sails, 2) x 2)
--     elevon: torsion spring 16 + mechanical bearing 4 SU/rpm, at the elevon RSC's rpm
--     mechanical arm (refuelling): 2 SU/rpm at the engine speed
-- Over capacity the whole network seizes (every rpm 0: no thrust). So: the props get the
-- budget first; the elevons get what is left, and only run fast when far from where they are
-- going (holding a deflection needs only a slow turn against the spring's limit).
-- A stressometer (Create stress gauge) on the network, if wired, gives the real load and
-- capacity every tick: the capacity is then read, not guessed, and whatever the model doesn't
-- count (the arm, friction-free extras) is measured as `other` (load - modelled consumers).
-- Every Avionics kinetic peripheral reads getStressImpact() (SU/rpm), getSpeed() and
-- isOverstressed() for free, so the impacts are measured, and an overstress is seen the tick
-- it happens: the elevons drop to 1 rpm, the props to 85% until it clears, and the capacity
-- is learned down to the load that overstressed it (engines not wired = capacity is a guess).
--
-- Fuel: a portable engine burns 1 tick of fuel per game tick while lit, whatever the load
-- (furnace burn times: coal 1600 ticks). Fuel in the wired barrels/depots (+ in the engines
-- when they are wired) / lit engines = seconds left.
local V = require("vec")
local P = {}

P.MARGIN = 0.85          -- use this much of the capacity
P.ENGINE_SU = 64 * 32    -- per lit portable engine (x2 superheated: 64 rpm)
P.ARM = 2 * 32           -- the refuelling arm
P.ELEV_MIN = 4           -- rpm: holding / small corrections
P.ELEV_MAX = 24          -- rpm: big moves (bearing 7.2 deg/tick)
P.ELEV_GAIN = 1.5        -- rpm per degree of elevon error
P.RPM_MAX = 256
P.SHED_S = 1.0           -- s to keep shedding after an overstress clears

P.engines = 7
P.kProp = {16, 16}       -- SU/rpm per prop (8 blades)
P.kElev = {20, 20}       -- SU/rpm per elevon drive
P.capLearned = nil       -- capacity learned from an overstress (engines not wired); cleared at launch
P.state = {cap = 0, budget = 0, load = 0, over = false, propMax = 256, shedUntil = 0, overN = 0,
           measured = false, enginesLit = nil}
P.fuel = {ticks = nil, secs = nil, items = 0, unknown = {}, engineTicks = nil, t = nil}

local log = function() end
local cmdRpm = {0, 0}     -- last prop rpm commanded (abs)
local cmdErpm = {0, 0}    -- last elevon rpm commanded (abs)

function P.reset()
    cmdRpm, cmdErpm = {0, 0}, {0, 0}
    P.capLearned = nil
    P.state = {cap = 0, budget = 0, load = 0, over = false, propMax = P.RPM_MAX, shedUntil = 0, overN = 0,
               measured = false, enginesLit = nil}
end

function P.init(cfg, model, logger)
    log = logger or log
    cfg = cfg or {}
    P.engines = cfg.engines or (model and model.engines) or P.engines
    for i, pr in ipairs(model and model.props or {}) do
        if i <= 2 then P.kProp[i] = 2 * math.max(pr.sails or 8, 2) end
    end
    if cfg.power then for k, v in pairs(cfg.power) do P[k] = v end end
end

-- elevon rpm wanted for an error of `err` degrees, before the budget
function P.elevWant(err)
    if math.abs(err) < 0.5 then return P.ELEV_MIN end
    return V.clamp(math.abs(err) * P.ELEV_GAIN, P.ELEV_MIN, P.ELEV_MAX)
end

local function capacity()
    local st = P.state
    local cap
    if st.enginesLit then cap = st.enginesLit * P.ENGINE_SU
    else cap = P.engines * P.ENGINE_SU end
    if st.engineCap and st.engineCap > 0 then cap = st.engineCap end     -- measured from wired engines
    if st.gaugeCap then return st.gaugeCap end                           -- stressometer: the real thing
    if P.capLearned then cap = math.min(cap, P.capLearned) end
    return cap
end

-- once per tick, after hw.read(): hs.kin = {over, kProp = {}, kElev = {}, engineCap, enginesLit}
function P.update(hs, now)
    local st, k = P.state, hs.kin or {}
    for i = 1, 2 do
        if k.kProp and k.kProp[i] and k.kProp[i] > 0 then P.kProp[i] = k.kProp[i] st.measured = true end
        if k.kElev and k.kElev[i] and k.kElev[i] > 0 then P.kElev[i] = k.kElev[i] end
    end
    st.enginesLit, st.engineCap = k.enginesLit, k.engineCap
    st.gaugeCap = (k.gaugeCap and k.gaugeCap > 0) and k.gaugeCap or nil
    st.cap = capacity()
    local mine = P.kProp[1] * cmdRpm[1] + P.kProp[2] * cmdRpm[2] + P.kElev[1] * cmdErpm[1] + P.kElev[2] * cmdErpm[2]
    if k.gaugeLoad and st.gaugeCap then
        -- what the gauge sees beyond the props and elevons (the arm etc.), smoothed; the
        -- writes land a tick after they are counted, so only follow it slowly
        st.other = V.clamp((st.other or P.ARM) + 0.05 * ((k.gaugeLoad - mine) - (st.other or P.ARM)), 0, st.cap)
        st.gaugeLoad = k.gaugeLoad
    end
    local other = st.other or P.ARM
    st.budget = st.cap * P.MARGIN - other
    st.load = other + mine
    -- the props may use what is left after both elevons at their slowest
    local reserve = (P.kElev[1] + P.kElev[2]) * P.ELEV_MIN
    st.propMax = V.clamp((st.budget - reserve) / (P.kProp[1] + P.kProp[2]), 0, P.RPM_MAX)
    if k.over then
        if not st.over then
            st.overN = st.overN + 1
            -- the network seized at this load: the real capacity is below it
            local learned = st.load * 0.95
            if not st.gaugeCap and (not P.capLearned or learned < P.capLearned) then P.capLearned = learned end
            log("STRESS", "OVERSTRESSED at load %.0f SU (cap guess %.0f) - shedding; capacity now %.0f",
                st.load, st.cap, P.capLearned or st.cap)
        end
        st.shedUntil = now + P.SHED_S
        st.propMax = math.min(st.propMax, math.max(cmdRpm[1], cmdRpm[2]) * 0.85)
    elseif st.over then
        log("STRESS", "overstress cleared (load %.0f)", st.load)
    end
    st.over = k.over and true or false
    st.shed = now < st.shedUntil
    return st
end

-- the prop rpm hw may command (abs); records it for the load
function P.propRpm(i, rpm)
    local r = math.min(math.abs(rpm), P.state.propMax)
    cmdRpm[i] = r
    return r
end

-- the elevon rpm hw may command for an error of err degrees (abs; 0 = stopped)
function P.elevRpm(i, err, stopped)
    if stopped then cmdErpm[i] = 0 return 0 end           -- RSC at 0, spring limit 0
    local st = P.state
    local want = P.elevWant(err)
    if st.shed then want = 1 end
    -- what the props leave, shared so both elevons may run at the same rpm
    local left = st.budget - P.kProp[1] * cmdRpm[1] - P.kProp[2] * cmdRpm[2]
    local allow = left / (P.kElev[1] + P.kElev[2])
    local r = math.floor(V.clamp(math.min(want, allow), 1, P.ELEV_MAX))
    cmdErpm[i] = r
    return r
end

-- ------------------------------------------------------------------ fuel
-- furnace burn times (ticks); unknown items are listed, not counted
P.BURN = {
    ["minecraft:coal"] = 1600, ["minecraft:charcoal"] = 1600, ["minecraft:coal_block"] = 16000,
    ["minecraft:blaze_rod"] = 2400, ["minecraft:lava_bucket"] = 20000, ["minecraft:dried_kelp_block"] = 4000,
    ["minecraft:stick"] = 100, ["minecraft:bamboo"] = 50, ["minecraft:scaffolding"] = 50,
    ["create:blaze_cake"] = 0,
}
local function burnOf(name)
    if P.BURN[name] then return P.BURN[name] end
    if name:find("_planks$") or name:find("_log$") or name:find("_wood$") or name:find("_stem$") then return 300 end
    if name:find("_slab$") then return 150 end
    return nil
end
P.burnOf = burnOf

-- main-thread calls (inventory list): run from a slow loop, not the control tick.
-- invs = {name = peripheral}, engines = {name = peripheral}
function P.readFuel(invs, engines, now)
    local ticks, items, unknown = 0, 0, {}
    for _, inv in pairs(invs) do
        local ok, l = pcall(inv.list)
        if ok and type(l) == "table" then
            for _, it in pairs(l) do
                local b = burnOf(it.name)
                if b then ticks, items = ticks + b * it.count, items + it.count
                else unknown[it.name] = (unknown[it.name] or 0) + it.count end
            end
        end
    end
    local engTicks, lit, n = nil, 0, 0
    for _, e in pairs(engines) do
        n = n + 1
        local okb, bt = pcall(e.getTotalBurnTime)
        if okb and type(bt) == "number" then engTicks = (engTicks or 0) + bt end
        local okl, l = pcall(e.isLit)
        if okl and l then lit = lit + 1 end
    end
    local burning = n > 0 and lit or P.engines
    if n == 0 and P.state.gaugeCap then          -- stressometer: capacity says how many are lit
        burning = math.max(1, math.floor(P.state.gaugeCap / P.ENGINE_SU + 0.5))
        lit = burning
    end
    local f = P.fuel
    f.ticks, f.items, f.unknown, f.engineTicks, f.lit = ticks + (engTicks or 0), items, unknown, engTicks,
        (n > 0 or P.state.gaugeCap) and lit or nil
    f.secs = burning > 0 and (f.ticks / burning / 20) or 0
    f.t = now
    return f
end

function P.commanded() return {cmdRpm[1], cmdRpm[2]}, {cmdErpm[1], cmdErpm[2]} end

return P

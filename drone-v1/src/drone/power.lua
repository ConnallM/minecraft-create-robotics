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
-- Most engines are NOT on the CC network, so the capacity is never counted from the wired ones:
-- it is the stressometer's reading, else every engine (P.engines x 2048 SU), learned down on an
-- overstress. Lit engines = gauge capacity / 2048. The station shows generation as a % of the
-- all-engines maximum and the load as a % of what is generated.
--
-- Fuel: a portable engine burns 1 tick of fuel per game tick while lit, whatever the load
-- (furnace burn times: coal 1600 ticks). It holds one 64-item slot plus the item burning
-- (getTotalBurnTime = burning + count x item burn). Coal sits in the barrels and depots (read),
-- the wired engines (read), the unwired engines and the arm's hand (not readable: estimated by
-- a balance - what leaves the barrels/depots goes into the arm/engines, lit engines burn 1
-- tick/tick; at boot the lit ones are assumed full).
--   fuel % = all of that / (barrels full + every engine full), 0 only when the barrels and
--   depots are empty and no engine is lit.
--   secs (low-fuel RTH) = what is READ (barrels, depots, wired engines) / lit engines - it
--   does not lean on the estimate; secsAll counts the estimate too.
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
P.STACK = 64             -- coal per slot
P.COAL = 1600            -- ticks per coal: the reference fuel for the full mark
P.ENGINE_FULL = (P.STACK + 1) * P.COAL   -- slot full + one burning
P.HAND = P.STACK * P.COAL                -- the arm's hand at most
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
    if st.gaugeCap then return st.gaugeCap end                           -- stressometer: the real thing
    local cap = P.engines * P.ENGINE_SU
    -- the wired engines' sum only when every engine is wired (a few wired say nothing about the rest)
    if st.engineCap and st.engineCap > 0 and (st.enginesWired or 0) >= P.engines then cap = st.engineCap end
    if P.capLearned then cap = math.min(cap, P.capLearned) end
    return cap
end

-- engines lit: from the stressometer's capacity, or the wired engines if they are all wired; nil = unknown
function P.litEngines()
    local st = P.state
    -- the raw gauge reading: 0 there means every engine is out (the budget ignores a 0, this doesn't)
    if st.gaugeRaw then return V.clamp(math.floor(st.gaugeRaw / P.ENGINE_SU + 0.5), 0, P.engines) end
    if st.enginesLit and (st.enginesWired or 0) >= P.engines then return st.enginesLit end
    return nil
end

-- once per tick, after hw.read(): hs.kin = {over, kProp = {}, kElev = {}, engineCap, enginesLit}
function P.update(hs, now)
    local st, k = P.state, hs.kin or {}
    for i = 1, 2 do
        if k.kProp and k.kProp[i] and k.kProp[i] > 0 then P.kProp[i] = k.kProp[i] st.measured = true end
        if k.kElev and k.kElev[i] and k.kElev[i] > 0 then P.kElev[i] = k.kElev[i] end
    end
    st.enginesLit, st.engineCap, st.enginesWired = k.enginesLit, k.engineCap, k.enginesWired
    st.gaugeRaw = tonumber(k.gaugeCap)
    st.gaugeCap = (k.gaugeCap and k.gaugeCap > 0) and k.gaugeCap or nil
    st.cap = capacity()
    st.capMax = P.engines * P.ENGINE_SU
    st.lit = P.litEngines()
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
    -- for the station: generation as a fraction of all engines, use as a fraction of generation
    -- (the gauge's load when there is one, else the modelled load)
    local gen = st.gaugeRaw or st.cap
    local load = st.gaugeRaw and (k.gaugeLoad or 0) or st.load
    st.genFrac = st.capMax > 0 and gen / st.capMax or 0
    st.useFrac = gen > 0 and load / gen or (load > 0 and 1 or 0)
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
-- invs = {name = peripheral} (barrels count toward the full mark, depots don't),
-- engines = {name = peripheral} (the wired ones)
local slots = {}     -- inventory name -> size(), read once
function P.readFuel(invs, engines, now)
    local store, items, unknown, barrelCap = 0, 0, {}, 0
    for name, inv in pairs(invs) do
        local ok, l = pcall(inv.list)
        if ok and type(l) == "table" then
            for _, it in pairs(l) do
                local b = burnOf(it.name)
                if b then store, items = store + b * it.count, items + it.count
                else unknown[it.name] = (unknown[it.name] or 0) + it.count end
            end
        end
        if not name:find("depot") then
            if not slots[name] then local oks, n = pcall(inv.size) slots[name] = oks and tonumber(n) or 27 end
            barrelCap = barrelCap + slots[name] * P.STACK * P.COAL
        end
    end
    local wiredTicks, wiredLit, nWired = 0, 0, 0
    for _, e in pairs(engines) do
        nWired = nWired + 1
        local okb, bt = pcall(e.getTotalBurnTime)
        if okb and type(bt) == "number" then wiredTicks = wiredTicks + bt end
        local okl, l = pcall(e.isLit)
        if okl and l then wiredLit = wiredLit + 1 end
    end
    local lit = P.litEngines()
    if not lit and nWired >= P.engines then lit = wiredLit end
    local nU = math.max(0, P.engines - nWired)                       -- engines nobody can read
    local litU = lit and math.max(0, lit - wiredLit) or nil
    local f = P.fuel
    -- the unwired engines + the arm's hand: a balance, clamped to what they can hold
    local dt = f.t and math.max(0, now - f.t) or 0
    local burnU = litU or nU
    if f.est == nil then
        f.est = burnU * P.ENGINE_FULL
    else
        local moved = math.max(0, (f.store or store) - store)        -- left the barrels/depots
        f.est = f.est + moved - burnU * dt * 20
    end
    local hi = nU * P.ENGINE_FULL + P.HAND
    if lit and litU == 0 and store == 0 then hi = 0 end             -- nothing lit, nothing stored: empty
    local lo = (litU and litU > 0) and litU * 20 or 0                -- a lit engine has something in it
    f.est = V.clamp(f.est, lo, math.max(lo, hi))
    f.store = store
    local burning = lit or P.engines
    local read = store + wiredTicks
    f.ticks, f.items, f.unknown, f.engineTicks, f.lit, f.wired = read, items, unknown, nWired > 0 and wiredTicks or nil, lit, nWired
    f.total = read + f.est
    f.full = barrelCap + P.engines * P.ENGINE_FULL
    f.frac = f.full > 0 and math.min(1, f.total / f.full) or nil
    if f.frac and f.total > 0 then f.frac = math.max(f.frac, 0.01) end   -- never 0% while anything is left
    f.secs = burning > 0 and (read / burning / 20) or 0
    f.secsAll = burning > 0 and (f.total / burning / 20) or 0
    f.t = now
    return f
end

function P.commanded() return {cmdRpm[1], cmdRpm[2]}, {cmdErpm[1], cmdErpm[2]} end

return P

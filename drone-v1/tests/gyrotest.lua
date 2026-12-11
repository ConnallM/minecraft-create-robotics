-- gyrotest.lua: how fast a gyroscopic propeller bearing follows a CC-set tilt target
-- (drone-v1 physics test 8). Run:  gyrotest [side] [seconds per step]
--
-- Needs: one gyroscopic propeller bearing (default: back side). It should be
-- ASSEMBLED with blades and SPINNING: the mod's tilt step depends on the bearing's
-- speed, so run this at a few RPMs (e.g. 16, 32, 64, 128) and compare.
-- Redstone into the bearing locks it straight - keep it unpowered.
--
-- Writes: log.txt (epoch_ms G EVENT ...), data/<epoch>_gyro.csv (every tick),
--         gyro_summary.csv (one line per step, appended across runs).

local args = {...}
local SIDE = args[1] or "back"
local STEP_S = tonumber(args[2]) or 3      -- seconds to record after each target change
local CONE = 12                            -- mod clamps tilt to this cone (deg)

-- ---------------------------------------------------------------- logging
local function now() return os.epoch("utc") end
local function log(ev, ...)
  local parts = {tostring(now()), "G", ev}
  for _, v in ipairs({...}) do parts[#parts + 1] = tostring(v) end
  local line = table.concat(parts, " ")
  local f = fs.open("log.txt", "a")
  if f then f.writeLine(line) f.close() end
  if fs.exists("log.txt") and fs.getSize("log.txt") > 200000 then
    if fs.exists("log.old") then fs.delete("log.old") end
    fs.move("log.txt", "log.old")
  end
end
local function say(...) local s = table.concat({...}, " ") print(s) log("OUT", s) end

-- ---------------------------------------------------------------- vectors
local function dot(a, b) return a[1] * b[1] + a[2] * b[2] + a[3] * b[3] end
local function cross(a, b) return {a[2] * b[3] - a[3] * b[2], a[3] * b[1] - a[1] * b[3], a[1] * b[2] - a[2] * b[1]} end
local function norm(a) local l = math.sqrt(dot(a, a)) return {a[1] / l, a[2] / l, a[3] / l} end
local function rotTowards(n, axis, deg)    -- n tilted by deg toward unit axis (axis perpendicular to n)
  local r = math.rad(deg)
  return norm({n[1] * math.cos(r) + axis[1] * math.sin(r),
               n[2] * math.cos(r) + axis[2] * math.sin(r),
               n[3] * math.cos(r) + axis[3] * math.sin(r)})
end
local function angleDeg(a, b)
  local c = dot(norm(a), norm(b)) if c > 1 then c = 1 elseif c < -1 then c = -1 end
  return math.deg(math.acos(c))
end
local function vstr(v) return string.format("%.4f,%.4f,%.4f", v[1], v[2], v[3]) end

-- ---------------------------------------------------------------- peripheral
local g = peripheral.wrap(SIDE)
if not (g and g.setManualTarget) then
  g = nil
  for _, name in ipairs(peripheral.getNames()) do
    local p = peripheral.wrap(name)
    if p and p.setManualTarget then g, SIDE = p, name break end
  end
end
if not (g and g.setManualTarget) then
  printError("No gyroscopic propeller bearing with setManualTarget on '" .. SIDE .. "'. Peripherals: "
    .. table.concat(peripheral.getNames(), ", "))
  return
end

local function try(fn, ...) local ok, v = pcall(fn, ...) if ok then return v end return nil end
local function rpm() return try(g.getRotationSpeed) or try(g.getSpeed) or 0 end
local function tiltNow() return try(g.getTiltAngle) end
local function thrustVec() return try(g.getThrustVector) end

local n = try(g.getBlockNormal)
if not n then printError("getBlockNormal failed") return end
n = {n[1], n[2], n[3]}
-- two axes perpendicular to the normal
local helper = math.abs(n[2]) < 0.9 and {0, 1, 0} or {1, 0, 0}
local u = norm(cross(n, helper))
local w = norm(cross(n, u))

local assembled = try(g.isAssembled)
local r0 = rpm()
say(string.format("gyrotest on %s: normal %s  assembled=%s  rpm=%.1f  stab=%s  tilt=%s",
  SIDE, vstr(n), tostring(assembled), r0, tostring(try(g.getStabilizationStrength)), tostring(tiltNow())))
if redstone.getInput(SIDE) then say("WARNING: redstone on " .. SIDE .. " - the bearing is locked straight") end
if not assembled then say("WARNING: not assembled - the tilt may not move. Assemble it with blades and spin it.") end
if math.abs(r0) < 0.01 then say("WARNING: bearing not spinning - tilt rate depends on speed") end

-- ---------------------------------------------------------------- recording
fs.makeDir("data")
local csvName = "data/" .. now() .. "_gyro.csv"
local csv = fs.open(csvName, "w")
csv.writeLine("t_ms,tick,step,target_deg,target_axis,tilt_deg,thrust_x,thrust_y,thrust_z,thrust_off_deg,rpm")

local tick = 0
local summary = {}
local units = nil          -- getTiltAngle units, detected from the first full-cone step

-- one step: set target, record STEP_S seconds every tick, analyse
local function step(name, targetDeg, axis, axisName)
  local target = (targetDeg == 0) and n or rotTowards(n, axis, targetDeg)
  local startTilt = tiltNow() or 0
  local t0 = now()
  local okSet, err = pcall(g.setManualTarget, target)
  if not okSet then say("setManualTarget failed: " .. tostring(err)) return end
  log("STEP", name, "target_deg", targetDeg, "axis", axisName, "vec", vstr(target), "start_tilt", startTilt)
  local samples = {}
  local ticks = math.floor(STEP_S * 20 + 0.5)
  for i = 1, ticks do
    local tm = os.startTimer(0)
    repeat local _, id = os.pullEvent("timer") until id == tm
    tick = tick + 1
    local tl = tiltNow() or 0
    local tv = thrustVec()
    local off = tv and angleDeg(tv, n) or -1
    local r = rpm()
    samples[#samples + 1] = {t = now() - t0, tilt = tl, off = off}
    csv.writeLine(string.format("%d,%d,%s,%.2f,%s,%.5f,%s,%s,%s,%.4f,%.2f", now(), tick, name, targetDeg, axisName,
      tl, tv and string.format("%.5f", tv[1]) or "", tv and string.format("%.5f", tv[2]) or "",
      tv and string.format("%.5f", tv[3]) or "", off, r))
  end
  csv.flush()

  -- analysis on the reported tilt magnitude
  local final = samples[#samples].tilt
  local a, b = startTilt, final
  local span = b - a
  local function crossT(frac)
    if math.abs(span) < 1e-6 then return nil end
    local lvl = a + span * frac
    for _, s in ipairs(samples) do
      if (span > 0 and s.tilt >= lvl) or (span < 0 and s.tilt <= lvl) then return s.t end
    end
  end
  local maxRate, prev = 0, startTilt
  for _, s in ipairs(samples) do
    maxRate = math.max(maxRate, math.abs(s.tilt - prev)) prev = s.tilt
  end
  local peak = startTilt
  for _, s in ipairs(samples) do if math.abs(s.tilt - a) > math.abs(peak - a) then peak = s.tilt end end
  local over = (math.abs(span) > 1e-6) and (math.abs(peak - a) - math.abs(span)) / math.abs(span) * 100 or 0
  local t10, t63, t90, t98 = crossT(0.1), crossT(0.632), crossT(0.9), crossT(0.98)
  -- edge-to-opposite-edge: |tilt| starts and ends the same but dips through 0 on the way
  if math.abs(span) < 0.5 and math.abs(a) > 1 then
    local minI, minV = 1, math.huge
    for i, s in ipairs(samples) do if s.tilt < minV then minI, minV = i, s.tilt end end
    if minV < math.abs(a) * 0.5 then
      local tCross, tBack = samples[minI].t, nil
      for i = minI, #samples do
        if samples[i].tilt >= math.abs(b) * 0.9 then tBack = samples[i].t break end
      end
      say(string.format("%-10s crossed centre at %dms (min %.2f), back to 90%% at %s ms", name, tCross, minV,
        tBack and tostring(tBack) or "-"))
      log("CROSS", name, "t_cross", tCross, "min", minV, "t90_back", tBack)
      t90 = tBack
    end
  end
  local row = {name = name, target = targetDeg, start = startTilt, final = final, t10 = t10, t63 = t63, t90 = t90,
               t98 = t98, rate = maxRate, over = over, rpm = rpm()}
  summary[#summary + 1] = row
  local function ms(x) return x and string.format("%4d", x) or "  - " end
  say(string.format("%-10s tgt %5.1f  %6.2f->%6.2f  t63 %sms t90 %sms t98 %sms  max %.2f/tick  over %.0f%%",
    name, targetDeg, startTilt, final, ms(t63), ms(t90), ms(t98), maxRate, over))
  log("RESULT", name, "target", targetDeg, "start", startTilt, "final", final, "t10", t10, "t63", t63, "t90", t90,
      "t98", t98, "maxstep", maxRate, "overshoot_pct", over, "rpm", row.rpm)
end

-- ---------------------------------------------------------------- the test
local ok, err = pcall(function()
  step("centre", 0, u, "u")                -- settle straight first
  step("u+12", 12, u, "u")                 -- full cone step
  step("u-12", -12, u, "u")                -- edge to opposite edge (passes through 0: |tilt| dips)
  step("centre2", 0, u, "u")
  step("w+12", 12, w, "w")                 -- other axis
  step("w+6", 6, w, "w")                   -- small step
  step("w+30", 30, w, "w")                 -- beyond the cone: should clamp at 12
  step("centre3", 0, u, "u")
  -- 1 Hz sine at 6 deg about u: follow / lag check
  local t0 = now()
  local peakT, peakVal = 0, 0
  log("SINE", "start", "amp", 6, "hz", 1)
  for i = 1, 60 do
    local s = (now() - t0) / 1000
    local d = 6 * math.sin(2 * math.pi * s)
    g.setManualTarget(rotTowards(n, u, d))
    local tm = os.startTimer(0)
    repeat local _, id = os.pullEvent("timer") until id == tm
    tick = tick + 1
    local tl = tiltNow() or 0
    local tv = thrustVec()
    csv.writeLine(string.format("%d,%d,sine,%.2f,u,%.5f,,,,%.4f,%.2f", now(), tick, d, tl,
      tv and angleDeg(tv, n) or -1, rpm()))
    if i > 20 and tl > peakVal then peakVal, peakT = tl, s end
  end
  say(string.format("sine 6deg 1Hz: peak tilt %.2f (amplitude kept %.0f%%)", peakVal, peakVal / 6 * 100))
  log("SINE", "peak", peakVal)
end)
pcall(g.clearManualTarget)
csv.close()
if not ok then say("ERROR " .. tostring(err)) log("CRASH", tostring(err)) end

-- unit check + summary file
local full = summary[2]
if full then
  if math.abs(full.final) < 0.5 and math.abs(full.final) > 0.05 then units = "radians?" else units = "degrees" end
  say("getTiltAngle looks like " .. units .. " (full-cone step ended at " .. string.format("%.3f", full.final) .. ")")
end
local newFile = not fs.exists("gyro_summary.csv")
local sf = fs.open("gyro_summary.csv", "a")
if newFile then sf.writeLine("epoch_ms,rpm,step,target,start,final,t10_ms,t63_ms,t90_ms,t98_ms,max_step_per_tick,overshoot_pct") end
for _, r in ipairs(summary) do
  sf.writeLine(string.format("%d,%.1f,%s,%.1f,%.3f,%.3f,%s,%s,%s,%s,%.4f,%.1f", now(), r.rpm, r.name, r.target, r.start,
    r.final, tostring(r.t10 or ""), tostring(r.t63 or ""), tostring(r.t90 or ""), tostring(r.t98 or ""), r.rate, r.over))
end
sf.close()
say("done. every tick: " .. csvName .. "  summary: gyro_summary.csv  (rerun at other RPMs)")

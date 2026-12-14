import sys, os, time
from lupa.lua52 import LuaRuntime
os.chdir(sys.argv[1]); lua = LuaRuntime(unpack_returned_tuples=True)
import re
lua.globals().CMDS = lua.table(*[a for a in sys.argv[2:] if not re.match(r"^[A-Z_]+=", a)])
for a in sys.argv[2:]:
    m = re.match(r"^([A-Z_]+)=(.*)$", a)
    if m: lua.globals()[m.group(1)] = float(m.group(2)) if re.match(r"^[0-9.]+$", m.group(2)) else m.group(2)
lua.execute(r'''
OUT = {}
print = function(...) local t = {} for i = 1, select("#", ...) do t[#t+1] = tostring(select(i, ...)) end OUT[#OUT+1] = table.concat(t, " ") end
local files = {}
fs = {exists = function(p) if files[p] then return true end local f = io.open(p) if f then f:close() return true end return false end,
      getSize = function() return 0 end, delete = function(p) files[p] = nil end, move = function() end, makeDir = function() end,
      list = function() return {} end, getFreeSpace = function() return 900000 end, combine = function(a, b) return a .. "/" .. b end,
      open = function(p, m)
        if m == "a" then return {writeLine = function(l) if p:find("^data/") then APPENDS[#APPENDS+1] = p .. ": " .. l elseif l:find("DOCK") or l:find("ERR") or l:find("CAL") or l:find("REST") or l:find("FERRY") then LOGS[#LOGS+1] = l end end, flush = function() end, close = function() end} end
        if m == "w" then local buf = {} DATAFILES[p] = buf return {write = function(s) buf[#buf+1] = s end, writeLine = function(s) buf[#buf+1] = s .. "\n" end, flush = function() end, close = function() files[p] = table.concat(buf) end} end
        if files[p] then local c = files[p] return {readAll = function() return c end, close = function() end} end
        local f = io.open(p, "r") if not f then return nil end local c = f:read("*a") f:close()
        return {readAll = function() return c end, close = function() end}
      end}
FILES = files
if SCEN == "drone" then files["drone.id"] = "124" end
LOGS = {}
DATAFILES = {}
APPENDS = {}
redstone = {getSides = function() return {"top","bottom","left","right","front","back"} end, setOutput = function() end, getOutput = function() return false end}
peripheral = {getNames = function() return {"back", "redstone_relay_0"} end,
  getType = function(n) return n == "back" and "modem" or "redstone_relay" end,
  wrap = function(n) return {setOutput = function() end, getOutput = function() return true end, isWireless = function() return true end} end,
  find = function(t, f) if t == "speaker" then return nil end return {isWireless = function() return true end} end,
  getName = function() return "back" end}

-- mock 51x19 advanced-computer screen with windows
colors = {white=1, orange=2, magenta=4, lightBlue=8, yellow=16, lime=32, pink=64, gray=128, lightGray=256, cyan=512, purple=1024, blue=2048, brown=4096, green=8192, red=16384, black=32768}
SW, SH = 51, 19
GRID = {}
for y = 1, SH do GRID[y] = {} for x = 1, SW do GRID[y][x] = " " end end
local function mkwin(px, py, w, h)
  local o = {cx = 1, cy = 1}
  function o.getSize() return w, h end
  function o.setCursorPos(x, y) o.cx, o.cy = x, y end
  function o.getCursorPos() return o.cx, o.cy end
  function o.setTextColor() end function o.setBackgroundColor() end function o.setTextColour() end function o.setBackgroundColour() end
  function o.setCursorBlink() end function o.isColor() return true end
  function o.restoreCursor() end
  function o.write(t)
    t = tostring(t)
    for i = 1, #t do
      local x, y = px + o.cx - 1, py + o.cy - 1
      if o.cx >= 1 and o.cx <= w and o.cy >= 1 and o.cy <= h and x <= SW and y <= SH then GRID[y][x] = t:sub(i, i) end
      o.cx = o.cx + 1
    end
  end
  function o.clearLine() for x = 1, w do if py + o.cy - 1 <= SH then GRID[py + o.cy - 1][px + x - 1] = " " end end end
  function o.clear() for yy = 1, h do for x = 1, w do GRID[py + yy - 1][px + x - 1] = " " end end end
  function o.scroll() end
  return o
end
local NATIVE = mkwin(1, 1, SW, SH)
local CUR = NATIVE
window = {create = function(parent, x, y, w, h) return mkwin(x, y, w, h) end}
term = setmetatable({}, {__index = function(_, k) if k == "current" then return function() return CUR end end
  if k == "redirect" then return function(t) local old = CUR CUR = t return old end end
  if k == "native" then return function() return NATIVE end end
  return function(...) return CUR[k](...) end end})
write = function(t) CUR.write(t) end
function SNAP() local out = {} for y = 1, SH do out[y] = table.concat(GRID[y]) end return table.concat(out, "\n") end
textutils = {serialize = function() return "{}" end, serialise = function() return "{}" end, unserialise = function(x) return load("return " .. x)() end}
keys = {space = 57, q = 16}
-- CC-like event core for the docking sim: everything runs in coroutines,
-- os.pullEvent yields, timers fire in simulated time, rednet messages are
-- events, and parallel interleaves coroutines like CC's parallel API.
T = 0
os.epoch = function() return math.floor(T * 1000) end
os.clock = function() return T end
local timers, nextId = {}, 0
os.startTimer = function(d)
  nextId = nextId + 1
  timers[#timers + 1] = {id = nextId, at = T + math.max(d or 0, 0.05)}
  return nextId
end
os.cancelTimer = function(id) for i, t in ipairs(timers) do if t.id == id then table.remove(timers, i) return end end end
local queue = {}
os.queueEvent = function(...) queue[#queue + 1] = table.pack(...) end
os.pullEventRaw = function(f) return coroutine.yield(f) end
os.pullEvent = function(f)
  local ev = table.pack(coroutine.yield(f))
  if ev[1] == "terminate" then error("Terminated", 0) end
  return table.unpack(ev, 1, ev.n)
end
sleep = function(d)
  local id = os.startTimer(d or 0)
  repeat local _, t = os.pullEvent("timer") until t == id
end
-- message delivery: anything broadcast to the master side arrives as an event
function deliver(m, p) os.queueEvent("rednet_message", 1, m, p) end
rednet = {open = function() end, send = function() end,
  broadcast = function(m, p) if BROADCAST then BROADCAST(m, p) end end,
  receive = function(proto, timeout)
    local tid = timeout and os.startTimer(timeout)
    while true do
      local e, a, b, c = os.pullEvent()
      if e == "rednet_message" and (not proto or c == proto) then return a, b, c end
      if e == "timer" and a == tid then return nil end
    end
  end}
parallel = {waitForAny = function(...)
  local fns = table.pack(...)
  local cos, filt = {}, {}
  for i = 1, fns.n do cos[i] = coroutine.create(fns[i]) end
  local ev = {n = 0}
  while true do
    for i = 1, fns.n do
      local co = cos[i]
      if coroutine.status(co) == "suspended" and (filt[i] == nil or filt[i] == ev[1] or ev[1] == "terminate") then
        local r = table.pack(coroutine.resume(co, table.unpack(ev, 1, ev.n)))
        if not r[1] then error(r[2], 0) end
        filt[i] = r[2]
        if coroutine.status(co) == "dead" then return i end
      end
    end
    ev = table.pack(coroutine.yield())
  end
end}
parallel.waitForAll = parallel.waitForAny
-- the pump: run `main` as a coroutine, feeding it events until it ends
function RUN(main, tEnd)
  local co = coroutine.create(main)
  local filter
  local ev = {n = 0}
  local steps = 0
  while coroutine.status(co) ~= "dead" do
    local r = table.pack(coroutine.resume(co, table.unpack(ev, 1, ev.n)))
    if not r[1] then return false, r[2] end
    if coroutine.status(co) == "dead" then return true end
    filter = r[2]
    -- next event: queued first, else advance time to the next timer
    while true do
      steps = steps + 1
      if steps > 5e6 then return false, "SIM STUCK" end
      if #queue > 0 then
        ev = table.remove(queue, 1)
      else
        if TICK then TICK() end
        if #queue > 0 then ev = table.remove(queue, 1)
        else
          local bi
          for i, t in ipairs(timers) do if not bi or t.at < timers[bi].at then bi = i end end
          if not bi then return false, "SIM STUCK: nothing scheduled" end
          local t = table.remove(timers, bi)
          if t.at > T then T = t.at end
          if T > tEnd then return false, "SIM TIME UP" end
          ev = table.pack("timer", t.id)
        end
      end
      if filter == nil or filter == ev[1] or ev[1] == "terminate" then break end
    end
  end
  return true
end

DOCKLOG, LOGS2 = {}, {}
local ang = {0, 0, 0, 0, 0, 0}
TRAJS, MOVES, STREAMS, SPS = {}, 0, 0, 0
local streaming = false
local function n180(a) return (a + 180) % 360 - 180 end
function SHIP(t)
  if SCEN == "drone" then
    -- drone-v1 parked by hand where the real one was (2026-12-13): belly connector facing the
    -- arm (west), nose up. DRONE_AT="x,y,z" moves it.
    local x, y, z = -259.4733, 70.5007, 1808.0906
    if DRONE_AT then local a, b, c = tostring(DRONE_AT):match("([-%d.]+),([-%d.]+),([-%d.]+)") x, y, z = tonumber(a), tonumber(b), tonumber(c) end
    return {id = 124, name = "drone", conns = {{key = "belly", x = x, y = y, z = z, dx = -0.9979, dy = 0.0328, dz = -0.0552,
      ux = 0.05, uy = 0.998, uz = 0.03}}, x = x, y = y, z = z, dx = -0.9979, dy = 0.0328, dz = -0.0552, ux = 0.05, uy = 0.998, uz = 0.03,
      yaw = 39.97, pitch = 86.86, roll = 0, hull = {mass = 130, cx = x + 1.5, cy = y, cz = z}}
  end
  if SCEN == "cross" then
    -- nose north, connectors facing west (left) and east (right); starts far north-east,
    -- crosses to the west of the arm: then only the east-facing one faces the arm
    local k = math.min(t / 20, 1)
    local cx, cy, cz = -250 + (-293 + 250) * k, 66.5, 1790 + 14 * k
    return {id = 91, name = "ship", conns = {
      {key = "left",  x = cx - 2.5, y = cy, z = cz, dx = -1, dy = 0, dz = 0, ux = 0, uy = 1, uz = 0},
      {key = "right", x = cx + 2.5, y = cy, z = cz, dx = 1,  dy = 0, dz = 0, ux = 0, uy = 1, uz = 0}}}
  end
  if SCEN == "side" then
    -- nose pointing at the arm from the east, connectors facing north (right) and south (left);
    -- starts out of reach, drifts in and south-west at ~0.4 blocks/s
    local k = math.min(t / 25, 1)
    local cx, cy, cz = -255 + 3 * k, 66.5, 1800.5 + 6 * k
    return {id = 91, name = "ship", conns = {
      {key = "left",  x = cx, y = cy, z = cz + 2.5, dx = 0, dy = 0, dz = 1,  ux = 0, uy = 1, uz = 0},
      {key = "right", x = cx, y = cy, z = cz - 2.5, dx = 0, dy = 0, dz = -1, ux = 0, uy = 1, uz = 0}}}
  end
  if SCEN == "ship" then
    -- airship nose north, hovering east of the arm, drifting; connectors 2.5 blocks out each side
    local cx, cy, cz = -261.5 + 0.5 * math.sin(t / 5), 66.5, 1808.5 + (t > 30 and math.min((t - 30) / 3, 1) * 3 or 0)
    -- hull: a 5 (x) by 3 (y) by 9 (z) block box of mass 2000 centred on the ship
    local m, a, b, c = 2000, 5, 3, 9
    local hull = {mass = m, cx = cx, cy = cy, cz = cz, I = {m * (b*b + c*c) / 12, 0, 0, 0, m * (a*a + c*c) / 12, 0, 0, 0, m * (a*a + b*b) / 12}}
    return {id = 91, name = "ship", shipName = "Test Airship", hull = hull, conns = {
      {key = "left",  x = cx - 2.5, y = cy, z = cz, dx = -1, dy = 0, dz = 0, ux = 0, uy = 1, uz = 0},
      {key = "right", x = cx + 2.5, y = cy, z = cz, dx = 1,  dy = 0, dz = 0, ux = 0, uy = 1, uz = 0}}}
  end
  if SCEN == "circle" then
    local w = 0.6 / 2                 -- 0.6 blocks/s round a 2-block circle
    local S0 = {-262.5, 67.5, 1806.5}
    local a = w * t
    return {id = 65, x = S0[1], y = S0[2] + 2 * math.sin(a), z = S0[3] + 2 * math.cos(a), dx = -1, dy = 0, dz = 0, ux = 0, uy = 1, uz = 0}
  end
  local S0 = {-262.5, 66.5, 1808.5}
  local x, y, z = S0[1], S0[2], S0[3]
  if t > 30 then local k = math.min((t - 30) / 3, 1) y, z = y + 2 * k, z + 3 * k end   -- carried away and back nearby
  if t > 45 then local k = math.min((t - 45) / 4, 1) x = x - 1.5 * k end
  return {id = 65, x = x, y = y, z = z, dx = -1, dy = 0, dz = 0, ux = 0, uy = 1, uz = 0}
end

QUIT_AT = QUIT_AT or 70
SPGAP = 0   -- largest gap between setpoints while streaming (s)
local lastSp
function BROADCAST(m, p)
  if p == "cl6_sync" then
    for j = 1, 6 do deliver({joint = j, angle = ang[j], held = true, clutch = "relay", sign = 1}, "cl6_ready") end
    deliver({joint = 0}, "cl6_ready")
  elseif p == "cl6_dockinfo" then if not EE_DEAD then deliver({side = DOCKSIDE or "left", name = "clarm-tool"}, "cl6_dockinfo_r") end
  elseif p == "cl6_reboot" then EE_DEAD = false
  elseif p == "cl6_dock" and REPORT and m.state == "arm" and m.id == "ee" then
    REPORT_AT = T + (REPORT_DELAY or 3)
    DOCKLOG[#DOCKLOG+1] = string.format("t=%.1f dock arm (ee)", T)
  elseif p == "cl6_dock" then DOCKLOG[#DOCKLOG+1] = string.format("t=%.1f dock %s id=%s conn=%s", T, tostring(m.state), tostring(m.id), tostring(m.conn))
  elseif p == "cl6_stream" then
    if m.on then streaming = true STREAMS = STREAMS + 1 lastSp = T
    elseif streaming then streaming = false for j = 1, 6 do deliver({joint = j, angle = ang[j], why = "ended", max_err = 0}, "cl6_sdone") end end
  elseif p == "cl6_sp" then
    SPS = SPS + 1
    if lastSp and T - lastSp > SPGAP then SPGAP = T - lastSp end
    lastSp = T
    if JLAG then
      -- the real joints trail their setpoints (first order, time constant JLAG s)
      local k = 1 - math.exp(-0.1 / JLAG)
      ACT = ACT or {m.q[1], m.q[2], m.q[3], m.q[4], m.q[5], m.q[6]}
      for j = 1, 6 do ACT[j] = ACT[j] + (m.q[j] - ACT[j]) * k ang[j] = n180(ACT[j]) end
      if SPS % 2 == 0 then for j = 1, 6 do deliver({joint = j, a = n180(ACT[j]), err = m.q[j] - ACT[j], t = os.epoch("utc")}, "cl6_sang") end end
    else
      for j = 1, 6 do ang[j] = n180(m.q[j]) end
      if SPS % 2 == 0 then for j = 1, 6 do deliver({joint = j, a = n180(m.q[j] + 0.05 * math.sin(SPS + j)), err = 0.05, t = os.epoch("utc")}, "cl6_sang") end end
    end
  elseif p == "cl6_traj" then
    TRAJS[#TRAJS+1] = {joint = m.joint, n = #m.q}
    ang[m.joint] = n180(m.q[#m.q])
    if ACT then ACT[m.joint] = m.q[#m.q] end
    deliver({joint = m.joint, angle = ang[m.joint], target = m.q[#m.q], miss = 0, why = "ok", max_err = 0.1, rms = 0.05, track_miss = 0}, "cl6_tdone")
  elseif p == "cl6_stop" then streaming = false
  elseif p == "cl6_arm" then
    MOVES = MOVES + 1
    ang[m.joint] = n180(m.angle)
    if ACT then ACT[m.joint] = m.angle end
    deliver({joint = m.joint, angle = ang[m.joint], target = m.angle, miss = 0, why = "ok"}, "cl6_done")
  end
end
local nextB, quitSent = 0, false
function TICK()
  if REPORT_AT and T >= REPORT_AT then REPORT_AT = nil deliver({joint = 0, docked = true, name = "Test Ship", side = "arm"}, "cl6_docked") end
  if T >= nextB then
    nextB = T + 0.1
    local s = SHIP(T)
    if DUAL and not s.conns then
      -- like the real cube: a V2 message (true centre) AND a V1 one (raw GPS, old offset)
      deliver(s, "cl6_track")
      local v1 = {} for k, v in pairs(s) do v1[k] = v end
      v1.x, v1.y, v1.z = s.x + 0.969 + s.dx, s.y + 1.006 + s.dy, s.z + 0.026 + s.dz
      deliver(v1, "ik6_track")
    else
      deliver(s, (s.conns and "cl6_track") or "ik6_track")
    end
  end
  -- FERRY_GO="yellow@20,blue@60": a rider asking for a station at sim time T
  if FERRY_GO then
    FERRY_Q = FERRY_Q or {}
    if not FERRY_PARSED then FERRY_PARSED = true for d, t in tostring(FERRY_GO):gmatch("(%a+)@([%d.]+)") do FERRY_Q[#FERRY_Q+1] = {d = d, t = tonumber(t)} end end
    if FERRY_Q[1] and T >= FERRY_Q[1].t then local f = table.remove(FERRY_Q, 1) LOGS[#LOGS+1] = string.format("SIM t=%.1f rider asks for %s", T, f.d) deliver({dest = f.d}, "cl6_ferry_go") end
  end
  -- RELEASE_AT=s: the drone station sends "release" over cl6_cmd
  if RELEASE_AT and T >= RELEASE_AT then RELEASE_AT = nil LOGS[#LOGS+1] = string.format("SIM t=%.1f station: release", T) deliver({line = "release", seq = 7}, "cl6_cmd") end
  if T > QUIT_AT and not quitSent then quitSent = true os.queueEvent("key", keys.q) end
end
SNAPS = {}
read = function() SNAPS[#SNAPS+1] = SNAP() local c = table.remove(CMDS, 1) return c or "quit" end
local okR, errR = RUN(function() dofile("clarm.lua") end, (QUIT_AT or 70) + (SIM_EXTRA or 60))
ERR = okR and "none" or tostring(errR)
''')
g = lua.globals()
for i in range(1, len(g.SNAPS) + 1):
    print("+" + "-" * 51 + "+  after command %d" % (i - 1))
    for l in g.SNAPS[i].split(chr(10)): print("|" + l + "|")
print("+" + "-" * 51 + "+")
print("dock msgs:"); [print("  " + g.DOCKLOG[i]) for i in range(1, len(g.DOCKLOG) + 1)]
print("LOG:"); [print("  " + g.LOGS[i]) for i in range(1, len(g.LOGS) + 1)]
for k, v in g.DATAFILES.items():
    rows = "".join(v.values()).split(chr(10))
    print("DATA", k, len(rows), "lines;", rows[1][:160] if len(rows) > 1 else "")
    for r in rows:
        if r.startswith("#"): print("   ", r[:120])
for i in range(1, len(g.APPENDS) + 1): print("APPEND", g.APPENDS[i][:200])
if any(a == "SAVE_PLANS=1" for a in sys.argv):   # keep the plans this run made (e.g. to refresh plans/ for tools/stations.py)
    for k, v in g.FILES.items():
        if str(k).startswith("plans/"):
            with open(str(k), "w", encoding="utf-8", newline="") as f: f.write(v)
            print("saved", k)
print("streams", g.STREAMS, "setpoints", g.SPS, "T %.1f" % g.T, "largest setpoint gap %.2fs" % g.SPGAP)
if False:
    print("DURING A TRACE:")
    for l in g.MID.split(chr(10)): print("|" + l + "|")
print("joint moves:", g.MOVES, " trajectories sent:", len(g.TRAJS))
print("error:", g.ERR)

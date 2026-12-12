-- ccstub.lua: just enough of CC:Tweaked to run the station (and later the drone)
-- offline under lupa: virtual time, events, timers, parallel, term/window, a
-- monitor that can be printed as text, rednet through a hook, an in-memory fs.
--
--   local CC = dofile(SIMDIR .. "ccstub.lua")
--   CC.net = function(to, msg, proto) ... end        -- everything the program sends
--   CC.tick = function(T) ... end                    -- called every 0.05 s of sim time
--   CC.deliver(from, msg, proto)                     -- a rednet message arrives
--   CC.lines = {{t, "command"}, ...}                 -- what read() returns, and when
--   CC.run(function() dofile("station.lua") end, tEnd)
local CC = {T = 0, queue = {}, timers = {}, nextId = 0, lines = {}, files = {}, monitors = {}}

-- ---------------------------------------------------------------- colours
colors = {}
local names = {"white", "orange", "magenta", "lightBlue", "yellow", "lime", "pink", "gray", "lightGray", "cyan",
    "purple", "blue", "brown", "green", "red", "black"}
local HEX = "0123456789abcdef"
for i, n in ipairs(names) do colors[n] = 2 ^ (i - 1) end
colors.toBlit = function(c) local i = math.floor(math.log(c) / math.log(2) + 0.5) return HEX:sub(i + 1, i + 1) end
colours = colors
keys = {q = 16, enter = 28}

-- ---------------------------------------------------------------- time, events
os.clock = function() return CC.T end
-- small on purpose: Lua 5.2 on Windows %d-formats only 32-bit numbers (CC itself is fine)
os.epoch = function() return math.floor(1e9 + CC.T * 1000) end
os.getComputerID = function() return CC.id or 200 end
os.startTimer = function(d)
    CC.nextId = CC.nextId + 1
    CC.timers[#CC.timers + 1] = {id = CC.nextId, at = CC.T + math.max(d or 0, 0.05)}
    return CC.nextId
end
os.cancelTimer = function(id) for i, t in ipairs(CC.timers) do if t.id == id then table.remove(CC.timers, i) return end end end
os.queueEvent = function(...) CC.queue[#CC.queue + 1] = table.pack(...) end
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
parallel.waitForAll = function(...)
    local fns = table.pack(...)
    for i = 1, fns.n do fns[i]() end
end

-- ---------------------------------------------------------------- text surfaces
local function grid(w, h)
    local g = {w = w, h = h, cx = 1, cy = 1, fg = "0", bg = "f", rows = {}}
    local function blank() local r = {} for x = 1, w do r[x] = {" ", "0", "f"} end return r end
    for y = 1, h do g.rows[y] = blank() end
    function g.getSize() return w, h end
    function g.setCursorPos(x, y) g.cx, g.cy = x, y end
    function g.getCursorPos() return g.cx, g.cy end
    function g.setTextColor(c) g.fg = colors.toBlit(c) end
    g.setTextColour = g.setTextColor
    function g.setBackgroundColor(c) g.bg = colors.toBlit(c) end
    g.setBackgroundColour = g.setBackgroundColor
    function g.getTextColor() return 1 end
    function g.getBackgroundColor() return 2 ^ 15 end
    function g.setCursorBlink() end
    function g.isColor() return true end
    g.isColour = g.isColor
    function g.restoreCursor() end
    function g.setVisible() end
    function g.redraw() end
    function g.setTextScale() end
    function g.write(s)
        s = tostring(s)
        local r = g.rows[g.cy]
        for i = 1, #s do
            local x = g.cx + i - 1
            if r and x >= 1 and x <= w then r[x] = {s:sub(i, i), g.fg, g.bg} end
        end
        g.cx = g.cx + #s
    end
    function g.blit(s, f, b)
        local r = g.rows[g.cy]
        for i = 1, #s do
            local x = g.cx + i - 1
            if r and x >= 1 and x <= w then r[x] = {s:sub(i, i), f:sub(i, i), b:sub(i, i)} end
        end
        g.cx = g.cx + #s
    end
    function g.clear() for y = 1, h do g.rows[y] = blank() end end
    function g.clearLine() g.rows[g.cy] = blank() end
    function g.scroll(n)
        for _ = 1, n do table.remove(g.rows, 1) g.rows[h] = blank() end
    end
    -- text dump: subpixel cells show their colour letter (the hex blit code)
    function g.dump(colour)
        local out = {}
        for y = 1, h do
            local t = {}
            for x = 1, w do
                local c = g.rows[y][x]
                local b = c[1]:byte()
                if b and b >= 128 and b < 160 then
                    t[x] = (colour ~= false) and ((c[2] ~= "f" and c[2]) or c[3]) or "#"
                elseif c[1] == " " and c[3] ~= "f" then t[x] = "_"
                else t[x] = c[1] end
            end
            out[y] = table.concat(t)
        end
        return table.concat(out, "\n")
    end
    function g.text()
        local out = {}
        for y = 1, h do local t = {} for x = 1, w do t[x] = g.rows[y][x][1] end out[y] = table.concat(t):gsub("%s+$", "") end
        return out
    end
    return g
end
CC.grid = grid

CC.screen = grid(51, 19)
local current = CC.screen
term = {current = function() return current end, redirect = function(t) local o = current current = t return o end,
    native = function() return CC.screen end}
setmetatable(term, {__index = function(_, k) return function(...) return current[k](...) end end})
window = {create = function(parent, x, y, w, h)
    local g = grid(w, h)
    CC.windows = CC.windows or {}
    CC.windows[#CC.windows + 1] = g
    return g
end}
print = function(...)
    local t = {}
    for i = 1, select("#", ...) do t[#t + 1] = tostring(select(i, ...)) end
    CC.out = CC.out or {}
    CC.out[#CC.out + 1] = table.concat(t, " ")
end
printError = print
write = function(s) print(s) end

-- read(): the next scripted line once its time comes
read = function()
    while true do
        local l = CC.lines[1]
        if l and CC.T >= l[1] then
            table.remove(CC.lines, 1)
            CC.typed = CC.typed or {}
            CC.typed[#CC.typed + 1] = l[2]
            return l[2]
        end
        sleep(0.1)
    end
end

-- ---------------------------------------------------------------- peripherals
CC.periph = {}   -- name -> {type, object}
peripheral = {
    find = function(ty, filter)
        for name, p in pairs(CC.periph) do
            if p.type == ty and (not filter or filter(name, p.obj)) then return p.obj end
        end
    end,
    getName = function(obj) for name, p in pairs(CC.periph) do if p.obj == obj then return name end end end,
    wrap = function(name) return CC.periph[name] and CC.periph[name].obj end,
    isPresent = function(name) return CC.periph[name] ~= nil end,
    getType = function(name) return CC.periph[name] and CC.periph[name].type end,
    getNames = function() local t = {} for k in pairs(CC.periph) do t[#t + 1] = k end return t end,
}
function CC.addModem() CC.periph.top = {type = "modem", obj = {isWireless = function() return true end}} end
function CC.addMonitor(w, h)
    local m = grid(w or 100, h or 52)
    CC.periph.right = {type = "monitor", obj = m}
    CC.monitor = m
    return m
end

rednet = {
    open = function() end, isOpen = function() return true end, close = function() end,
    send = function(id, m, p) if CC.net then CC.net(id, m, p) end return true end,
    broadcast = function(m, p) if CC.net then CC.net(nil, m, p) end end,
    receive = function(proto, timeout)
        local tid = timeout and os.startTimer(timeout)
        while true do
            local e, a, b, c = os.pullEvent()
            if e == "rednet_message" and (not proto or c == proto) then return a, b, c end
            if e == "timer" and a == tid then return nil end
        end
    end,
}
-- messages are copied the way rednet copies them (no shared tables)
local function deep(v)
    if type(v) ~= "table" then return v end
    local t = {}
    for k, x in pairs(v) do t[k] = deep(x) end
    return t
end
function CC.deliver(from, m, proto) os.queueEvent("rednet_message", from, deep(m), proto) end

-- ---------------------------------------------------------------- textutils
textutils = {}
local function ser(v, out)
    local t = type(v)
    if t == "table" then
        out[#out + 1] = "{"
        local n = #v
        for i = 1, n do ser(v[i], out) out[#out + 1] = "," end
        for k, x in pairs(v) do
            if not (type(k) == "number" and k >= 1 and k <= n and k == math.floor(k)) then
                if type(k) == "string" and k:match("^[%a_][%w_]*$") then out[#out + 1] = k .. "="
                else out[#out + 1] = "[" ser(k, out) out[#out + 1] = "]=" end
                ser(x, out) out[#out + 1] = ","
            end
        end
        out[#out + 1] = "}"
    elseif t == "string" then out[#out + 1] = string.format("%q", v):gsub("\\\n", "\\n")
    elseif t == "number" then out[#out + 1] = (v == math.floor(v) and math.abs(v) < 1e15) and string.format("%d", v) or string.format("%.17g", v)
    else out[#out + 1] = tostring(v) end
end
textutils.serialize = function(v) local o = {} ser(v, o) return table.concat(o) end
textutils.serialise = textutils.serialize
textutils.unserialize = function(s) local f = load("return " .. s, "u", "t", {}) if not f then return nil end local ok, v = pcall(f) return ok and v or nil end
textutils.unserialise = textutils.unserialize

-- ---------------------------------------------------------------- fs (in memory)
local F = CC.files
local function norm(p) return (p:gsub("^/+", "")) end
fs = {
    exists = function(p) p = norm(p) if F[p] then return true end for k in pairs(F) do if k:sub(1, #p + 1) == p .. "/" then return true end end return false end,
    getSize = function(p) return #(F[norm(p)] or "") end,
    delete = function(p) F[norm(p)] = nil end,
    move = function(a, b) F[norm(b)] = F[norm(a)] F[norm(a)] = nil end,
    makeDir = function() end,
    combine = function(a, b) if a == "" then return b end return a .. "/" .. b end,
    getFreeSpace = function() return 5e6 end,
    list = function(d)
        d = norm(d)
        local t = {}
        for k in pairs(F) do if k:sub(1, #d + 1) == d .. "/" then t[#t + 1] = k:sub(#d + 2) end end
        table.sort(t)
        return t
    end,
    open = function(p, mode)
        p = norm(p)
        if mode == "r" then
            local s = F[p]
            if not s then return nil end
            local pos = 1
            return {readAll = function() local r = s:sub(pos) pos = #s + 1 return r end,
                readLine = function()
                    if pos > #s then return nil end
                    local e = s:find("\n", pos, true)
                    local l = s:sub(pos, (e or #s + 1) - 1)
                    pos = (e or #s) + 1
                    return l
                end, close = function() end}
        end
        if mode == "w" then F[p] = "" end
        F[p] = F[p] or ""
        return {write = function(x) F[p] = F[p] .. tostring(x) end, writeLine = function(x) F[p] = F[p] .. tostring(x) .. "\n" end,
            flush = function() end, close = function() end}
    end,
}

-- ---------------------------------------------------------------- the pump
CC.DT = 0.05
function CC.run(main, tEnd)
    local co = coroutine.create(main)
    local filter
    local nextTick = 0
    local function resume(...)
        local r = table.pack(coroutine.resume(co, ...))
        if not r[1] then return false, r[2] end
        filter = r[2]
        return true
    end
    local ok, err = resume()
    if not ok then return false, err end
    while coroutine.status(co) ~= "dead" do
        if #CC.queue > 0 then
            local ev = table.remove(CC.queue, 1)
            if filter == nil or filter == ev[1] or ev[1] == "terminate" then
                ok, err = resume(table.unpack(ev, 1, ev.n))
                if not ok then return false, err end
            end
        else
            -- advance time to the next timer or tick
            local due
            for _, t in ipairs(CC.timers) do if not due or t.at < due then due = t.at end end
            local nt = math.min(due or 1e9, nextTick)
            if nt > CC.T then CC.T = nt end
            if CC.T >= nextTick then
                nextTick = CC.T + CC.DT
                if CC.tick then CC.tick(CC.T) end
            end
            local i = 1
            while i <= #CC.timers do
                local t = CC.timers[i]
                if t.at <= CC.T + 1e-9 then table.remove(CC.timers, i) os.queueEvent("timer", t.id) else i = i + 1 end
            end
            if CC.T > tEnd then return false, "SIM TIME UP" end
        end
    end
    return true
end

return CC

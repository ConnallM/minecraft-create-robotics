-- ui: the master terminal's screen (computer 89, an advanced computer).
--
--   row 1      title bar: arm name, master power, joints online, EE
--   row 2      what it's doing right now
--   row 3      progress bar: time for motions (12.3s / 47.4s) or steps (3/8)
--   rows 4..   short results and errors for the current command (cleared at
--              each new command), or the help screen
--   last row   the prompt
--
-- Everything else (per-joint move chatter etc.) goes only to log.txt, unless
-- `verbose on`. Every draw targets its own window and puts the cursor back on
-- the prompt, so background updates never overwrite what you're typing.
local M = {}
M.verbose = false

local native, W, H, head, body, input
local lines = {}                       -- message pane: {text, colour}
local mode, helpPage = "msgs", nil
local st = {power = false, joints = 0, ee = false, task = "starting...", taskCol = colors.lightGray,
            bar = nil, frac = 0, t0 = 0, dur = 0, stepTxt = ""}

local function fmtT(s)
    if s >= 60 then return string.format("%d:%02d", math.floor(s / 60), math.floor(s % 60)) end
    return string.format("%.1fs", s)
end

local function restore() if input then input.restoreCursor() end end

local function wrap(text, width)
    local out = {}
    for para in (text .. "\n"):gmatch("(.-)\n") do
        if para == "" then out[#out + 1] = "" end
        while #para > 0 do
            if #para <= width then out[#out + 1] = para break end
            local cut = para:sub(1, width):match("^.*() ") or width + 1
            if cut <= 1 then cut = width + 1 end
            out[#out + 1] = para:sub(1, cut - 1)
            para = para:sub(cut):gsub("^ +", "")
        end
    end
    return out
end

function M.init()
    native = term.current()
    W, H = native.getSize()
    native.setBackgroundColor(colors.black)
    native.clear()
    head = window.create(native, 1, 1, W, 3)
    body = window.create(native, 1, 4, W, H - 4)
    input = window.create(native, 1, H, W, 1)
    input.setBackgroundColor(colors.black)
    input.clear()
    M.drawHead()
    M.drawBody()
    return input
end

local function line(win, y, bg)
    win.setCursorPos(1, y)
    win.setBackgroundColor(bg)
    win.clearLine()
end

function M.drawHead()
    if not head then return end
    line(head, 1, colors.blue)
    head.setCursorPos(2, 1)
    head.setTextColor(colors.white)
    head.write("6DOF V2")
    local pw = st.power and "POWER ON" or "power off"
    local rest = string.format("  J %d/6  EE %s ", st.joints, st.ee and "ok" or "--")
    head.setCursorPos(W - #pw - #rest + 1, 1)
    head.setTextColor(st.power and colors.lime or colors.orange)
    head.write(pw)
    head.setTextColor(st.joints == 6 and colors.white or colors.red)
    head.write(rest)

    line(head, 2, colors.gray)
    head.setCursorPos(2, 2)
    head.setTextColor(st.taskCol)
    head.write(st.task:sub(1, W - 2))

    line(head, 3, colors.black)
    if st.bar then
        local frac, txt
        if st.bar == "time" then
            local el = (os.epoch("utc") - st.t0) / 1000
            frac = math.max(0, math.min(1, el / math.max(0.01, st.dur)))
            txt = fmtT(math.max(0, el)) .. " / " .. fmtT(st.dur)
        else
            frac, txt = st.frac, st.stepTxt
        end
        local bw = math.max(4, W - #txt - 3)
        local n = math.floor(bw * frac + 0.5)
        head.setCursorPos(2, 3)
        head.setBackgroundColor(colors.lime)
        head.write(string.rep(" ", n))
        head.setBackgroundColor(colors.gray)
        head.write(string.rep(" ", bw - n))
        head.setBackgroundColor(colors.black)
        head.setTextColor(colors.white)
        head.write(" " .. txt)
    end
    restore()
end

function M.drawBody()
    if not body then return end
    body.setBackgroundColor(colors.black)
    body.clear()
    local bh = H - 4
    if mode == "help" and helpPage then
        for i, l in ipairs(helpPage) do
            if i > bh then break end
            body.setCursorPos(1, i)
            body.setTextColor(l[2] or colors.white)
            if l[3] then                                  -- command + description in a second column
                local name = l[1] .. string.rep(" ", math.max(1, 22 - #l[1]))
                body.write(name:sub(1, W))
                body.setTextColor(colors.lightGray)
                body.write(l[3]:sub(1, math.max(0, W - #name)))
            else
                body.write(l[1]:sub(1, W))
            end
        end
    else
        local flat = {}
        for _, l in ipairs(lines) do
            for _, s in ipairs(wrap(l[1], W - 1)) do flat[#flat + 1] = {s, l[2]} end
        end
        local first = math.max(1, #flat - bh + 1)
        for i = first, #flat do
            body.setCursorPos(1, i - first + 1)
            body.setTextColor(flat[i][2])
            body.write(flat[i][1])
        end
    end
    restore()
end

-- ---- messages ----
function M.say(text, col)
    lines[#lines + 1] = {tostring(text), col or colors.white}
    while #lines > 60 do table.remove(lines, 1) end
    if mode == "help" then mode = "msgs" end
    M.drawBody()
end
function M.good(text) M.say(text, colors.lime) end
function M.warn(text) M.say(text, colors.orange) end
function M.err(text) M.say("! " .. tostring(text), colors.red) end
function M.dim(text) M.say(text, colors.lightGray) end
function M.clear()
    lines, mode = {}, "msgs"
    M.drawBody()
end
function M.help(page)
    mode, helpPage = "help", page
    M.drawBody()
end

-- ---- status / progress ----
function M.task(text, col)
    st.task, st.taskCol = tostring(text), col or colors.yellow
    M.drawHead()
end
function M.idle(text)
    st.task, st.taskCol, st.bar = text or "ready - type help", colors.lightGray, nil
    M.drawHead()
end
function M.steps(i, n)
    st.bar, st.frac, st.stepTxt = "steps", (n > 0) and i / n or 0, string.format("%d/%d", i, n)
    M.drawHead()
end
function M.timed(dur)
    st.bar, st.t0, st.dur = "time", os.epoch("utc"), dur
    M.drawHead()
end
function M.noBar()
    st.bar = nil
    M.drawHead()
end
function M.setPower(on)
    if st.power ~= on then st.power = on M.drawHead() end
end
function M.setOnline(n, ee)
    if st.joints ~= n or st.ee ~= ee then st.joints, st.ee = n, ee M.drawHead() end
end

-- keeps a running timer bar moving
function M.ticker()
    while true do
        sleep(0.25)
        if st.bar == "time" then M.drawHead() end
    end
end

-- restore the plain terminal on exit
function M.shutdown()
    if native then
        term.redirect(native)
        native.setBackgroundColor(colors.black)
        native.setTextColor(colors.white)
        native.clear()
        native.setCursorPos(1, 1)
    end
end

return M

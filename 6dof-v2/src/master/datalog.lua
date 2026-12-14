-- datalog: data files (CSV) for collecting docking / dynamics data.
-- Same file on the master (89), the end effector (90) and the docking beacons
-- (65 cube, 91 ship). Files go in data/, named <epoch ms>_<tag>.csv, so they
-- sort oldest first. CC computers have limited disk (computer_space_limit,
-- 1 MB by default, 10 MB here): before and while writing, the oldest timestamped
-- data files are deleted to keep keepFree() bytes free - 30% of the disk, so code
-- updates, configs and the event log always fit (at 100 kB free the drone filled
-- its 10 MB with flight logs and could no longer save) - and a file stops growing
-- (rather than fill the disk) if that isn't enough. Running files without a
-- timestamp (docks.csv, shipdyn.csv) are never deleted.
local M = {}
M.DIR = "data"
M.KEEP_FREE = 100 * 1024                -- bytes: the least kept free
M.KEEP_FRAC = 0.3                       -- and this share of the disk
M.FLUSH_EVERY = 20                      -- lines
M.MAX_FILE = 2 * 1024 * 1024            -- bytes: one file stops growing here (never fills the disk)

local function free() local ok, f = pcall(fs.getFreeSpace, "/") return ok and f or 0 end
function M.keepFree()
    local ok, cap = pcall(fs.getCapacity, "/")
    return math.max(M.KEEP_FREE, (ok and tonumber(cap) or 0) * M.KEEP_FRAC)
end

-- delete the oldest data files (never `keep`) until there's room; false if it can't
function M.prune(keep)
    local want = M.keepFree()
    if not fs.exists(M.DIR) then return free() >= want end
    while free() < want do
        local files = fs.list(M.DIR)
        table.sort(files)
        local victim
        for _, f in ipairs(files) do
            if f:match("^%d+_") and fs.combine(M.DIR, f) ~= keep then victim = f break end
        end
        if not victim then return false end
        fs.delete(fs.combine(M.DIR, victim))
    end
    return true
end

-- Open a new data file. header: list of column names. Returns a writer:
--   w.row(v1, v2, ...)   numbers written compactly, nil as empty, booleans as 1/0
--   w.note(text)         a "# ..." comment line (events)
--   w.close()
function M.open(tag, header)
    pcall(fs.makeDir, M.DIR)
    M.prune()
    local path = fs.combine(M.DIR, string.format("%013d_%s.csv", os.epoch("utc"), tag))
    local h = fs.open(path, "w")
    local w = {path = path, lines = 0, full = false}
    if not h then w.full = true end
    local function put(line)
        if w.full or not h then return end
        h.writeLine(line)
        w.lines = w.lines + 1
        w.bytes = (w.bytes or 0) + #line + 1
        if w.bytes > M.MAX_FILE then
            h.writeLine("# file size cap - stopped")
            h.close() h = nil w.full = true
            return
        end
        if w.lines % M.FLUSH_EVERY == 0 then
            h.flush()
            if free() < M.keepFree() / 2 and not M.prune(path) then
                h.writeLine("# disk full - stopped")
                h.close() h = nil w.full = true
            end
        end
    end
    put(table.concat(header, ","))
    function w.row(...)
        local n = select("#", ...)
        local out = {}
        for i = 1, n do
            local v = select(i, ...)
            if v == nil then out[i] = ""
            elseif v == true then out[i] = "1"
            elseif v == false then out[i] = "0"
            elseif type(v) == "number" then
                if v == math.floor(v) and math.abs(v) < 1e15 then out[i] = string.format("%d", v)
                else out[i] = string.format("%.4f", v):gsub("0+$", ""):gsub("%.$", "") end
            else out[i] = tostring(v):gsub(",", ";") end
        end
        put(table.concat(out, ","))
    end
    function w.note(text) put("# " .. string.format("%d ", os.epoch("utc")) .. tostring(text)) end
    function w.close() if h then h.flush() h.close() h = nil end end
    return w
end

-- append one line to a small running file (e.g. per-dock summaries)
function M.append(name, header, ...)
    pcall(fs.makeDir, M.DIR)
    local path = fs.combine(M.DIR, name)
    local new = not fs.exists(path)
    local h = fs.open(path, "a")
    if not h then return end
    if new then h.writeLine(table.concat(header, ",")) end
    local out = {}
    for i = 1, select("#", ...) do
        local v = select(i, ...)
        out[i] = v == nil and "" or (type(v) == "number" and string.format("%.4f", v):gsub("0+$", ""):gsub("%.$", "") or tostring(v):gsub(",", ";"))
    end
    h.writeLine(table.concat(out, ","))
    h.close()
end

return M

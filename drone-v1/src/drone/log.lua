-- log.lua: the drone's logs.
--   drone.log        events, one line each: "<epoch ms> D <EVENT> <details>" (same style as
--                    the arm's clarm.log, so tools/mergelogs.py can interleave them).
--                    Rotated to drone.log.1 at 200 kB.
--   data/*_flight.csv  one row per control tick while flying (datalog.lua from 6dof-v2)
--   data/*_sysid.csv   learning trace, data/*_bench.csv bench tests
-- Events also go to the station (link.event) when a sender is set.
local G = {}
G.FILE = "drone.log"
G.MAX = 200 * 1024
G.WHO = "D"               -- "S" on the station
G.echo = nil              -- function(line) to show events on screen
G.send = nil              -- function(kind, text) to forward events
G.quiet = {}              -- event kinds not forwarded (too chatty)

local datalog = nil
do
    local ok, d = pcall(require, "datalog")
    if ok then datalog = d end
end

local h, size = nil, 0
local function open()
    if h then return end
    if fs.exists(G.FILE) and fs.getSize(G.FILE) > G.MAX then
        pcall(fs.delete, G.FILE .. ".1")
        pcall(fs.move, G.FILE, G.FILE .. ".1")
    end
    size = fs.exists(G.FILE) and fs.getSize(G.FILE) or 0
    h = fs.open(G.FILE, "a")
end

local pendingFlush = 0
-- G.ev("ARM", "rpm=%d", 40)
function G.ev(kind, fmt, ...)
    local text = (fmt and select("#", ...) > 0) and string.format(fmt, ...) or (fmt or "")
    local line = string.format("%d %s %s %s", os.epoch("utc"), G.WHO, kind, text)
    open()
    if h then
        h.writeLine(line)
        size = size + #line + 1
        pendingFlush = pendingFlush + 1
        if pendingFlush >= 10 or kind == "FATAL" or kind == "KILL" then h.flush() pendingFlush = 0 end
        if size > G.MAX then h.close() h = nil end
    end
    if G.echo then G.echo(kind, text) end
    if G.send and not G.quiet[kind] then pcall(G.send, kind, text) end
    return line
end

function G.flush() if h then h.flush() pendingFlush = 0 end end
function G.close() if h then h.close() h = nil end end

-- CSV writers (fall back to nothing when datalog.lua is missing)
function G.csv(tag, header)
    if not datalog then return {row = function() end, note = function() end, close = function() end, path = "-"} end
    return datalog.open(tag, header)
end

G.FLIGHT_HEADER = {"t_ms", "mode", "x", "y", "z", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz",
    "speed", "pitch", "heading", "belly", "pressure",
    "vcx", "vcy", "vcz", "ax", "ay", "az", "xdx", "xdy", "xdz", "att_err", "wc", "Treq",
    "T1", "T2", "rpm1", "rpm2", "rot1", "rot2", "ay1", "az1", "ay2", "az2", "el1", "el2", "el1_meas", "el2_meas",
    "tilt1_meas", "tilt2_meas", "thrust1_meas", "thrust2_meas", "kT", "kA", "cT", "cA",
    "s_fl", "s_fn", "s_fr", "s_dn", "conn", "tick_ms", "late"}

return G

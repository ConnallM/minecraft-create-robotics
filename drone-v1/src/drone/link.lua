-- link.lua: the drone's radio.
--
-- Arm (6dof-v2 cdock, unchanged protocol - the drone looks like a docking beacon):
--   sends    cl6_track  {id, name = "drone", conns = {{key = "belly", x,y,z = connector
--                        centre, dx,dy,dz = outward (belly), ux,uy,uz = nose (roll ref)}},
--                        ts, yaw, pitch, roll, hull = {mass, cx, cy, cz}}  every tick
--   hears    cl6_dock   {state = "arm"|"disarm", id, conn}  -> powers the belly connector
--   sends    cl6_docked {id, docked = true, name, side = "drone", conn = "belly"} on latch
-- Station:
--   hears    dr_cmd     {cmd = "...", seq, ...}            -> queued for the main loop
--   sends    dr_ack     {seq, ok, msg}
--   sends    dr_tele    telemetry (5 Hz)
--   sends    dr_plan    {path = {{x,y,z}...}, goal, mode} when the plan changes
--   sends    dr_obs     {pts = {{x,y,z}...}} new obstacle hits (1 Hz, batched)
--   sends    dr_event   {kind, text, t}
local V = require("vec")
local K = {}

K.P = "cl6_"
K.ID = os.getComputerID()
K.modem = nil
K.inbox = {}               -- {proto, msg, from}
K.station = nil            -- station computer id once heard
K.lastStation = -1e9
K.armState = nil           -- last cl6_dock state for us
K.dockedSent = false

function K.open()
    local m = peripheral.find("modem", function(_, p) return p.isWireless and p.isWireless() end)
    if not m then return false end
    K.modem = peripheral.getName(m)
    if not rednet.isOpen(K.modem) then rednet.open(K.modem) end
    return true
end

-- background receiver (run in parallel with the main loop)
local WANT = {cl6_dock = true, dr_cmd = true, cl6_status = true, dr_restart = true}
function K.listen()
    while true do
        local id, msg, proto = rednet.receive()
        if WANT[proto] then
            if proto == "dr_cmd" then K.station, K.lastStation = id, os.clock() end
            if #K.inbox < 64 then K.inbox[#K.inbox + 1] = {proto = proto, msg = msg, from = id} end
        end
    end
end

function K.poll()
    local q = K.inbox
    K.inbox = {}
    return q
end

local function send(msg, proto)
    if not K.modem then return end
    pcall(rednet.broadcast, msg, proto)
end
K.send = send

-- the beacon message: s = est state, conn = {pos world, dir world}, hull = {mass, com world}
-- shape = {o = model origin (world), boxes = model.hull or nil}: the arm checks the held
-- ship against itself and the ground with it (boxes in the model frame, turned by q)
function K.track(s, connPos, connDir, nose, mass, shape)
    if not (s and connPos) then return end
    local yaw = (math.deg(math.atan2(s.x[1], -s.x[3])) + 360) % 360
    local m = {id = K.ID, name = "drone", ts = os.epoch("utc"),
        conns = {{key = "belly", x = connPos[1], y = connPos[2], z = connPos[3],
                  dx = connDir[1], dy = connDir[2], dz = connDir[3], ux = nose[1], uy = nose[2], uz = nose[3]}},
        yaw = yaw, pitch = s.pitch, roll = 0,
        qw = s.q[1], qx = s.q[2], qy = s.q[3], qz = s.q[4],
        vx = s.v[1], vy = s.v[2], vz = s.v[3],
        hull = {mass = mass, cx = s.p[1], cy = s.p[2], cz = s.p[3],
                o = shape and shape.o, boxes = shape and shape.boxes}}
    for k, v in pairs(m.conns[1]) do if k ~= "key" then m[k] = v end end   -- single-connector fields too
    send(m, K.P .. "track")
end

function K.docked(name)
    send({id = K.ID, docked = true, name = name, side = "drone", conn = "belly"}, K.P .. "docked")
end

function K.ack(seq, ok, msg) send({seq = seq, ok = ok, msg = msg, id = K.ID}, "dr_ack") end
function K.tele(t) t.id = K.ID t.ts = os.epoch("utc") send(t, "dr_tele") end
function K.plan(p) p.id = K.ID send(p, "dr_plan") end
function K.obs(pts) if #pts > 0 then send({id = K.ID, pts = pts}, "dr_obs") end end
function K.event(kind, text) send({id = K.ID, kind = kind, text = text, t = os.epoch("utc")}, "dr_event") end

-- link health: seconds since the station was last heard (nil = never)
function K.stationAge()
    if K.lastStation < -1e8 then return nil end
    return os.clock() - K.lastStation
end
function K.heard() K.lastStation = os.clock() end

return K

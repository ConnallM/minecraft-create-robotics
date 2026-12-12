-- aerotab.lua: aerodynamic force/torque table of the model (body frame) for a few airflow cases
local V = require("vec")
local A = require("aero")
local model = dofile(SRCDIR .. "model.lua")
if os.getenv("COMY") then model.com[2] = tonumber(os.getenv("COMY")) end
A.build(model, model.com, model.mass, model.inertia)
local EZ = {90, -90}
local function row(name, vb, el)
    local F, T = A.aeroWrench(vb, {0, 0, 0}, 1.5, el or {0, 0}, EZ)
    print(string.format("%-26s v=%-16s F=%-22s Tq=%s", name, V.fmt(vb, 1), V.fmt(F, 0), V.fmt(T, 0)))
end
print("pitch authority from gyro tilt at hover thrust ~ 2*360*sin(11)*1.85 =", 2 * 360 * math.sin(math.rad(11)) * 1.85)
for _, sp in ipairs({2, 5, 10}) do
    row("hover belly-first " .. sp, {0, -sp, 0})
    row("hover back-first " .. sp, {0, sp, 0})
    row("hover sideways " .. sp, {0, 0, sp})
    row("hover climb " .. sp, {sp, 0, 0})
end
for _, aoa in ipairs({0, 5, 10, 20}) do
    local r = math.rad(aoa)
    row("cruise 22 aoa " .. aoa, {22 * math.cos(r), -22 * math.sin(r), 0})
end
for _, d in ipairs({-20, -10, 10, 20}) do
    row("cruise 22 el both " .. d, {22, 0, 0}, {d, d})
    row("cruise 22 el diff " .. d, {22, 0, 0}, {d, -d})
end

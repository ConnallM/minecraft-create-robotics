-- Clutch-arm master: master power clutch OFF (powered) from the moment the
-- computer boots. Only clarm's "power on" releases it.
for _, s in ipairs(redstone.getSides()) do
    redstone.setOutput(s, true)   -- every side, peripheral or not: powered clutch = no stress
end
for _, n in ipairs(peripheral.getNames()) do
    if peripheral.getType(n) == "redstone_relay" then
        local r = peripheral.wrap(n)
        for _, s in ipairs(redstone.getSides()) do r.setOutput(s, true) end
    end
end

-- Reload the whole arm so every joint (83-88) and the EE (90) runs the code
-- currently on disk. Safe: master power was cut above, before this broadcast,
-- and each joint holds its own clutch the moment it boots.
local modem = peripheral.find("modem", function(_, m) return m.isWireless() end)
if modem then
    rednet.open(peripheral.getName(modem))
    rednet.broadcast({}, "cl6_reboot")
    pcall(function()
        local h = fs.open("log.txt", "a")
        h.writeLine(string.format("%d M BOOT master power off, cl6_reboot sent to joints + EE", os.epoch("utc")))
        h.close()
    end)
    print("Master power is OFF. Reboot sent to all joints + EE.")
else
    print("Master power is OFF. No ender modem - could not reboot the joints!")
end
print("Run: clarm")

-- `restart` sent over the remote file: start clarm again by itself
if fs.exists("autoclarm") then
    fs.delete("autoclarm")
    shell.run("clarm")
end

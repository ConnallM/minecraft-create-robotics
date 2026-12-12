-- startup.lua (drone flight computer): run the flight program; a crash leaves the props off.
local ok, err = pcall(shell.run, "drone")
if not ok then print("drone crashed: " .. tostring(err)) end

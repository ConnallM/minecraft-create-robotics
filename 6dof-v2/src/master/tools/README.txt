Regenerate armmodel.lua after rebuilding the arm (run on the PC, not in game):
  1. Save the disassembled arm as schematics/clarm.nbt (all joints at 0).
  2. py -I tools/armmodel.py <path to clarm.nbt> armmodel.lua
The GPS fit uses the three demo poses hard-coded in armmodel.py - update them
with fresh "where" readings if the arm changes.

Demo markers (points / trace / dance):
  markers.lua is the single source of truth for the marker blocks. After editing it:
  1. py -I tools/markers.py markers.lua "<world>/datapacks/clarmpoints"   (needs: pip install lupa)
  2. /reload in game, then /function clarm:clear and /function clarm:points / clarm:shapes
  3. `replan` in clarm (saved plans in plans/ were made for the old markers)
worldobs.lua lists the builds next to the arm (from the region file, 2026-11-30);
the collision check keeps the arm out of them. Regenerate it if you build nearby.

Ferry stations:
  py -I tools/stations.py      picks the coloured platforms and checks every trip between
  them (station poses all on one arm configuration, as the ferry plans them); writes
  M.stations into markers.lua. Then run markers.py, /reload, /function clarm:platforms,
  and `replan` in clarm.

Testing without the game:
  py -I tools/sim/docksim.py . "<command>" [SCEN=ship|circle] [QUIT_AT=s] [FERRY_GO=yellow@100,blue@160] [SAVE_PLANS=1]
      runs clarm with simulated joints and docking beacons.
  py -I tools/checkall.py      runs every program in the simulator, PASS/FAIL each.
      Run it after any change to the arm model, the markers or the code.

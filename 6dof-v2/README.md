# 6DOF V2: closed-loop clutch arm

A six-axis robot arm about 33 blocks tall. Every joint fits in a 3×3×3
module. Instead of V1's commanded-angle gearshifts, each joint is driven by a
**rotation speed controller (RSC) and a clutch**, and runs a **closed loop on
the swivel bearing's own angle reading**. It turns until the bearing reports
the target, then lets go. Each joint is geared **1:4**, so the slowest speed
(1 RSC RPM) moves the joint only 0.075° per tick.

Joint order, base to tip: **yaw, pitch, pitch, roll, pitch, roll**. With
every bearing at 0 the arm points straight up.

This is the **long arm**: the J2–J3 link is 4 blocks longer and the tool 3
blocks longer than in the first compact build. The extra length lets the arm
fold flat for its **rest pose**, which is also its home: J3, J4 and J5 at
180°, with J5's module tucked a block above J2's.

Besides the demos below, it can **dock with and tow airships** and **ferry a
player** between coloured platforms.

## Measured performance

Measured in game on the reference build:

| Test | Result |
|---|---|
| Single-joint landing (`demo`, 108 moves) | worst 0.075–0.10° per joint, no faults |
| Returning to the same pose (GPS on the end effector) | 0.000–0.036 blocks |
| End effector vs the arm model (GPS) | 0.03–0.06 blocks |
| 20° step on each joint (`ring`) | no oscillation: overshoot ≤ 0.034° |
| 16-block circle / square traces (continuous motion) | tip within 0.06–0.09 blocks RMS of the path |
| `points`: 8 random targets from ground level to 16 up | 8/8 touched, end-effector cube kept square to the world grid |

The table was measured on the compact build. After lengthening the arm, the
dynamics were measured again with `ring`: a 20° step on every joint still
overshoots by at most 0.019°, with no oscillation, so the motion settings
didn't need to change. The model matches the end effector's GPS to 0.05
blocks, both upright and folded.

For comparison, V1 lands each joint to about 1° and repeats a pose to about
0.3 blocks.

## How a joint works

- **RSC:** sets the speed and direction (whole RPM only, which Create
  enforces). 0 is allowed and holds the joint still.
- **Clutch:** fed by a **redstone relay**. Powered means disconnected: the
  joint is held and gets no drive.
- **Swivel bearing:** its float angle (`getTargetAngle`) is the feedback.
- **Two adjustable chain gearshifts** after the RSC, each powered by a
  **redstone block**, give 1:2 × 1:2 = 1:4.
- **Point-to-point moves:** a smooth speed ramp up, a cruise, a ramp down
  (1 s each, about 1.5× the arm's natural wobble period), and a creep at
  1 RPM for the last 0.25°. The clutch is cut just before the target, then
  up to two correction nudges. Every joint picks its cruise speed so all
  six arrive together.
- **Trajectories** (traces, dance): the master sends each joint a list of
  angles every 0.1 s with a shared start time. The joint keeps its clutch
  engaged and updates the RSC every tick. The new speed is the planned speed
  a little ahead (the RSC responds about 0.15 s late), plus a correction
  proportional to the tracking error.
- **Wired modems:** each joint computer sees its RSC, bearing and relay
  through them.

Computers (IDs used in the code): joints J1–J6 = **83–88**, master terminal =
**89**, end effector (EE, carries a GPS-reading computer) = **90**. Every
computer has an ender modem. The master has its own relay and clutch as the
arm's master power switch.

Protocols are all prefixed `cl6_`, so this arm can share a world (and a
rednet network) with V1 without either hearing the other.

## Safety

- At boot every relay and computer side is powered, so every clutch is held.
  Nothing moves until the master turns power on.
- Master power stays off until all six joints report their clutch held. A
  joint that can't find its relay reports "not held", which blocks power.
- If a joint moves while it should be held (a clutch not getting redstone),
  or loses its bearing, or stalls, or falls more than 4° behind a
  trajectory, master power is cut at once.
- Every pose and path is checked against a voxel model of the arm (built from
  the schematic): self-collision, the ground, the demo markers and the
  nearby builds.
- `assemble` gives each bearing its first turn with a 0.1 s power pulse, from
  the tip down. Other joints are put in "quiet" mode meanwhile (RSC at 0,
  clutch relay off), so one joint's relay can't hold another's clutch through
  a shared block before assembly.

## Files

| Folder | Goes on | Contents |
|---|---|---|
| `src/joint/` | computers 83–88 (same files on each) | `joint.lua` (the servo), `startup.lua`, `profile.lua` (shared motion profile and gearing), `tele.lua` (body physics telemetry) |
| `src/master/` | computer 89 | `clarm.lua` (the terminal: type `clarm`; rest pose), `cdemo.lua` (points / traces / rides / ferry / dance), `cdock.lua` (docking), `ctow.lua` (towing), `ik.lua`, `armkin.lua` (FK + collision), `armmodel.lua` (voxel model), `markers.lua` (markers + ferry stations), `worldobs.lua`, `dyn.lua` (dynamics + ring tests), `ui.lua` (screen), `datalog.lua`, `profile.lua`, `startup.lua` |
| `src/master/tools/` | your PC | model, layout, station and datapack generators, and a simulator that runs the real programs (see below) |
| `src/ee/` | computer 90 | `startup.lua` (GPS fixes for `where`, docking connector), `tele.lua`, `datalog.lua` |
| `src/beacon-cube/` | computer 65, on the test cube | docking beacon with one connector (`dock cube`). It still answers V1's `ik6_` messages as well |
| `src/beacon-ship/` | computer 91, on the ship | docking beacon for a ship with a connector on each side (`dock ship`); asks for its setup once, saved in `ship.cfg` |
| `datapack/clarmpoints/` | `saves/<world>/datapacks/` | marker blocks for the demos, and the ferry platforms |
| `schematics/6dof_v2_long.nbt` | | the long arm. The build the model matches has one more block in the J2–J3 link than this export |

Plans (paths for the demos, rides and ferry trips) are worked out on the
master the first time each one runs and saved in `plans/`. They're replanned
automatically when the arm model or the markers change.

The program on the master is still called `clarm` ("clutch arm"), which is
the command you type.

## Setting it up

1. Print `schematics/6dof_v2_long.nbt` (and add the extra J2–J3 link
   block), then wire every modem. A wired modem only
   shares a block once it's right-clicked (it turns red).
2. Copy the `src/` folders onto the computers listed above, then reboot 89.
   This reboots all the joints and the EE too.
3. Run `clarm` on 89. It checks every joint, then turns master power on.
4. Run `assemble all`. Each bearing gets its first turn, from J6 down to J1.
5. Give each joint a small first move so it learns its drive direction (it
   moves at 1 RPM until then): `jr 6 2`, `jr 5 2` … `jr 1 2`.
6. For the marker demos: `/reload`, then `/function clarm:points` and
   `/function clarm:shapes`. For ferry mode, `/function clarm:platforms`.

The arm's position in the world is baked into `armmodel.lua` and
`markers.lua`. To build it somewhere else, regenerate them (below).

## Commands (on the master)

| Command | Does |
|---|---|
| `status` | joints, clutches, EE, master power |
| `home` (= `rest`) / `unrest` (= `upright`) | fold into the rest pose / unfold to straight up |
| `j <n> <deg>` / `jr <n> <deg>` / `pose a1..a6` | move joints (`_` leaves a joint) |
| `demo` | every joint tip-first, then combined poses with GPS repeatability |
| `points` | touch every red marker, cube square to the grid |
| `trace circle\|square [hover] [speed]` | glide the tip around the shapes (default 1 block above, 1.5 blocks/s) |
| `ride tip\|face [speed]` | stand on the end effector (on its tip, or on a side face) and ride round the arm |
| `ferry [station] [speed]` | carry a player between the coloured platforms (below) |
| `dock cube\|ship [gap] [nocal] [tow X Y Z] [free]` | follow a flying ship and latch its docking connector; with `tow`, carry it to X Y Z, let go and back out |
| `dance [beats]` | Create's mechanical-arm jukebox dance, as one smooth motion |
| `touch x y z` | touch the top or a side of any world block |
| `help` / `help all` | the command list / setup and testing commands |
| `ring <n> [deg]` / `dyn` | measure a joint's oscillation / show the dynamics model |
| `spin <n> [s] [rpm] [quiet]` | diagnostic: hold one joint's clutch engaged for a few seconds |
| `where` | EE GPS position vs the model |
| `assemble <n\|all>`, `ident`, `recal`, `reboot`, `stop`, `power on\|off` | setup and safety |
| `markers`, `replan` | marker commands; forget saved demo plans |

You can also drive it from the PC: commands written one per line into
`computer/89/remote.cmd` run as if typed.

## Rest pose

`home` folds the arm into rest in one smooth move: every joint starts and
stops together, at the same top speed as unfolding (about 6 s). The wrist
leads and J3 follows behind, because folding all three in lockstep would
drive the tool through the upper arm. From any pose the arm folds straight
in if the way is clear; only if it isn't does it go upright first.

- Type a task while it's resting (`dock ship …`, `points`, `ferry` …) and it
  unfolds first, then does the task.
- When a task that ends back home finishes (demo, points, traces, dance,
  docking or towing, ferry), the arm folds into rest again. Rides and
  stopped docks keep their pose until you type `home`, and nothing folds
  after a stop or a fault.

## Ferry mode

`ferry` takes the arm to a station and waits. Stand on the end computer,
right-click it and type a colour; the arm lifts you, swings round and sets
you down at that platform, keeping the platform level all the way. `Q` on
the master stops ferry mode: step off and the arm goes home.

- The stations are in `markers.lua`, chosen by `tools/stations.py`, and
  `/function clarm:platforms` builds them. On this arm every station sits
  at y 62–65: higher up, the level-holding wrist has to flip over (at y
  69–70) and can't carry a rider smoothly through it.
- The arm can hold a station's platform in more than one joint
  configuration. All stations use poses from one configuration family, so
  every trip ends exactly where the next one starts. Ferry refuses to start
  a trip if the arm isn't already at its start; it never swings across with
  someone on board.
- A station with no clear way in from home (or back) is entered and left
  through another station, riding over empty.

## Docking and towing

`dock cube` and `dock ship` follow a moving ship from its beacon's
broadcasts and mate the end effector's docking connector with the ship's
(the ship beacon has one on each side and the arm uses whichever is more
convenient).
`dock ship tow X Y Z` then carries the latched ship to X Y Z, lets go,
backs straight out and goes home. By default the ship stays level
(passengers keep their feet); `free` lets it tilt. Every tow pose is checked
against a box with the ship's mass and inertia.

## Tools (run on the PC, need Python + `pip install lupa`)

- **`armmodel.py`:** builds `armmodel.lua` from the schematic.
  `py -I tools/armmodel.py 6dof_v2.nbt armmodel.lua --world X Y Z`, where
  X Y Z is the world block of the schematic's corner. It works out each
  joint's body from the honey glue, joint axes, collision sizes (cables,
  shafts and modem plates are thin) and the tool tip.
- **`layout.py`:** places the demo markers using the same planners the arm
  runs. It finds the widest concentric circle and square that trace cleanly,
  plus random points through the workspace, each checked so nothing blocks
  any other demo. It takes about 2 minutes.
- **`markers.py`:** writes the datapack from `markers.lua`. After changing
  markers, run `/reload` and then `replan` in clarm.
- **`stations.py`:** chooses the ferry stations (near a preferred direction
  and height for each colour, clear of every other demo) and checks every
  trip between them, the same way the arm will plan them. It writes
  `M.stations` into `markers.lua`; then run `markers.py`.
- **`sim/docksim.py`:** runs the real master programs on the PC against
  simulated joints and ship beacons.
  `py -I tools/sim/docksim.py . "dock ship nocal tow ~2 ~1 ~-3" SCEN=ship`
  Options: `SCEN=ship|circle`, `QUIT_AT=<s>` (press Q then),
  `FERRY_GO=yellow@100,blue@160` (a rider asking for stations),
  `SAVE_PLANS=1`.
- **`checkall.py`:** runs every program in the simulator (demos, rides,
  dance, docking and towing, rest, ferry) and reports PASS/FAIL. Run it
  after any change to the arm, the markers or the code.

## Building notes (learned the hard way)

- A redstone relay gives **strong** power, so it powers anything touching an
  adjacent full-cube block (that's how a relay can reach a clutch
  "diagonally"). **Encased chain drives and RSCs don't conduct**, so a relay
  can't power anything through them.
- Before a bearing assembles, its moving part is still ordinary world blocks.
  The next joint's relay can then power this joint's clutch through an
  encased (solid) block, and the joint never turns to assemble. Use plain
  shafts and cogwheels between them.
- A honey-glue box must stop short of a joint's bearing on the moving side.
  If it covers the bearing block, it welds the two sections together.
- Gearshift power is simplest from a redstone block directly touching it.

# drone-v1: architecture

> **Status (2026-12-11):** first airframe pass (`schematics/flying_wing.nbt`) reviewed;
> flight software, station and arm-side docking written and passing the offline sims.
> Section 11 records what was built and what changed from the plan below.

A tail-sitter winged drone that is **launched and caught by the 6dof-v2 arm**
(the arm acts as the dock, like Skydio's Lightrunner and Megadock). The drone
flies GPS waypoints as the crow flies, avoids terrain and other ships, orbits or
hovers at the destination, then comes home and hovers while the arm reaches out
and latches a docking connector on the drone's belly.

This document sets the hardware and software requirements **before** anything
is built. Facts tagged **[mod]** were read from the installed mod code
(Simulated / Aeronautics 1.3.3, Sable 2.0.6, Create Avionics 0.7.0,
cc_sable 1.3.4, Create Radar 5.1.3). Facts tagged **[test]** are inferred and
need a short in-game check before we rely on them (see section 9).

---

## 1. What the physics engine actually does

Everything else follows from these, so they come first.

### 1.1 Sails (lift and drag) [mod]

Sable applies a force to **every sail block** on a sub-level, every physics
tick, at the block centre. `v` = the air velocity at that block (body velocity +
ω × r, no wind), `n` = the sail's normal, `p` = air pressure at that height:

| term | Create windmill sail / sail frame | Simulated symmetric sail |
|---|---|---|
| normal drag (opposes `v·n`, along `n`) | 0.75 · p · (v·n) | **1.75** · p · (v·n) |
| "lift": a push along the sail's **facing**, size ∝ in-plane airspeed | **0.475** · p · \|v_in-plane\| | **0** |
| directionless drag (opposes `v`) | 0.069 · p · \|v\| | 0.069 · p · \|v\| |

What that means for the design:

- **Every term is linear in airspeed, not squared.** Lift ∝ V, so level-flight
  speed is simply `V = W / (0.475·p·k·N_sails)`, and control authority grows
  linearly with speed. There is **no stall**.
- **Windmill sails are one-sided.** Their lift always pushes toward the side
  they face, whatever the angle of attack, even when the air comes from the
  side or from behind. A flat wing at 0° angle of attack still lifts. The
  normal-drag term acts like a lift slope on top: nose up → more push.
  Ideal L/D for a pure-sail wing at 0° ≈ 0.475 / 0.069 ≈ 7.
- **Symmetric sails give no lift. They are pure flat plates** with 2.3× the
  normal force of a windmill sail. That makes them right for **fins and control
  surfaces**: they are symmetric about 0°, they push back hard when deflected,
  and they add no bias.
- **The sails only see the body's own motion.** There is **no propeller wash**
  in the lift calculation. Control surfaces have **no authority in a hover**.
- In a hover (nose up) a vertical climb or descent is *in-plane* airflow for the
  wing, so the wing pushes sideways toward its facing (∝ climb rate). The hover
  controller needs a feed-forward term for it.

### 1.2 Propellers [mod]

- Andesite / wooden / smart propeller: thrust config 1.0, airflow 0.1.
  Propeller bearing with sail blades: 0.2 per sail, airflow 0.05.
- Thrust is a **pure point force along the propeller's axis at its block
  centre**. There is **no reaction torque**: spinning props the other way does
  nothing for yaw.
- Thrust = config × rotation speed × airflow-scaling × air pressure. The
  airflow scaling **falls to zero as the airspeed along the axis reaches the
  prop's airflow speed**. Each RPM therefore has a top speed, and cruise speed
  is limited by max RPM.
- **Exact formula (from the bytecode)** for a propeller bearing with n sail
  blades: `T = 0.2·n^1.5 · rpm · p · clamp(1 − v_axial / (0.05·√n·rpm), 0, 1)`.
  8 blades: kT = 4.525, airflow 0.1414 b/s per rpm. Hover needs only ~60 rpm;
  256 rpm gives ~1700 thrust per prop. `aero.lua` uses this form.
- The prop's rotation speed eases toward the shaft speed by **0.4/√n per tick**
  (≈ 0.14 for 8 blades, time constant ≈ 7 ticks). The controller inverts this lag
  dead-beat (`ctl.lua`, `lag_inv`).

### 1.3 Consequence: two fixed props cannot hold a hover

With props on the wings (nose up in hover), **differential thrust only gives a
torque about one axis** (tilting sideways). Tilting toward the belly or back
needs a thrust offset in the wing-thickness direction. Spinning about the
vertical (heading) needs reaction torque, which isn't modelled. The control
surfaces can't help at zero airspeed. A symmetric 2-prop tail-sitter would fall
over the first time it stopped. Options:

| | layout | hover axes | notes |
|---|---|---|---|
| **A (recommended)** | **4 fixed props, X layout**: two per wing, one above and one below the wing plane on short pylons | tilt both ways (differential top/bottom and left/right); heading **not controlled** (only damped by the wing) | simplest and most predictable; same blocks as your plan, two more motors |
| B | 2 props on **gyroscopic propeller bearings** (Avionics: `setManualTarget`, `getTiltAngle`) | all three, by thrust vectoring | closest to your symmetric 2-prop idea, but bearing props are big (sail blades) and the gyro's own stabiliser dynamics are unknown [test] |
| A+ | A plus 2 small side-facing "heading" props at the wingtips | all three | add later only if hover heading drift is a real problem |

**Why no thrust mix turns the drone about the vertical (hover heading):** every
prop force is parallel to the nose axis, which is vertical in a hover. The torque
of a force is r × F. With every F vertical, every r × F is horizontal, and so is
their sum. Running a diagonal pair fast (top-left + bottom-right) gives a torque
about the *diagonal horizontal* axis, so the drone tilts diagonally. It doesn't
turn. Real quadcopters yaw only through the rotors' drag reaction torque, and
this mod doesn't simulate that (each prop applies one point force) [mod].
Heading needs thrust that isn't parallel to the nose: thrust vectoring.

**Gyroscopic propeller bearing [mod]:**
- By default it tilts its thrust toward world up (−gravity, turned into the
  ship's frame).
- Create Avionics' `setManualTarget({x,y,z})` **replaces that target**, so it
  can be steered from CC. The target is in the **drone's own frame**.
- The tilt is always **clamped to a 12° cone** around the bearing's facing.
  Redstone power locks it straight.
- It eases toward the target each tick, probably ~5 %/tick, which is a time
  constant near 1 s [test: measure].
- Each sail blade gives 0.2 thrust (vs 1.0 for an andesite prop).
- Two of these (layout B) give all three hover axes: differential thrust = roll,
  both tilted the same way = pitch, tilted opposite ways = heading. The
  authority is only sin 12° ≈ 21 % of thrust × lever arm, so mount the bearings
  ahead of the COM along the nose axis (2–3 blocks) to give pitch a lever.

**Your own tilt pods** (prop on a swivel bearing, tilted by a torsion-spring
servo) also work, with any tilt range, even a full tilt-rotor. The costs:
- the pod is a separate sub-level, so its motor can't share the drone's wired
  network. It needs its own computer, or rotation passed through the bearing
  (the prismatic arm's directional-gearshift trick).
- the swivel joint is springy (the arm rang at ~1.5 Hz).
- you build the servo yourself.

| | hover pitch/roll | hover heading | complexity |
|---|---|---|---|
| A: 4 fixed props | fast (prop lag 0.3 s) | none | low |
| B: 2 gyro bearings | roll fast, pitch via 12° tilt (slow?) | yes (12°) | low: one block each + CC API |
| C: 2 custom tilt pods | yes, any angle | yes | high |

**Pick after physics test 8 (section 9)** (gyro tilt rate). If the gyro settles in about 0.5 s or
less, **B** matches your symmetric 2-prop design and gives heading control for
docking. If it's slow, use **A**. Heading drift in a hover doesn't block
docking: the arm is 6-DOF and cdock lines up with a connector at any
orientation, it just reaches from a different side. In cruise, yaw comes from
differential left/right thrust plus the fins. Below, "props" means whichever
layout is chosen.

### 1.4 Other limits that shape the design

| limit | value | effect |
|---|---|---|
| optical sensor range | **64 blocks** (`optical_sensor_max_range`, raised from the default 15 on 2026-12-11) | each sensor must also be set with `setRange(64)` at boot. 64 blocks ≈ 8 s of warning at 8 b/s. |
| optical sensor directions | block facings only (6 axis directions in the drone's frame) | no angled fan without bearings, see 4.4 |
| `subLevel.*` pose / velocity calls | `mainThread` → 1 game tick each [mod] | read the pose once per tick. Several reads in parallel coroutines may share one tick [test]. |
| gimbal / altitude / velocity / nav-table / optical reads | not mainThread [mod] | free to read every tick |
| control loop rate | CC event loop is 20 Hz (1 tick) | inner loops at 20 Hz; the 0.3 s prop lag dominates anyway |
| chunk loading | sub-levels freeze in unloaded chunks | geofence = your simulation distance, unless a chunk-loader mod is added |
| `computer_threads = 1` | server-wide | keep per-tick Lua work small; plan in slices with `breathe()` (lesson from the prismatic arm) |
| Cobalt upvalue limit | 60 per function | the same `upvals.py` check as for clarm |
| Create mechanical bearing | builds a Create contraption, **not** a Sable sub-level | sails on it probably make no lift [test]. Use **swivel bearings** for moving surfaces. |

---

## 2. Hardware

### 2.1 Airframe (layout A)

```
                 cruise: nose ->           hover: nose up, belly faces the arm
                                                    ^ nose
   wingtip fin   prop(top)                          |
      |  ________o__________________                |   [o]  [o]   props above wing
      | |  windmill sails (wing)    |  spine        |---------------  wing (edge-on)
      |_|________o__________________|=======>       |   [o]  [o]   props below wing
         elevon  prop(bottom)  elevon  connector    |
                                      on the belly  = belly connector -> arm
```

- **Wing:** windmill sails, all **facing the back (dorsal) side**, so lift is
  "up" in cruise. Span ~9–13 blocks, chord ~3. Start with ~24–36 sails and
  trim the count after the lift test.
- **Elevons:** outer trailing edge on each wing, ~1 block chord × 3–4 span,
  **symmetric sails**, each on its own **swivel bearing** (hinge along the
  span). They handle pitch and roll in cruise. Elevons in place of ailerons plus
  a tailplane keeps the tail-sitter tailless.
- **Fins:** a winglet at each wingtip, **symmetric sails**, extending equally
  above and below the wing. They give yaw stability in cruise. No rudder:
  differential thrust does yaw. Windmill sails would push the fin sideways all
  the time, so don't use them here.
- **Spine/fuselage:** 1×1 (or 1×2) beam along the root chord carrying the
  computer, wired modems, sensors and the docking connector. Keep it short and
  light, because hover attitude response ∝ 1/inertia.
- **Props:** 4 andesite/smart propellers in an X. Left/right spacing = wing
  span positions. Top/bottom offset **≥ 2 blocks apart** (this is the hover
  pitch lever arm). All point out of the nose.
- **No landing gear.** The arm is the launcher and the dock.

### 2.2 Centre of mass and balance

`subLevel.getCenterOfMass()`, `getMass()` and `getInertiaTensor()` read these
exactly once it's assembled [mod], so we measure them and don't guess.

- **Span:** on the centreline.
- **Thickness (belly–back):** midway between the top and bottom prop lines, so
  equal thrust gives no pitch torque in a hover.
- **Chord (nose–tail):** slightly ahead of the wing's sail-area centroid.
  Elevon and fin sails count for 1.75/0.75 of a wing sail, because only normal
  force restores pitch. Target static margin ~10–15 % of chord (~0.3–0.5
  block). Too far forward means the elevons can't trim it; behind the centroid
  makes it pitch-unstable. The nose optical sensor, computer and connector are
  the ballast that sets this.
- **Connector at the COM chord station,** so the arm holds the drone with
  minimum twisting moment.
- **Measured requirement (flight sim, 2026-12-11):** the windmill sails' lift
  ignores angle of attack, so the usual static-margin rule doesn't apply. With
  the first-pass airframe every scenario passes only when the **COM x is within
  ±0.15 of the lifting sails' centroid** (x ≈ −1.62 from the computer) and **COM
  y is within ±0.1 of the prop axles**. At x −1.3 cruise and turns fail; at −2.0
  the cruise turn fails; with y 0.29 below the axles the hover diverges (thrust
  pitches the drone and uses up the gyro tilt). `tools/dronemodel.py` prints
  this check for every schematic.

### 2.3 Thrust requirement

- Hover needs **total max thrust ≥ 2 × weight** (each prop ≥ ½ W at max RPM).
  At hover each prop runs ~50 %, leaving room to steer.
- Cruise needs thrust ≥ drag at the chosen speed (≈ W / 7 for a clean wing),
  **and** a prop airflow speed above the cruise speed (1.2).
- Measured, not computed: the arm is the **thrust stand**. It holds the drone
  nose up, the drone steps RPM, the arm releases at a given RPM, and the gimbal
  accelerometer plus the sub-level velocity give thrust = m(a + g). See
  section 9.

### 2.4 Sensors

| sensor | where | gives | role |
|---|---|---|---|
| **CC advanced computer** | spine | brain | one computer, everything on wired modems |
| **cc_sable SubLevel API** (on that computer) | built in | pose (pos + quaternion), linear and angular velocity, mass, COM, inertia | **primary state estimate**: exact, no GPS noise |
| **Ender modem** | spine | rednet + GPS | telemetry, commands, cl6_track to the arm; GPS as a sanity check / re-anchor |
| **Gimbal sensor** (Avionics) | spine | angles, angular rates, gravity, linear acceleration | free 20 Hz IMU. Keep it if physics test 6 (section 9) shows the SubLevel reads can't share a tick (then ω comes from here). It also measures thrust on the arm. |
| ~~Altitude sensor~~ | – | – | **dropped**: height = pose y; air pressure depends only on height, so read `aero.getAirPressure` once into a table at boot |
| ~~Velocity sensors~~ | – | – | **dropped**: the mod has no wind (sails see body velocity only), so airspeed = the SubLevel velocity |
| ~~Navigation table~~ | – | – | **dropped for v1**: only worth adding back as a GPS/pose-failure backup |
| **Optical sensors ×6** | nose, tail, belly, back, both wingtips | range ≤ 15 + block name per axis | nose = obstacle ahead in cruise; belly = height above ground in cruise / **distance to the arm while docking**; tail = height above ground in hover; wingtips = side clearance |
| **Docking connector** | belly, at COM chord | `getConnectedName()` | the latch; tells the drone it's caught |
| *(ground)* **Plane radar** (Create Radar) | at the dock / station, not on the drone | `getTracks()` | other ships; reuse the air-defence radar tracks (72–74) too |

### 2.5 Actuators

| actuator | drive | CC control |
|---|---|---|
| props | **test build:** one creative motor each (`setGeneratedSpeed(int)`, signed, includes 0). **Survival build:** portable engine(s) → one RSC per prop (+ a clutch each for a true 0, as on the arm). | `act.lua` hides which one is fitted (`drone.cfg: drive = "motor" \| "engine"`), so the controller doesn't change. The engine build also logs fuel (`getBurnTime`) and reports low fuel → RTH. |
| 2 elevons | creative motor → **torsion spring** → swivel bearing | the torsion spring passes rotation until its limit angle and **springs back to neutral when the input stops** [mod], so `setLimit(|δ|)` plus motor sign = a servo that fails safe to neutral. Read back with the spring's `getAngle()` and the bearing [test: whether the limit is one-sided or ±]. Fallback: the arm's clutch-on-swivel closed loop. |

Your idea of RSCs for the elevons is replaced by the torsion-spring servo. It
gives smooth, rate-limited motion (motor RPM sets the slew rate: 64 RPM ≈
380°/s) with a neutral failsafe.

### 2.6 Lidar?

A spinning optical sensor would sit on its own sub-level (swivel bearing), so it
can't share the drone's wired network, and it only gives 20 rays/s at 15
blocks. On a fast plane that's poor value. Instead:

- Fixed 6-axis sensors, **plus a persistent world map**: every ray hit is
  turned into a world point using the exact pose, and saved to disk. The drone
  remembers terrain between flights. It isn't 2-D at all: a tilted plane
  sweeps its rays through 3-D space as it manoeuvres.
- A **ground lidar at the dock** (optical sensor on a bearing, fixed base, so
  2-D works fine) can map the approach area. It's optional, for later.

---

## 3. System overview

```
           ender modem / rednet
  +-----------------+   dr_*   +--------------------+   cl6_cmd    +----------------+
  |  DRONE (1 PC)   |<-------->|  STATION (new PC)  |------------->| ARM MASTER 89  |
  |  est/ctl/nav/   |          |  monitor + UI      |<-------------| clarm + cdock  |
  |  plan/map/log   |          |  mission control   |  cl6_status  |  joints 83-88  |
  +-----------------+          +--------------------+              |  EE 90         |
          |  cl6_track (20 Hz, while docking) / cl6_docked                 ^
          +----------------------------------------------------------------+
                         (exactly what beacon ship 91 sends today)
```

- **Drone:** flies itself. It never depends on the link to stay in the air.
- **Station:** the new master terminal with an advanced monitor. Mission
  planning, visualisation, launch/recovery coordination. Talks to both.
- **Arm (89):** unchanged in role. It gets a `drone` dock target and a network
  command channel. The drone speaks the existing `cl6_track` / `cl6_dock` /
  `cl6_docked` beacon protocol, so cdock's stage, glide and latch logic is
  reused as-is.

---

## 4. Drone software

One computer, parallel tasks, each in its own module. Following the prismatic-arm
lesson, the **control loop never shares a coroutine with message receiving**,
because a peripheral call drops events.

### 4.1 Modules

| module | job |
|---|---|
| `startup.lua` | boot, crash → log `CRASH` + restart straight into `recover` mode. Motors keep their last speed through a reboot, so the drone keeps flying ~1 s while the computer restarts [test]. |
| `model.lua` | the airframe: every sail (position, normal, type), elevons, props, connector, sensors; generated from the schematic by `tools/dronemodel.py` (like armmodel.py). Mass/COM/inertia come from the SubLevel API at boot. |
| `aero.lua` | the force model of section 1 + prop model; `forces(state, act)` → force and torque. Used by the controller (feed-forward), the predictor and the Python sim. |
| `est.lua` | state estimator, 20 Hz: pose from `getLogicalPose` (1 tick), velocity/ω from the API or pose differences, blended with gimbal rates/accel (complementary filter); GPS + nav table as slow checks; air pressure, height above ground. |
| `ctl.lua` | controllers (4.2) + mixer → prop RPMs and elevon angles. Ints only for RPM; models the 0.3 s prop lag. |
| `act.lua` | actuator I/O, rate limits, servo state, the elevon wiggle self-test, emergency states. |
| `nav.lua` | mission state machine (4.3), waypoint logic, geofence, failsafes. |
| `sense.lua` + `map.lua` | optical rays → world hit points → voxel map (hash of 2-block cells, with confidence + last-seen), saved to `map.dat`; ground height per column. |
| `plan.lua` | path planner (4.4), predicted path. |
| `link.lua` | rednet: telemetry, commands, cl6_track while docking. |
| `log.lua` / `datalog.lua` | text log + CSV, shared with 6dof-v2 (section 7). |
| `sysid.lua` | identification manoeuvres → fitted coefficients in `drone.cfg`. |

### 4.2 Control

Three flight regimes share one cascaded structure:

```
 guidance  ->  attitude (quaternion error -> body rate)  ->  rate PID + feed-forward  ->  mixer
```

- **Hover** (and docking hold): position/velocity PID → desired thrust vector
  (tilt) → attitude → rates → **4-prop mixer** (collective, top/bottom diff,
  left/right diff). Heading is free and damped. Feed-forward cancels the wing's
  in-plane push when climbing (1.1) and the known prop lag.
  **Docking-hold spec: drift < 0.1 b/s and attitude < 1.5°**, so cdock can run
  its planned glide (it needs the target < 0.25 b/s).
- **Cruise:** L1 path following → bank command; speed by throttle; height by
  pitch (TECS-lite). Because lift ∝ V, the trim pitch hardly changes with
  speed. **Mixer:** elevons (pitch = together, roll = differential), yaw =
  left/right thrust difference. Gains scheduled on p·V (dynamic authority,
  linear here, not ½ρV²).
- **Transitions:** *hover → cruise*: pitch over toward the belly direction
  while adding thrust until airspeed > V_min, then hand over to cruise. *Cruise
  → hover*: pull up through vertical, bleed speed in a climb, blend into the
  hover mixer by airspeed. The blend weight is a single number in the log.

All loops at 20 Hz. Each tick logs setpoint, measured and command for every loop.

### 4.3 Mission state machine

```
 DOCKED -> PREFLIGHT -> LAUNCH -> CLIMB -> TRANSITION_OUT -> CRUISE(waypoints)
        -> AT_TARGET (ORBIT r | HOVER) -> CRUISE(home) -> APPROACH -> TRANSITION_IN
        -> HOVER_TO_HANDOFF -> DOCK_HOLD -> LATCHED -> SPIN_DOWN -> DOCKED
 any -> RECOVER (attitude/rate out of bounds) / RTH (link lost N s, geofence, map unsure)
```

### 4.4 Navigation and obstacle avoidance

- **Global planner:** A* on a 2.5-D grid (4×4-block cells). Each cell holds a
  minimum safe altitude from the map (unknown cells get a conservative default),
  with **radar tracks as moving cylinders** (position + velocity, time-aware
  cost). The straight line is tried first ("as the crow flies"); only blocked
  segments are re-routed. The path is smoothed to the drone's turn radius
  (Dubins arcs). Replans at ~1 Hz, or at once when a new hit or track crosses
  the path. Planning runs in slices so it never starves the control loop.
- **Reactive layer (20 Hz):** if the nose ray is shorter than the stopping
  distance, or a wingtip ray reads too short, do an immediate climbing turn
  away. Then the global planner takes over with the new map.
- **Terrain:** the belly ray in cruise logs ground height under the track.
  Early flights cruise high (well above any terrain seen) until the map fills
  in.
- **Predicted path:** every second the drone forward-simulates its own model +
  controller for ~10 s and sends the polyline. The station draws predicted vs
  actual, and the logged gap between them is a direct measure of model error.

---

## 5. Station (new master terminal)

A new computer + **advanced monitor** (and its own keyboard terminal for
commands). Modules: `station.lua` (commands, mission files), `view.lua`
(monitor rendering, touch to switch pages), `link.lua`. It reuses the 6dof-v2
`ui.lua` look and logging.

Monitor pages (touch tabs):

1. **Map (top-down X/Z):** home/dock, geofence ring, waypoints, **planned
   path**, **predicted path** (from the drone), **actual track** (trail,
   coloured by mode), mapped obstacle cells (shaded by height), **radar tracks**
   with labels and velocity vectors, drone icon with heading, and a list of
   replan events.
2. **Profile (distance vs height):** terrain under the path, planned height,
   actual height.
3. **Flight:** artificial horizon, airspeed, height, prop RPMs (bars),
   elevon angles, mode, link age, loop timing.
4. **Dock:** the drone connector vs the arm connector: axial / lateral /
   angle errors as live bars + 30 s strip charts (the same numbers as cdock's
   `alignment()`), drone drift speed, arm state (stage/glide/armed/latched).

Drawn with teletext sub-pixel characters (2×3 per cell) on a 0.5-scale
monitor. The iso dashboard on computer 77 already proves the approach.

Station commands (examples): `fly <x> <y> <z> [orbit r | hover] [loiter s]`,
`home`, `launch`, `abort`, `rth`, `log mark <text>`, `map clear`, `sysid
<test>`.

---

## 6. Arm–drone coordination

**Position accuracy:** both sides use world coordinates. The drone's pose is
the SubLevel API's exact pose; the arm's connector comes from its model
(validated at 0.05 blocks vs GPS). That's the same accuracy the ship docks
already reach (0.02–0.10 sideways at latch).

**Recovery:**
1. The station picks a **handoff point** H in the arm's comfortable reach:
   tool roughly horizontal, ~8–14 blocks out from J1, away from the y66–68 IK
   branch band. In a hover the **belly faces sideways**, so the arm reaches
   side-on. This avoids the tool-straight-up pose that is at the edge of reach
   (lesson from the cube beacon).
2. The drone approaches, transitions, hovers at H with the belly toward the
   arm's J1 axis, and enters DOCK_HOLD. It starts sending `cl6_track` at 20 Hz:
   connector centre, outward normal, up vector.
3. The station sends the arm `dock drone`. cdock stages, glides, arms its
   connector and latches. The **drone's belly optical sensor** reads the real
   gap as a cross-check, logged on both sides.
4. On latch (`cl6_docked` / `getConnectedName`), the drone **ramps thrust down
   over ~1.5 s** so the arm takes the weight smoothly, then the motors stop and
   the elevons go neutral. The arm uses a pre-measured drone dynamics profile
   (`shipdyn/drone.lua`) and doesn't calibrate with the drone hanging off it.
5. The arm tows the drone to its stow pose (ctow), and then rests.

**Launch:**
1. The arm moves the drone to the launch pose: nose up, clear of the arm and
   ground.
2. Pre-flight: sensor checks, elevon wiggle, then props to the estimated hover
   RPM. The drone reports `ready`. (The arm could later also read the unload.)
3. The station tells the arm to release. The arm disarms the connector and
   backs out 2 blocks along the axis (existing retreat). The drone holds a
   hover, climbs, and transitions out.
4. A Megadock-style throw (release at speed in cruise attitude) is a later
   upgrade.

**Arm-side changes (on this branch, in `6dof-v2/src/master/`):**
`cdock.M.TARGETS.drone = <id>`, a `cl6_cmd` rednet listener in clarm (same
path as `remote.cmd`, logged as `RCMD`), a `release` command for launch, a
stow pose, and `cl6_status` broadcasts so the station can show arm state.

---

## 7. Logging and debugging

- **Same format everywhere:** `log.txt`, `epoch_ms WHO EVENT ...`, rotated at
  200 KB. WHO = `D` (drone), `S` (station), plus the arm's `M`, `J1..J6`, `E`.
  `tools/mergelogs.py` merge-sorts every computer's log into one timeline.
- **Drone CSV at 20 Hz** (`data/<epoch>_flight.csv`): time, mode, pose,
  velocities, ω, gimbal data, airspeeds, every optical range, setpoints and
  outputs of every loop, prop commands vs reported RPM, elevon command vs
  angle, blend weight, loop time, mainThread wait time.
- **Event CSVs:** `replans.csv` (why, old/new path length),
  `obstacles.csv` (new map cells, radar contacts), `docks.csv` (one line per
  dock, matching cdock's), `sysid.csv`.
- **Station** records everything it receives, so a flight can be **replayed on
  the monitor** later (`replay <file>`).
- Disk: the CC space limit is already 10 MB. The drone prunes oldest data first
  (datalog.lua does this).

---

## 8. Offline simulator (before the first flight)

`drone-v1/tools/sim/`: a Python 6-DOF rigid-body sim using **exactly the
section 1 force model**, with mass/inertia from the model, prop lag, integer
RPM, servo slew and the 15-block rays against a voxel world. It runs the **real
Lua** through lupa, as docksim / psim do. Test cases: hover hold, step
responses, transitions both ways, waypoint mission with a mountain and a moving
ship, link loss, crash/restart mid-flight, and dock hold vs the cdock glide
limits. Added to `checkall.py` so arm changes can't silently break drone
docking.

---

## 9. Build and test order

1. **Physics checks [test]** with scrap blocks (one evening):
   1. one windmill sail on a light glider: which side lift pushes toward,
      lift ∝ V
   2. a symmetric sail gives no lift
   3. sails on a Create mechanical bearing: lift or not
   4. prop thrust vs RPM and the 0.3 s lag
   5. torsion spring limit: one-sided or ±
   6. several `subLevel` calls in one tick
   7. motors keep spinning through a computer reboot
   8. gyroscopic bearing with `setManualTarget`: how fast it swings across its
      12° cone, and which frame the manual target is in
2. **Build the airframe** (layout A). Export the schematic → `dronemodel.py` →
   compare mass/COM/inertia with the SubLevel API.
3. **Sim + controller** tuned offline.
4. **Held tests on the arm:** sensors, elevon wiggle, thrust stand (thrust/RPM,
   lag), hover-release tests a few blocks up over water.
5. Hover → transitions → cruise circuit → missions → obstacles → docking.

---

## 10. Decisions

Decided (2026-12-11):
- Optical sensor max range raised to **64** (config edited; backup kept).
- **Engines** for the survival build, **creative motors** for testing (2.5).
- **Stay inside simulation distance**: the geofence is a radius around the
  player. A chunk-loader mod comes later, maybe.
- Sensors: **SubLevel reads + optical + connector (+ gimbal)**. Altitude,
  velocity and nav table dropped (2.4).

- **Prop layout B: two gyroscopic propeller bearings + two elevons.** Test 8 (computer 123, 4.8 RPM, 2026-12-11):
  the tilt moves at a fixed **2.87°/tick (57°/s)**, reaches a full-cone step in **~250 ms** with no overshoot, and
  follows a 6° 1 Hz sine fully. Largest tilt reached 10.8–11.8° (not quite 12). Re-check at flight RPM.
  The manual target is saved with the block; the drone must set it at boot, because cleared it tilts toward world up.

Open:
- Computer ids for the drone and the station (the next free after 122).

---

## 11. As built: first pass (`flying_wing.nbt`) and the software

### 11.1 Airframe review (tools/dronemodel.py)

Mass ~65, 39 windmill wing sails (level cruise ~26–32 b/s, the wing is small),
two 8-blade gyro propeller bearings (layout B), two elevons of 8 symmetric
sails each on bearings, 4 optical sensors (left, nose, right, belly), springs,
clutches and relays, one docking connector. To fix before flying:

1. **Add an ender/wireless modem**: nothing works without one (radio, GPS).
2. **Move the COM** ~0.75 blocks aft (to x ≈ −1.6) and ~0.29 up (onto the prop
   axles), section 2.2. This is the one that decides whether it flies.
3. **Elevon sails face forward** (an air brake at bearing 0, and the spring
   failsafe returns them to the brake). Lay them flat, trailing. The software
   copes either way (`elevonZeros()` reads the model) but drag is huge.
4. **The connector has nothing to power it** and an optical sensor touches it
   (its redstone can extend the connector). Give it its own relay; move the
   sensor one block.
5. No fins (yaw stability in cruise), no tail sensor, no gimbal: optional; the
   controller flies without them in the sim.

### 11.1b Second pass (`flying_wing_v3.nbt`, 2026-12-12; v2 = same minus wiring)

Bigger wing (52 sails, span 29), mass ~90.5, **advanced wireless modem on top of
the computer**, elevons now 6 sails each on Create **mechanical bearings** (Sable
treats a bearing contraption as a `KinematicContraption` with its own lift
providers, so the sails should still make force; confirm in the bench test).
`src/drone/model.lua` is now generated from v3. Sim (`MODEL`, `COMX`, `COMY`):

| COM (x, y) | result |
|---|---|
| as built (−1.55, −0.22) | 4/9: hover translate diverges, heading, cruise, turn fail |
| (−1.55, 0) | cruise and turn fail |
| (−1.75, 0) | cruise turn fails |
| **(−1.92, 0)** = sail centroid | **9/9** |
| (−2.10, 0) | 9/9 (best margins) |
| (−1.92, −0.22) | heading turn fails (belly 19° off) |
| 10 outer trailing sails (x −3) moved to the leading edge (x 0), y 0 | 8/9 (hover kick recovery marginal) |

So the target is **COM x from the sail centroid to 0.2 behind it, y on the prop
axles**. Still open on v3: elevon sails face forward; the connector has no
power and an optical sensor touches it; the wingtip optical sensors and both
elevon bearings aren't on the wired network (dronemodel.py now checks wiring).
The masses are estimates (22 cables + 9 wired modems = 31 of the 90.5, counted
as 1.0 each; Sable has no entry for them), so measure the real COM in game with
the drone's `balance` command (GPS fixes while still; `balance save` uses it).

### 11.1c Survival drivetrain (`flying_wing_v5.nbt`, 2026-12-13; v4 = v5 without the RSC cables)

model.lua is now generated from v5 with `--blades=8` (the props were saved
without blades, probably assembled; the v3 disc is assumed). Changes from v3:

- **Drive:** 7 red portable engines on one gearbox line → 4 RSCs (one per prop,
  one per elevon) → encased chain drives → a clutch each → prop shaft / torsion
  spring. A portable engine runs at 32 rpm (64 superheated) with 64 SU/rpm
  capacity, ~2 kSU each, ~14 kSU for 7; the props need 2 SU/rpm each (~280 SU
  at hover), the springs 16 SU/rpm, so one engine would carry it. The engines'
  directions must agree (mixed facings; check for a speed conflict).
- **Refuelling:** 2 barrels → brass funnels → depots → a mechanical arm feeding
  the engines (Simulated registers a portable engine arm point; Sable drops arm
  points that are not on the same sub-level or out of range).
- **Prop clutch relays:** hw.lua `props[i].relay` frees the prop when the
  command is 0 rpm (an RSC can't make 0); `drone setup` finds them.
- **Elevon sails built flat** (axis y): elevon zero is 0 (drone.lua derives it).
- **Wiring:** everything is on the network (dronemodel.py now also follows
  modems on cables, `modem=<side>_..._peripheral`). A bare modem at
  (−1, −1, 6) beside the right wingtip sensor is unconnected (harmless).
- **Connector:** still nothing to power it (no relay touches it); the optical
  sensor no longer touches it.
- **Mass ~127.5** (with blades); COM (−1.90, +0.04) vs sail centroid −1.88 and
  axles 0: in the window. Hover ~138 rpm (T/W ~2 at 256 rpm).

Sim (ctltest.lua, generated model): 8/9; hover kick recovery 25°+spin is at the
limit (pos err 1.51 vs 1.5, props saturate at 256 rpm). COM sweep (blade-less
inertia): −2.05 9/9, −1.75 7/9 (cruise fails), y −0.12 9/9, y +0.15 8/9.

### 11.1d Stress budget and fuel (`flying_wing_v6.nbt`, 2026-12-13; v6 = v5 + modems on the barrels)

Seven portable engines can't run all four RSCs at 256 rpm: capacity 7 x 64 SU/rpm x 32 rpm
= 14,336 SU; a prop is 2 SU/rpm per blade (Aeronautics `max(sails,2) x 2`) = 16 SU/rpm
= 4,096 SU at 256, an elevon drive (torsion spring 16 + mechanical bearing 4) 20 SU/rpm
= 5,120 SU at 256: 18.4 kSU. Over capacity the whole network seizes (no thrust).

What the computer can read (Avionics kinetic readback on every Create/Simulated/Aeronautics
peripheral, free calls): `getStressImpact()` (SU/rpm), `getSpeed()`, `isOverstressed()`,
`getStressContribution()`; portable engine: `isLit`, `getBurnTime`, `getTotalBurnTime`,
`getGeneratedSpeed`. A Create stressometer (`getStress`/`getStressCapacity`) would give the
network totals but there isn't one. The engines are not wired in v6, so the capacity is
assumed (engines x 2,048 SU) and learned down from an overstress.

`power.lua`:
- props get the budget first: `ctl` plans with `rpm_max` = (85% capacity - arm -
  both elevons at 4 rpm) / prop SU per rpm; hw clamps to it too.
- elevons: rpm = 1.5 x error (deg), 4..24 rpm, within what the props leave (shared equally).
- slow-downs are written before speed-ups in the same tick.
- overstress seen: elevons to 1 rpm and props to 85% for 1 s, capacity learned = 95% of the
  load at the time (cleared at the next launch).
- fuel: barrels and depots via `list()` every 5 s (furnace burn times; unknown items logged,
  not counted) + the engines' own when wired; seconds left = fuel ticks / lit engines / 20.
  A portable engine burns 1 tick per tick while lit, whatever the load: 7 engines burn 7x.
- nav: RTH when fuel < 1.2 x (time home at 60% cruise + climb + 90 s reserve); launch
  refused under 240 s (`launch force` overrides). `power` command prints the budget.
- station: fuel and OVERSTRESS in the header, stress/fuel lines on the flight page.

Sim (ctltest.lua): 3 lit engines, known: translate passes with no overstress (load 5.4 of
6.1 kSU, props capped 156 rpm); 7 -> 3 engines unseen during a hard climb: 1 tick seized,
capacity learned 5,936 (true 6,144), recovers.

### 11.1e v6 + stressometer (in game, not exported; 2026-12-13)

The full wired modem behind the computer was replaced by a stressometer (Create stress
gauge). `hw` finds it (`getStress`/`getStressCapacity`, free reads) and `power` then uses the
real capacity, counts what it doesn't model (the arm) as `other`, and stops guessing the
capacity; with unwired engines the lit count for fuel = capacity / 2,048. **That modem was
the docking connector's only link**: the cable under it (model (−1, −1, 0)) now goes nowhere,
so the drone can't see the latch. Re-link it, e.g. cables at (−1, −1, 1) and (0, −1, 1) into
the full modem at (0, 0, 1) (computer at the origin, +x nose, +y dorsal, +z right).

Found while testing the whole program offline (dronetest/setuptest):
- an RSC set to 0 by a computer outputs 0 (only its GUI skips 0): the old "0 -> 1 rpm"
  workaround is gone (it would have crept the elevons 6 deg/s into their spring limits).
- prop clutches only free the prop when disarmed (the controller can ask 0 for a tick).
- `hw.safe()` now stops RSC-driven elevons too.
- model.sensors is a list: sensorsToMap and the setup prompts used its indices as roles
  (the obstacle map was never fed). Fixed.
- setup: one clutch relay per elevon; re-running setup finds springs/relays again.

### 11.2 Software (src/drone, src/station, 6dof-v2/src/master)

- **Drone** (`drone.lua` main): `hw` (peripherals), `est` (pose → state),
  `ctl` (velocity loop → Newton solve for the nose direction with the aero
  model → tilt/twist attitude loop bounded by computed authority →
  weighted-least-squares allocation over 2 thrusts, 4 gyro tilts and 2 elevons,
  with one-tick reachable limits and prop-lag inversion), `sysid` (recursive
  least squares for thrust and aero scale in flight, bench tests on the arm),
  `nav` (PARKED ⇄ DOCKED → PRELAUNCH → LAUNCH → HOLD/GOTO/ORBIT → DOCKHOLD → LATCHED,
  plus DESCEND, KILL, link-loss RTH; boots PARKED, DOCKED only while the belly
  connector reports a latch), `map` (2.5-D height map from the optical
  rays, A* route), `link` (beacon + station protocol), `log`, `setup.lua`
  (wiring wizard). Logs: `drone.log` events, `data/*_flight.csv` every tick.
- **Station** (`station.lua`, `view.lua`, `gfx.lua`): monitor pages MAP /
  PROFILE / FLIGHT / DOCK (touch tabs, tap the map to GO / ORBIT, double-tap
  KILL), terminal commands, the **launch** and **recover** sequences, 1 Hz ping,
  `station.log`, `data/*_tele.csv`, `data/*_rec.csv` (every message, `replay`
  plays it back on the monitor). The predicted path is computed on the station
  (kinematic, along the plan) and its 3-s error is logged.
- **Arm** (`6dof-v2/src/master`): `dock drone [keep] [cal]` (the drone defaults
  to nocal), `release`, a `cl6_cmd` listener that runs station commands with
  every normal check, `cl6_status` replies and a 1 Hz beat (busy, holding,
  powered). While `dock … keep` holds, cdock answers the station's `release` /
  `stop` itself.

Launch: station `launch` → drone PRELAUNCH spins up on the arm → ready → arm
`release` → drone LAUNCH climbs away → HOLD. Any timeout kills the props while
still attached. Recovery: station `recover` → drone `rth` → approach point 12
blocks out → DOCKHOLD at the dock point (belly toward the arm) → ready → arm
`dock drone keep` → latch → drone ramps thrust to zero (LATCHED → DOCKED); the
arm keeps holding until the next launch.

Recovery with a planned meeting point (2026-12-13): `setdock` (done while docked)
also records where the belly connector sits relative to the dock point, so the
drone can report where its connector WILL be (`dockConn` in telemetry). While it
flies home the station sends the arm `dockplan <connector pose> pre`: the arm
checks it can reach that spot AND glide straight in (see below), else picks the
nearest spot within 3 blocks it can (toward the arm and up first), and moves to its
approach pose ahead of time (only while the drone is > 6 blocks off). A moved spot
goes to the drone as `dockat x y z` (connector position; the hover point shifts
with it; `dockat home` = the saved point). If a docking try doesn't latch in 90 s
the arm stops, the drone backs out to its approach point, the arm re-plans
avoiding that spot, and they try again (3 tries).

Glide-in fix (2026-12-13): the arm's first stage pose for the drone (J4 nearly in
line with J1) had a singularity on the straight line in, so the planned glide
failed and the fallback chase glide bowed 0.3-0.7 blocks off line and aborted
forever. `cdock.glideBranch` picks, among the arm's configurations at the stage
point, the nearest one whose straight glide plans - before the first move (no
reconfiguring next to the drone), and as a fallback. Solver yields inside the
dock loop also stopped discarding beacon / joint-angle messages (beacon 20/s fell
to 2/s during glides). docksim `SCEN=drone DOCKSIDE=top JLAG=0.15` reproduces the
old loop and docks with the fix.

Docked means both sides say so (2026-12-13): the drone is DOCKED only while
its connector's `getConnectedName` reports a partner (it boots PARKED, and
drops back to PARKED 1 s after the latch goes), and the station shows DOCKED
and allows `launch` only when that is true and the arm's beat reports
`holding`. A docking connector locks only while it is redstone-powered at both
ends (Simulated: `updateState` needs `powered`; losing power undocks), so the
drone's connector needs its own relay (`connRelay`, `drone setup` step 4). The
drone powers it while DOCKED / PRELAUNCH / DOCKHOLD / LATCHED, when the arm
sends `cl6_dock arm`, or by hand (`conn on|off|auto`). Docking by hand: station
`dock` with the drone PARKED → arm `dock drone keep` tracks the drone's beacon
like any ship → move the drone into reach, belly toward the arm → both
connectors arm when lined up → latch → done when both confirm.

### 11.3 Offline tests

| test | command (from drone-v1/tools/sim) | result |
|---|---|---|
| controller scenarios (hover, kick, translate, yaw, cruise, turn, wrong model + learning, 3 engines, unseen flameout) | `py -I runlua.py ctltest.lua all` (`MODEL=<file>`, `COMX/COMY` to vary) | v6: 10/11, hover kick recovery at its limit (1.54 vs 1.5) |
| the real drone.lua, closed loop: boots PARKED (launch refused), latch → DOCKED + connector relay on, setdock, launch, hold, goto, 4 engines lost (stressometer), low fuel -> RTH, dock hold, latch, spin-down | `py -I runlua.py dronetest.lua [v]` | all pass, never overstressed (peak 85%) |
| `drone setup` against fake v6 hardware (RSCs, clutch relays, springs that spring back) | `py -I runlua.py setuptest.lua [v]` | all pass |
| station: recover plans the spot with the arm (dockplan pre), drone takes the arm's spot (dockat), a failed try re-plans (avoid) and docks on try 2; launch refused while PARKED, dock by hand, header DOCKED only when both confirm, launch / goto / recover / replay against scripted drone + arm | `py -I runlua.py stationtest.lua [show]` | all pass |
| arm kept dock + station release | `py -I tools/sim/docksim.py . "dock ship nocal keep" SCEN=ship REPORT=1 REPORT_DELAY=0.5 RELEASE_AT=25` (6dof-v2/src/master) | latched, held, released, backed out |
| arm regression | `py -I tools/checkall.py` (6dof-v2/src/master) | 10/16, the same 6 failures as before these changes |

### 11.4 First flight checklist

1. Props assembled with blades; the docking connector cabled back (11.1e) and
   given its own redstone relay touching only the connector (it must be powered to
   lock). Fuel in the barrels.
   Then check the real COM with `balance`.
2. `tools/deploy.py` (drone, station); on the drone run `drone setup` (pairs props,
   prop + elevon clutch relays, springs, sensors, connector), then `drone`; `power`
   must show the stressometer's capacity and a fuel time.
3. Station `dock`, then move the drone into the arm's reach by hand: the arm
   docks it and keeps hold; the header shows DOCKED once both confirm. On the
   drone (or station), `setdock`.
4. `bench props`, `bench elevons` (signs and thrust scale; written to drone.cfg).
5. Short hops over water: `launch`, `hold`, `descend`/`kill`; then `recover`.

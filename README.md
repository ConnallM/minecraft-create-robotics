# Minecraft Robotics

This is a general repository for **Minecraft robotics projects**: robots
built from survival-buildable blocks, using Create kinetics for motion,
Create: Aeronautics for jointed physics bodies, and CC:Tweaked computers for
control, kinematics and planning. It starts with two robot arms and is meant
to grow with more projects over time.

Each project lives in its own folder, with its own README, schematic,
programs and demo datapack. Start with the project's README.

| Project | What it is |
|---|---|
| [6dof-v1](6dof-v1/) | The first six-axis arm (61 blocks tall). Sequenced gearshifts drive each joint by commanded angle, with full position and orientation IK, square/circle/axes/pick-and-place/dance demos and airship docking. |
| [6dof-v2](6dof-v2/) | A faster and more precise six-axis arm (about 33 blocks tall, every joint in a 3×3×3 module). Each joint has a speed controller and a clutch, runs a closed loop on the swivel bearing's own angle, and is geared 1:4. It lands within 0.1° per joint, repeats a pose within about 0.03 blocks and traces continuous paths smoothly. It docks with and tows airships, ferries players between platforms, and folds flat to rest. |
| [drone-v1](drone-v1/) | *(design phase)* A tail-sitter winged drone launched and caught by the 6dof-v2 arm: GPS missions with optical and radar obstacle avoidance, hover handoff to the arm's docking connector, and a station monitor showing planned, predicted and actual paths. |

## Common requirements

Minecraft **1.21.1 / NeoForge**, [CC:Tweaked](https://modrinth.com/mod/cc-tweaked),
[Create](https://modrinth.com/mod/create) 6.0.x,
[Create: Aeronautics](https://modrinth.com/mod/create-aeronautics) (bundled 1.3.0,
which provides the swivel bearings), Sable and cc_sable. Each project lists
anything extra it needs.

## Adding a project

Make a new top-level folder named after it (for example `crane-v1/`), give it
a README, and add a row to the table above. The existing projects use this
layout inside their folder; reuse whatever fits:

```
README.md     what it is, how to build it, how to run it
schematics/   .nbt exports for printing with a schematicannon
src/          the ComputerCraft programs, one folder per computer role
datapack/     marker blocks / test fixtures, placed with /function
docs/ media/  extra notes, images and videos
```

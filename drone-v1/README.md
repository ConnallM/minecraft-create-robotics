# drone-v1: tail-sitter drone docked by the 6dof-v2 arm

**Status: design phase.** Nothing is built yet. Read
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the hardware and software plan.

A winged tail-sitter (hovers nose up, flies like a plane) that the
[6dof-v2](../6dof-v2/) arm launches and catches. It is inspired by Skydio's
Lightrunner and Megadock. The drone flies GPS missions, avoids terrain with
optical sensors and other ships with radar, then hovers by the arm, which latches
a docking connector on its belly. A new station computer with a monitor plans
missions and shows the planned, predicted and actual paths, obstacles and the
docking alignment.

## Layout

```
README.md
docs/ARCHITECTURE.md   requirements, physics findings, hardware + software design
deploy.manifest        which files each drone-side computer gets (incl. shared 6dof-v2 files)
src/drone/             (planned) flight computer
src/station/           (planned) master terminal + monitor
tools/                 (planned) dronemodel.py, sim/, mergelogs.py, deploy.py
schematics/            (planned) the airframe
```

## Sharing code with 6dof-v2

The drone **references** the arm's code. It doesn't copy it:

- Shared modules (`datalog.lua`, `ui.lua`, logging style) stay in
  `6dof-v2/src/`. [deploy.manifest](deploy.manifest) lists them by repo path,
  and `tools/deploy.py` copies them onto the drone/station computers along with
  the drone's own files. There's one source of truth and no git submodules.
- Arm-side changes the drone needs (a `drone` dock target, a network command
  channel, launch release) are made **in place** in `6dof-v2/src/master/`, on
  the same branch, so the arm and drone always match.
- If a shared module starts to diverge, it moves to a top-level `common/`
  folder that both projects reference.

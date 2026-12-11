"""Check every clutch-arm program against the CURRENT arm model, offline.

    py -I tools/checkall.py            (run from computer 89's folder; needs: pip install lupa)

Run this after any change to the arm (new schematic -> armmodel.lua), the
markers / platforms, or the code. Each check runs the real clarm.lua in a
simulated CC world (tools/sim/docksim.py: simulated joints that follow their
commands exactly, a scripted ship beacon) - so it catches geometry problems
(unreachable, collisions, bad plans), crashes and logic errors, not the
physics. Uses the same obstacles.cfg as the game. Prints a pass/fail table.
"""
import os, re, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SIM = os.path.join(HERE, "sim", "docksim.py")
PY = sys.executable


def platforms_on():
    try:
        s = open(os.path.join(ROOT, "obstacles.cfg")).read()
        return not re.search(r"platforms\s*=\s*false", s)
    except OSError:
        return True


# name, clarm commands, extra sim settings, how to judge it
CHECKS = [
    ("joint demo",      ["demo"],                       [],                                  ("text", r"Demo complete")),
    ("points",          ["points"],                     [],                                  ("points", None)),
    ("trace circle",    ["trace circle"],               [],                                  ("text", r"Trace circle done")),
    ("trace square",    ["trace square"],               [],                                  ("text", r"Trace square done")),
    ("ride tip",        ["ride tip 2"],                 [],                                  ("text", r"Ride over")),
    ("ride face",       ["ride face 2"],                [],                                  ("text", r"Ride over")),
    ("dance",           ["dance 8"],                    [],                                  ("traj", None)),
    ("dock + tow ship", ["dock ship nocal tow ~2 ~1 ~-3"], ["SCEN=ship", "REPORT=1", "REPORT_DELAY=0.5", "QUIT_AT=200"],
                                                                                             ("log", r"DOCK tow ok=true home=true")),
    ("dock cube",       ["dock cube nocal"],            ["SCEN=circle", "REPORT=1", "REPORT_DELAY=0.5", "QUIT_AT=40"],
                                                                                             ("log", r"DOCKSUM n=1")),
    ("home (= rest)",   ["j 2 30", "home"],             [],                                  ("text", r"Home: resting")),
    ("dock pose -> home", ["pose -96 -90 -121 -82 -91 -32", "home"], [],                       ("log", r"REST fold direct")),
    ("rest -> points",  ["home", "points"],             [],                                  ("points", None)),
    ("rest -> dock+tow", ["home", "dock ship nocal tow ~2 ~1 ~-3"], ["SCEN=ship", "REPORT=1", "REPORT_DELAY=0.5", "QUIT_AT=320"],
                                                                                             ("log", r"DOCK tow ok=true home=true[\s\S]*REST after task[\s\S]*REST fold path")),
    ("points -> rest",  ["points"],                     [],                                  ("log", r"REST after task[\s\S]*REST fold path")),
]


def run(check):
    name, cmds, extra, judge = check
    t0 = time.time()
    try:
        out = subprocess.run([PY, SIM, ROOT] + cmds + extra, cwd=ROOT, capture_output=True, text=True, timeout=1500).stdout
    except subprocess.TimeoutExpired:
        return name, False, "timed out", time.time() - t0
    screen = [l[1:-1].strip() for l in out.splitlines() if l.startswith("|") and l.endswith("|")]
    errors = [l for l in screen if l.startswith("! ")]
    err = re.search(r"^error: (.*)$", out, re.M)
    if err and err.group(1) not in ("none",) and "SIM TIME UP" not in err.group(1):
        return name, False, "crashed: " + err.group(1)[:150], time.time() - t0
    kind, pat = judge
    ok, why = False, ""
    if kind == "text":
        ok = any(re.search(pat, l) for l in screen)
    elif kind == "points":
        m = [re.search(r"Points: (\d+) of (\d+) touched", l) for l in screen]
        m = [x for x in m if x]
        if m:
            ok = m[-1].group(1) == m[-1].group(2)
            why = "%s of %s points" % (m[-1].group(1), m[-1].group(2))
    elif kind == "traj":
        m = re.search(r"trajectories sent: (\d+)", out)
        ok = bool(m and int(m.group(1)) > 0) and not errors
    elif kind == "log":
        ok = re.search(pat, out) is not None
    if not ok and not why:
        why = (errors[-1][2:] if errors else "didn't finish") [:150]
    return name, ok, why if ok is False else (why or "ok"), time.time() - t0


def main():
    checks = list(CHECKS)
    if platforms_on():
        checks.append(("ferry", ["ferry"], [], ("text", r"Ferry mode stopped")))
        # a rider: blue -> yellow -> blue (each trip must start where the last ended - no swing in between)
        checks.append(("ferry blue<->yellow", ["ferry blue"], ["FERRY_GO=yellow@100,blue@160", "QUIT_AT=220"],
                       ("log", r"FERRY blue -> yellow[\s\S]*FERRY yellow -> blue[\s\S]*REST fold")))
    t0 = time.time()
    with ThreadPoolExecutor(max_workers=min(8, len(checks))) as ex:
        results = list(ex.map(run, checks))
    width = max(len(r[0]) for r in results)
    bad = 0
    for name, ok, why, secs in results:
        bad += 0 if ok else 1
        print("%-*s  %s  %s" % (width, name, "PASS" if ok else "FAIL", why if not ok or why != "ok" else ""))
    if not platforms_on():
        print("%-*s  skip  platforms are turned off (obstacles.cfg)" % (width, "ferry"))
    print("%d/%d passed in %.0fs" % (len(results) - bad, len(results), time.time() - t0))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()

"""Merge the event logs of every computer into one timeline.

    py -I tools/mergelogs.py "<world folder>" [ids ...] [--since <minutes>] [--grep <text>]

Every program writes lines that start "<epoch ms> <WHO> ...": the drone
(drone.log, D), the station (station.log, S), the arm master (clarm.log, M), its
joints and end effector. This reads those logs (and their rotated .1 files) from
the given computers (default: every computer that has one), sorts them by time
and prints "hh:mm:ss.mmm  #id WHO ...".
"""
import datetime, glob, os, re, sys

LOGS = ("drone.log", "station.log", "clarm.log", "log.txt")
LINE = re.compile(r"^(\d{12,14}) (\S+) (.*)$")


def main():
    a = sys.argv[1:]
    if not a:
        print(__doc__)
        sys.exit(1)
    since, grep, ids, i = None, None, [], 1
    world = a[0]
    while i < len(a):
        if a[i] == "--since":
            since = float(a[i + 1]); i += 2
        elif a[i] == "--grep":
            grep = a[i + 1].lower(); i += 2
        else:
            ids.append(a[i]); i += 1
    base = os.path.join(world, "computercraft", "computer")
    comps = ids or sorted(os.listdir(base), key=lambda s: int(s) if s.isdigit() else 0)
    rows = []
    for c in comps:
        for name in LOGS:
            for p in glob.glob(os.path.join(base, c, name)) + glob.glob(os.path.join(base, c, name + ".1")):
                with open(p, encoding="utf-8", errors="replace") as f:
                    for line in f:
                        m = LINE.match(line.rstrip("\n"))
                        if m:
                            rows.append((int(m.group(1)), c, m.group(2), m.group(3)))
    if not rows:
        sys.exit("no log lines found")
    rows.sort(key=lambda r: r[0])
    if since:
        cut = rows[-1][0] - since * 60000
        rows = [r for r in rows if r[0] >= cut]
    for t, c, who, text in rows:
        if grep and grep not in text.lower() and grep != who.lower():
            continue
        ts = datetime.datetime.fromtimestamp(t / 1000).strftime("%H:%M:%S.%f")[:-3]
        print(f"{ts}  #{c:>3} {who:<3} {text}")


if __name__ == "__main__":
    main()

"""Copy the drone and station programs onto their computers in a world save.

    py -I tools/deploy.py "<world folder>" [role ...] [--dry-run]

Reads deploy.manifest (what each role gets) and deploy.ids (role -> computer id,
local and untracked, e.g. "drone 130"). Copies into
<world>/computercraft/computer/<id>/. Per-machine files (configs, logs, data/,
map.dat) are never touched. Reboot the computer in game afterwards.
"""
import glob, os, shutil, sys

here = os.path.dirname(os.path.abspath(__file__))
proj = os.path.dirname(here)
repo = os.path.dirname(proj)


def read_lines(p):
    with open(p, encoding="utf-8") as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if line:
                yield line.split()


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    dry = "--dry-run" in sys.argv
    if not args:
        print(__doc__)
        sys.exit(1)
    world, roles = args[0], set(args[1:])
    ids_path = os.path.join(proj, "deploy.ids")
    if not os.path.exists(ids_path):
        sys.exit("no deploy.ids next to deploy.manifest (lines like: drone 130)")
    ids = {w[0]: w[1] for w in read_lines(ids_path)}
    n = 0
    for w in read_lines(os.path.join(proj, "deploy.manifest")):
        role, src = w[0], w[1]
        rename = w[3] if len(w) >= 4 and w[2] == "->" else None
        if roles and role not in roles:
            continue
        if role not in ids:
            print(f"skip {role}: no id in deploy.ids")
            continue
        dest = os.path.join(world, "computercraft", "computer", ids[role])
        if not os.path.isdir(dest):
            sys.exit(f"{dest} doesn't exist - place the computer and type something on it first")
        files = sorted(glob.glob(os.path.join(repo, src)))
        if not files:
            print(f"WARNING: {src} matches nothing")
        for f in files:
            to = os.path.join(dest, rename or os.path.basename(f))
            print(f"{'would copy' if dry else 'copy'} {os.path.relpath(f, repo)} -> {role} {ids[role]}/{os.path.basename(to)}")
            if not dry:
                shutil.copyfile(f, to)
            n += 1
    print(f"{n} files{' (dry run)' if dry else ''}")


if __name__ == "__main__":
    main()

"""Build the Sable block-mass table (sable_mass.json) from the game's own data.

   python -I sablemass.py <mods dir> <out.json> [extra jars...]

Sable gives every block a mass through data files: data/<ns>/physics_block_properties/*.json
({"selector": "<block>" or "#<tag>", "properties": {"sable:mass": m}, "overrides": {"<state>": {...}},
"priority": p}) - mostly on its tag groups (#sable:super_light 0.25, #sable:light 0.5,
#sable:normal 1, #sable:heavy 2, #sable:super_heavy 4 = #c:storage_blocks ...). A block no rule
names weighs 1.0. This reads every jar in the mods folder (and the jars bundled inside them),
plus the extra jars given (the Minecraft version jar for the vanilla tags, NeoForge for c: tags),
resolves the tags and writes {block: {"mass": m, "states": {"type=double": m2, ..}}} for every
block a rule names. Run it again after adding or updating mods.
"""
import io, json, os, re, sys, zipfile

tags = {}        # "ns:path" -> {"values": [...], "remove": [...]}
rules = []       # (priority, order, selector, mass or None, {state: mass})


def entry_id(v):
    return v["id"] if isinstance(v, dict) else v


def read_zip(zf):
    for n in zf.namelist():
        if n.endswith(".jar"):
            try:
                read_zip(zipfile.ZipFile(io.BytesIO(zf.read(n))))
            except zipfile.BadZipFile:
                pass
            continue
        m = re.match(r"data/([^/]+)/tags/blocks?/(.+)\.json$", n)
        if m:
            try:
                j = json.loads(zf.read(n))
            except ValueError:
                continue
            tid = m.group(1) + ":" + m.group(2)
            t = tags.setdefault(tid, {"values": [], "remove": []})
            if j.get("replace"):
                t["values"] = []
            t["values"] += [entry_id(v) for v in j.get("values", [])]
            t["remove"] += [entry_id(v) for v in j.get("remove", [])]
            continue
        if re.match(r"data/[^/]+/physics_block_properties/.+\.json$", n):
            try:
                j = json.loads(zf.read(n))
            except ValueError:
                continue
            for r in (j if isinstance(j, list) else [j]):
                props = r.get("properties", {})
                states = {k: v["sable:mass"] for k, v in r.get("overrides", {}).items() if "sable:mass" in v}
                if "sable:mass" in props or states:
                    rules.append((r.get("priority", 1000), len(rules), r["selector"], props.get("sable:mass"), states))


def resolve(tid, seen=()):
    t = tags.get(tid)
    if not t or tid in seen:
        return set()
    out = set()
    for v in t["values"]:
        out |= resolve(v[1:], seen + (tid,)) if v.startswith("#") else {v}
    for v in t["remove"]:
        out -= resolve(v[1:], seen + (tid,)) if v.startswith("#") else {v}
    return out


def main():
    mods, out = sys.argv[1], sys.argv[2]
    jars = [os.path.join(mods, f) for f in sorted(os.listdir(mods)) if f.endswith(".jar")] + sys.argv[3:]
    for f in jars:
        read_zip(zipfile.ZipFile(f))
    table, src = {}, {}
    for pri, order, sel, mass, states in sorted(rules):          # low priority first, higher overwrite
        blocks = resolve(sel[1:]) if sel.startswith("#") else {sel}
        for b in blocks:
            e = table.setdefault(b, {"mass": 1.0, "states": {}})
            if mass is not None:
                if b in src and src[b][0] == pri and e["mass"] != mass:
                    print(f"note: {b} in {src[b][1]} ({e['mass']}) and {sel} ({mass}) at priority {pri}: {sel} wins")
                e["mass"] = mass
                e["states"] = {}
                src[b] = (pri, sel)
            e["states"].update(states)
    table = {b: e if e["states"] else {"mass": e["mass"]} for b, e in sorted(table.items())}
    with open(out, "w") as fh:
        json.dump({"_doc": "Sable block masses resolved from the installed mods by sablemass.py; "
                           "blocks not listed weigh 1.0", "blocks": table}, fh, indent=0, sort_keys=True)
    print(f"{len(jars)} jars, {len(tags)} block tags, {len(rules)} mass rules -> {len(table)} blocks in {out}")


if __name__ == "__main__":
    main()

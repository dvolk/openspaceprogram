#!/usr/bin/env python3
"""#1383's second instrument: WHICH part's cd is the ship actually paying with?

A drag law is worth the drag it can change, and the pass does not bill every hull part.
The union partition (#945) credits each strip of the ship's silhouette to the part with the
greatest `depth` (mount station plus its own extent along the flow) covering that strip, so
whether a part bills depends on the ARRANGEMENT, not on its shape. This asks the question by
differencing rather than by reading the code: hammer one part family's authored `drag_*` at a
time (x20) and watch what the sweep reports.

"FAMILY" means the def's `type`, not its name. The rows are labelled by type and the hammer
selects by type, and that is not cosmetic: `res/ships/tanker.json` is five `tank_r1.5h3`, a
capsule and an engine -- it contains no def called `fuel_tank` at all, though its bill is 96.7%
fuel_tank-family. A hand-written `--parts` mutant that edits only the def named after the family
changes nothing on that hull, and prints an unchanged column rather than an error.

Do NOT read "family" as "one set of anchors", though. Four families are uniform at the subsonic
level -- 11 fuel_tank at 1.00/1.10/1.00, 4 decoupler at 1.10/0.90/1.10, 6 adapter at
0.90/1.00/0.90, 2 nose_cone at 0.15/0.90/1.10 (checked 2026-12-03, all 86 defs / 32 types) -- but
`capsule` is not: four defs at 0.35/0.80/1.30 and `capsule_cyl_r1h2` at 1.00/0.90/1.00. Scanning the
`*_sup` keys too, `capsule`, `jet` and `nose_cone` each split inside their own family. So a family
hammer multiplies *different* numbers for those three, and the printed share is still labelled as
one family's cd. Read a family row as "all defs of this type", not as "one constant".

The bill has TWO lines of action and both are reported:

  CdA      D/q, the along-flow force -- partCd's blend of drag_forward/side/backward
  SideCdA  the #947 crossflow normal force, `sideStripCdA` = 4 hz (hy|dx| + hx|dy|), which
           is the one place in the shipped law where a part's LENGTH already enters linearly
  BodyCdA  the hull's own normal force from body_lift (#1097), reported so a zero there is
           visible rather than assumed

If a family's cd contributes a share `s` of a column, x20 adds 19 s, so

    share = pct_change / (100 x (K - 1))        (K = 20 here, so pct / 1900)

That arithmetic is exact because the axial bill is affine in each def's three anchors --
`partCd` is a convex blend, `regimeMix` joins linearly, the strip winner depends only on
geometry, and `waveCd` is surface-only and zero below M 0.75. So the ALL-hull row matching
the sum of the hull rows is a LINEARITY PIN, not evidence about overlap: the partition
already holds by construction (drag.h says so), and the check can only fire on a tool bug.
Terms with no cd at all -- induced drag, and above M 0.75 the wave and `*_sup` anchors --
are outside what any cd hammer can move, so the tool prints the residual instead of
pretending the shares close on the whole bill.

Beside each share sits the fineness of the defs THIS hull actually uses for that family, and
the family's span across the whole catalogue. They differ, and a law of lr cares which one is
being asked about.

  make aero-faceprobe            # only for the lr columns; the sweeps need ./osp
  python3 utils/aero_who_pays.py [res/ships/x.json ...]

Posed sweep: `CdA` is the bill at the ASKED angle, not a flown polar (the sweep header says
the hull is not holding these angles; e2e/aoa_polar.py is the flown one).
"""
import glob, json, os, re, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HAMMER = 20.0
ALPHAS = "-8,-4,0,4,8"
CD_KEYS = ("drag_forward", "drag_side", "drag_backward")
WANT_COLS = ("alpha_ask", "CdA", "SideCdA", "BodyCdA", "Induced")


def probe_path():
    """The face probe, wherever this machine's ARCHDIR put it (Makefile: BUILDROOT/OSTOK/
    MARCH_TOK/MTUNE_TOK -- hardcoding linux-v2-znver3 breaks any other build)."""
    hits = sorted(glob.glob(os.path.join(ROOT, "build", "*", "tools", "aero_faceprobe")))
    return hits[0] if hits else None


def catalogue():
    doc = json.load(open(os.path.join(ROOT, "res/data/parts.json")))
    return doc["parts"] if isinstance(doc, dict) else doc


def is_hull(p):
    return not (p.get("lift_area") or p.get("control_area"))


CAT = catalogue()
BYNAME = {p["name"]: p for p in CAT}

# lr per catalogue def, cached; the per-type spans are computed where they are printed.
LR_CACHE = {}


def lr_of_def(name, probe):
    if name in LR_CACHE:
        return LR_CACHE[name]
    out = subprocess.run([probe, "--part", name], capture_output=True, text=True,
                         cwd=ROOT).stdout
    m = re.search(r"shape lr ([-\d.]+)", out)
    LR_CACHE[name] = float(m.group(1)) if m else None
    return LR_CACHE[name]


def sweep(ship, parts_path, tag):
    """One posed sweep. The CSV is removed first and the return code is checked: a stale
    file from another ship's run reads as a plausible number, which is the one failure
    mode that would put wrong figures on the record."""
    out = os.path.join(ROOT, "tmp", "whopays_%s.csv" % tag)
    if os.path.exists(out):
        os.remove(out)
    cmd = ["./osp", "--startship", "%s,%s,Kerbin,flying-cruise" % (tag, ship),
           "--aero-sweep", "--sweep-alt=8500", "--sweep-mach=0.3",
           "--sweep-alpha=" + ALPHAS, "--sweep-out", out, "--no-paint"]
    if parts_path:
        cmd += ["--parts", parts_path]
    try:
        r = subprocess.run(cmd, cwd=ROOT, capture_output=True, timeout=600,
                           env=dict(os.environ, SDL_VIDEODRIVER="offscreen"))
    except subprocess.TimeoutExpired:
        sys.exit("%s: osp timed out" % tag)
    if not os.path.exists(out):
        sys.exit("%s: sweep wrote nothing (rc %d): %s"
                 % (tag, r.returncode, r.stderr.decode()[-300:]))
    idx, grid = None, {}
    for line in open(out):
        if line.startswith("#"):
            continue
        t = line.rstrip().split(",")
        if t[0] == "mach":
            idx = {name: i for i, name in enumerate(t)}
            missing = [c for c in WANT_COLS if c not in idx]
            if missing:
                sys.exit("%s: sweep CSV has no column(s) %s -- the writer reordered"
                         % (tag, missing))
            continue
        if idx is None:
            continue
        try:
            a = float(t[idx["alpha_ask"]])
        except ValueError:
            continue
        row = {}
        for c in ("CdA", "SideCdA", "BodyCdA", "Induced"):
            try:
                row[c] = float(t[idx[c]])
            except ValueError:
                row[c] = None          # the writer's own dash: not usable, not zero
        grid[a] = row
    return grid


def hammered_cat(pred, out):
    """The shipped catalogue with pred(def)-selected drag_* multiplied by HAMMER."""
    cat = json.load(open(os.path.join(ROOT, "res/data/parts.json")))
    hit = 0
    for p in (cat["parts"] if isinstance(cat, dict) else cat):
        if not pred(p):
            continue
        for k in CD_KEYS:
            if p.get(k) is not None:
                p[k] = p[k] * HAMMER
        hit += 1
    json.dump(cat, open(out, "w"), indent=1)
    return hit


def ship_types(ship_path):
    names = [pt.get("part") or pt.get("name") for pt in
             json.load(open(os.path.join(ROOT, ship_path)))["parts"]]
    types = {}
    for n in names:
        d = BYNAME.get(n)
        if d is None:
            continue
        types.setdefault(d.get("type", "?"), []).append(n)
    return types


def share(base, hammered, col, a):
    b, h = base.get(a), hammered.get(a)
    if not b or b[col] is None or b[col] == 0.0 or not h or h[col] is None:
        return None
    return 100.0 * (h[col] - b[col]) / b[col] / (HAMMER - 1.0)


def fmt(v):
    return "%6.1f" % v if v is not None else "     -"


probe = probe_path()
ships = [a for a in sys.argv[1:]] or ["res/ships/heavy_asp.json", "res/ships/xr2.json",
                                      "res/ships/tanker.json", "res/ships/ranger.json",
                                      "res/ships/heavy_two.json", "res/ships/skiff_trim.json"]
alphas = [float(a) for a in ALPHAS.split(",")]

for ship in ships:
    if not os.path.exists(ship):
        sys.exit("no such ship: %s (paths are repo-relative)" % ship)
    slug = os.path.basename(ship).replace(".json", "")
    types = ship_types(ship)
    base = sweep(ship, None, "%s_base" % slug)
    print("\n%s  (%d parts, %d types)" % (ship, sum(len(v) for v in types.values()),
                                          len(types)))
    cols = " ".join("%6s" % ("a%+d" % a) for a in alphas)
    print("  %-4s %-16s %-13s %-13s %-25s | %s" %
          ("kind", "type", "lr this hull", "lr catalogue", "CdA (axial) share",
           "SideCdA (crossflow) share"))
    print("  %-4s %-16s %-13s %-13s %-25s | %s" % ("", "", "", "", cols, cols))
    hull_acc = {a: 0.0 for a in alphas}
    surf_acc = {a: 0.0 for a in alphas}
    mixed = []
    for t, members in sorted(types.items(), key=lambda kv: -len(kv[1])):
        out = os.path.join(ROOT, "tmp", "whopays_cat_%s_%s.json" % (slug, t))
        hammered_cat(lambda p: p.get("type") == t, out)
        g = sweep(ship, out, "%s_%s" % (slug, t))
        # H = all hull defs of the type, S = all lifting/steering surfaces, M = mixed. A
        # surface bills its own profile/induced row, so its share is real but not part of
        # the union's hull bill the ALL row accounts for.
        hulls = sum(1 for m in members if is_hull(BYNAME.get(m, {})))
        kind = "S" if hulls == 0 else ("H" if hulls == len(members) else "M")
        if kind == "M":
            mixed.append(t)
        else:
            for a in alphas:
                s = share(base, g, "CdA", a)
                if s is not None:
                    (surf_acc if kind == "S" else hull_acc)[a] += s
        # Fineness: what THIS hull uses, and what the family spans catalogue-wide. No
        # spans/flat tag: a ratio threshold is not a physics statement, and lr 0.50->0.74
        # (50% longer relative to width) printed as "flat" would be a lie either way.
        def rng(names):
            vals = [lr_of_def(n, probe) for n in sorted(set(names))] if probe else []
            vals = [v for v in vals if v is not None]
            if not vals:
                return "      --     "
            return "%6.2f..%-6.2f" % (min(vals), max(vals))
        # A family with no mesh is skipped by the pass entirely (vehicle.cpp: hullVerts
        # empty), so its 0.0 share means "never in the bill", which is a different fact
        # from "in the bill and credited nothing by the union".
        nomesh = all(not BYNAME.get(m, {}).get("mesh") for m in members)
        anchorless = all(all(BYNAME.get(m, {}).get(k) is None for k in CD_KEYS)
                         for m in members)
        note = "  no mesh: not in the pass at all" if nomesh else (
               "  no drag_* anchors" if anchorless else "")
        print("  %s %-16s %-13s %-13s " % (kind, t + ("*" if nomesh else ""),
                                           rng(members), rng([p["name"] for p in CAT
                                                              if p.get("type") == t])) +
              " ".join(fmt(share(base, g, "CdA", a)) for a in alphas) +
              "  | " + " ".join(fmt(share(base, g, "SideCdA", a)) for a in alphas) + note)

    # Every hull def at once. This pins the linearity of the axial bill; it cannot detect
    # an overlap, because the partition is disjoint by construction (drag.h, #945).
    allh = os.path.join(ROOT, "tmp", "whopays_cat_%s_ALL.json" % slug)
    hammered_cat(is_hull, allh)
    g = sweep(ship, allh, "%s_ALL" % slug)
    print("  %s %-16s %-13s %-13s " % ("H", "ALL hull defs x20", "", "") +
          " ".join(fmt(share(base, g, "CdA", a)) for a in alphas) +
          "  | " + " ".join(fmt(share(base, g, "SideCdA", a)) for a in alphas))
    print("  hull rows vs that row: " +
          "  ".join("a%+d %.0f/%.0f" % (a, hull_acc[a], share(base, g, "CdA", a) or 0.0)
                    for a in alphas))
    # What no cd hammer can reach, named rather than left as an unexplained remainder.
    print("  not priceable by cd (base rows): induced " +
          "  ".join("%.2f" % (base[a]["Induced"] if base.get(a) and
                              base[a]["Induced"] is not None else 0.0) for a in alphas) +
          "   surfaces " + "  ".join("%.0f%%" % surf_acc[a] for a in alphas) +
          ("   (in neither sum: %s)" % ", ".join(mixed) if mixed else ""))

if not probe:
    print("\nno aero_faceprobe found under build/*/tools/ -- the lr columns are blank;"
          " run `make aero-faceprobe`")

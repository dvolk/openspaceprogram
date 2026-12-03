#!/usr/bin/env python3
"""#1383's second instrument: WHICH part's cd is the ship actually paying with?

A drag law is worth the drag it can change, and the pass does not bill every hull part.
The union partition (#945) credits each strip of the ship's silhouette to the upwind-most
part that reaches it, so most hull parts bill nothing head-on at all -- they are behind
something. This asks the question by differencing, not by reading the code: hammer one
part family's authored `drag_*` at a time (x20) and watch the sweep's `CdA`. A family that
does not move `CdA` is not in the bill at that angle, whatever its anchors say.

If a family's cd contributes a share `s` of the shipped bill, x20 adds 19 s, so

    share = pct_change / (100 x (K - 1))        (K = 20 here, so pct / 1900)

and the shares over all families must sum to 1 -- the "all hull defs" row is that check,
and the tool says so out loud if they do not.

Why it is beside the fineness ratio: `utils/aero_fineness.py` measures how far each
family's fineness (l/d along the part's own axis) SPANS; this measures how much each
family's cd is WORTH. A law of l/d only pays where both are large, and the catalogue turns
out to put them in different families.

  make aero-faceprobe            # only for the lr column; the sweeps need ./osp
  python3 utils/aero_who_pays.py [res/ships/x.json ...]

Writes throwaway catalogues under tmp/ (gitignored). Posed sweep, so `CdA` is the bill at
the asked angle -- see the sweep header, and e2e/aoa_polar.py for the flown one.
"""
import json, math, os, re, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROBE = "build/linux-v2-znver3/tools/aero_faceprobe"
HAMMER = 20.0
ALPHAS = "-8,-4,0,4,8"
CD_KEYS = ("drag_forward", "drag_side", "drag_backward")
CDA, BODYCDA = 15, 25


def catalogue():
    doc = json.load(open(os.path.join(ROOT, "res/data/parts.json")))
    return doc["parts"] if isinstance(doc, dict) else doc


def is_hull(p):
    return not (p.get("lift_area") or p.get("control_area"))


def lr_of_def(name):
    """Fineness from the face probe: ax along the part's +Z over its widest transverse
    extent. Slow (it re-hulls the mesh), so only for the types in the ships asked about."""
    out = subprocess.run([PROBE, "--part", name], capture_output=True, text=True,
                         cwd=ROOT).stdout
    m = re.search(r"shape lr ([-\d.]+)", out)
    return float(m.group(1)) if m else None


def sweep(ship, parts_path, tag):
    out = os.path.join(ROOT, "tmp/whopays_%s.csv" % tag)
    cmd = ["./osp", "--startship", "%s,%s,Kerbin,flying-cruise" % (tag, ship),
           "--aero-sweep", "--sweep-alt=8500", "--sweep-mach=0.3",
           "--sweep-alpha=" + ALPHAS, "--sweep-out", out, "--no-paint"]
    if parts_path:
        cmd += ["--parts", parts_path]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, timeout=600,
                       env=dict(os.environ, SDL_VIDEODRIVER="offscreen"))
    if not os.path.exists(out):
        sys.exit("%s: sweep produced nothing: %s" % (tag, r.stderr.decode()[-300:]))
    grid = {}
    for line in open(out):
        if line.startswith("#"):
            continue
        t = line.rstrip().split(",")
        if len(t) <= CDA or t[1] == "alpha_ask":
            continue
        try:
            grid[float(t[1])] = float(t[CDA])
        except ValueError:
            continue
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
                p[k] = round(p[k] * HAMMER, 4)
        hit += 1
    json.dump(cat, open(out, "w"), indent=1)
    return hit


def ship_types(ship_path):
    names = [pt.get("part") or pt.get("name") for pt in
             json.load(open(os.path.join(ROOT, ship_path)))["parts"]]
    byname = {p["name"]: p for p in catalogue()}
    types = {}
    for n in names:
        d = byname.get(n)
        if d is None:
            continue
        types.setdefault(d.get("type", "?"), []).append(n)
    return types


ships = [a for a in sys.argv[1:]] or ["res/ships/heavy_asp.json", "res/ships/xr2.json",
                                      "res/ships/tanker.json", "res/ships/skiff_trim.json"]
alphas = [float(a) for a in ALPHAS.split(",")]
BYNAME = {p["name"]: p for p in catalogue()}

for ship in ships:
    path = ship if ship.startswith("res/") else "res/ships/%s.json" % ship
    types = ship_types(path)
    base = sweep(path, None, "base")
    print("\n%s  (%d parts, %d types)" % (path, sum(len(v) for v in types.values()),
                                          len(types)))
    head = "  %-16s %5s %7s  " % ("type", "n", "lr")
    head += " ".join("%6s" % ("a%+d" % a) for a in alphas)
    print(head + "   whose cd is the bill (share of shipped CdA)")
    lrs = {}
    hull_acc = {a: 0.0 for a in alphas}
    surf_acc = {a: 0.0 for a in alphas}
    mixed = []
    for t, members in sorted(types.items(), key=lambda kv: -len(kv[1])):
        out = os.path.join(ROOT, "tmp/whopays_cat_%s.json" % t)
        n = hammered_cat(lambda p: p.get("type") == t, out)
        g = sweep(path, out, t)
        share = {}
        for a in alphas:
            if a in base and a in g and base[a] > 0.0:
                share[a] = 100.0 * (g[a] - base[a]) / base[a] / (HAMMER - 1.0)
            else:
                share[a] = float("nan")
        # A lifting or steering surface bills its own profile/induced row, so its share is
        # real but is not part of the union's hull bill the ALL row accounts for. A type can
        # mix the two (rcs is both a box and a control puck), so the kind is per type.
        hulls = sum(1 for m in members if is_hull(BYNAME.get(m, {})))
        surf = hulls == 0
        kind = "S" if surf else ("H" if hulls == len(members) else "M")
        if kind == "M":
            mixed.append(t)
        for a in alphas:
            if kind == "H":
                hull_acc[a] += share[a]
            elif kind == "S":
                surf_acc[a] += share[a]
        if t not in lrs:
            vals = [lr_of_def(m) for m in members]
            vals = [v for v in vals if v is not None]
            lrs[t] = (min(vals), max(vals)) if vals else (float("nan"),) * 2
        lo, hi = lrs[t]
        span = "spans" if hi > lo * 1.5 else "flat"
        print("  %s %-15s %5d %s %s " % (kind, t, len(members),
                                         ("%4.2f..%-4.2f" % (lo, hi)) if lo == lo else "  --  ",
                                         span) +
              " ".join("%6.1f" % share[a] for a in alphas))
    # The check: every hull def at once must account for the whole bill, because the
    # axial term is linear in cd and the union splits the silhouette without overlap.
    allh = os.path.join(ROOT, "tmp/whopays_cat_ALL.json")
    hammered_cat(is_hull, allh)
    g = sweep(path, allh, "ALL")
    tot = {}
    for a in alphas:
        tot[a] = 100.0 * (g[a] - base[a]) / base[a] / (HAMMER - 1.0) if base[a] else 0.0
    print("  %s %-15s %5s %11s %5s " % ("H", "ALL hull defs x20", "", "", "") +
          " ".join("%6.1f" % tot[a] for a in alphas))
    print("  H sums to that row (the union splits the silhouette without overlap): " +
          "  ".join("a%+d %.0f%%/%.0f%%" % (a, hull_acc[a], tot[a]) for a in alphas))
    print("  surfaces on top of the hull bill: " +
          "  ".join("a%+d %.0f%%" % (a, surf_acc[a]) for a in alphas) +
          ("  <- in neither sum: %s mixes hull and surface defs" % ", ".join(mixed)
           if mixed else ""))

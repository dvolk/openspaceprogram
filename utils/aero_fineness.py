#!/usr/bin/env python3
"""#1383's instrument: what the repo can actually SAY about a hull's subsonic lift and
drag, per def, before anyone authors a number.

Two instruments exist in-tree and each bounds body_lift from one side:

  * the Newtonian face integral (`make aero-faceprobe`, its lift column) -- a SUPERSONIC
    model. Its sign is trustworthy (findings/06: 57 flat-fronted defs negative, 9 pointed
    positive) and its magnitude is not, because it prices the front cap, not the section.
  * the pair ceiling, body_lift <= 1.05 x 2 sqrt(cdSide x cdForward) -- what the shipped
    gate enforces (tests/test_aerosweep.cpp::test_the_lifting_body_pair_is_fitted). It
    asks only "does this glide better than a flat plate can", so it is widest for the
    bluntest parts.

Plus one theory end that needs no measurement at all: slender-body theory puts the normal
force of a CLOSED, POINTED body of revolution at 2 per radian per maximum frontal area,
and that is an upper limit for anything at subsonic speed, not a value to take.

This script puts all three beside the two shape numbers the law would be a function of --
fineness ratio and bluntness -- and prints which constraint actually binds. It authores
nothing. Run from the repo root:

  make aero-faceprobe
  python3 utils/aero_fineness.py
"""
import glob, json, math, re, subprocess, sys

# ARCHDIR is build/<OS>-<march>-<tune> (Makefile), so a hardcoded linux-v2-znver3 is a
# claim about this machine's flags, not about the repo.
HITS = sorted(glob.glob("build/*/tools/aero_faceprobe"))
if not HITS:
    sys.exit("no aero_faceprobe under build/*/tools/ -- run `make aero-faceprobe` first")
PROBE = HITS[0]
CAT = "res/data/parts.json"
SLENDER_LIMIT = 2.0   # per radian, per maximum frontal area: slender-body theory's closed
                      # pointed body. An upper end, not an authorable value.

cat = json.load(open(CAT))
defs = cat["parts"] if isinstance(cat, dict) else cat
hull = [p for p in defs if not (p.get("lift_area") or p.get("control_area"))]

rows = []
for p in hull:
    if not p.get("mesh"):
        continue
    out = subprocess.run([PROBE, "--part", p["name"]], capture_output=True,
                         text=True, cwd=".").stdout
    lr = re.search(r"shape lr ([-\d.]+)  \(ax ([-\d.]+) x wide ([-\d.]+) x thin ([-\d.]+) m; wide/thin ([-\d.]+)\)", out)
    ncd = re.search(r"fwd  \(flow -> -Z\).*?Newtonian Cd ([-\d.]+)", out)
    m = re.search(r"cl = ([-+\d.]+) ([-+\d.]+) x alpha", out)
    if not (lr and ncd and m):
        print("%s: probe gave no shape/lift line" % p["name"], file=sys.stderr)
        continue
    ax, wide, thin, wt = (float(lr.group(i)) for i in (2, 3, 4, 5))
    cds, cdf = p.get("drag_side", 0.0), p.get("drag_forward", 0.0)
    # Two kinds of shape live in one `hull` bucket, and they are not the same question.
    # A SLAB (wide >> thin, chord along the part's own +Z) has a fineness that is
    # thickness/chord, with its span as an aspect ratio -- that is what `liftbody` is
    # (ax 2.2 chord, wide 4.0 span, thin 0.6 thick -> t/c 0.27, AR 1.82). Everything else
    # is a BODY: its fineness is lr and its lift hinges on whether the front is a wall or
    # a shoulder. One function of lr cannot price both, so the instrument labels which
    # question each def is asking. The label is a BOUNDING-BOX statement, not a claim that
    # the part works as a lifting section: `gear`/`gear_nose` pass it as a slab (0.70 x
    # 0.22) while behaving as a bluff disc, so count the label as "slab-shaped bbox".
    form = "slab" if (wt >= 3.0 and thin > 0.0 and ax >= thin) else "body"
    rows.append(dict(name=p["name"], fam=p["type"],
                     lr=float(lr.group(1)), ax=ax, wide=wide, thin=thin, wt=wt, form=form,
                     tc=(thin / ax if ax > 0 and form == "slab" else 0.0),
                     ar=(wide / ax if ax > 0 and form == "slab" else 0.0),
                     ncd=float(ncd.group(1)), slope=float(m.group(2)),
                     bl=p.get("body_lift", 0.0), cds=cds, cdf=cdf,
                     ceil=1.05 * 2.0 * math.sqrt(cds * cdf) if cds and cdf else 0.0))

print("%-24s %-15s %5s %6s %8s %9s %9s  %s" %
      ("def", "family", "lr", "NcdF", "Nslope", "auth bl", "ceiling", "what binds"))
for r in sorted(rows, key=lambda r: (r["fam"], -r["lr"])):
    blunt = r["ncd"] > 1.9
    if r["slope"] <= 0.0:
        # The integral refuses to lift it at all; the ceiling is irrelevant until a
        # subsonic model says otherwise.
        note = "physics: the only integral says it does not lift"
    elif r["ceil"] < min(r["slope"], SLENDER_LIMIT):
        note = "GATE: ceiling %.3f < slope %.3f" % (r["ceil"], r["slope"])
    else:
        note = "theory: slender limit %.1f" % SLENDER_LIMIT
    if r["form"] == "slab":
        note += "  [slab t/c %.2f AR %.2f]" % (r["tc"], r["ar"])
    print("%-24s %-15s %5.2f %6.3f %+8.3f %9s %9.3f  %s" %
          (r["name"], r["fam"], r["lr"], r["ncd"], r["slope"],
           "%.2f" % r["bl"] if r["bl"] else "--", r["ceil"], note))

def n(pred):
    return sum(1 for r in rows if pred(r))
print("\n%d hull defs with a mesh" % len(rows))
print("  flat front (NcdF > 1.9):        %d" % n(lambda r: r["ncd"] > 1.9))
print("  pointed   (NcdF < 0.5):          %d" % n(lambda r: r["ncd"] < 0.5))
print("  gate-bound (pointed, slope over ceiling): %d" %
      n(lambda r: r["slope"] > 0.0 and r["ceil"] < min(r["slope"], SLENDER_LIMIT)))
print("  lr range: %.2f .. %.2f" % (min(r["lr"] for r in rows), max(r["lr"] for r in rows)))
print("\n  shape KIND (wide/thin >= 3 and chord >= thin -> a slab-shaped bbox, else a body):")
for form in ("slab", "body"):
    v = [r for r in rows if r["form"] == form]
    if not v:
        continue
    print("    %-8s n=%2d  %s" % (form, len(v),
          " ".join(sorted({r["fam"] for r in v}))))
print("  -> a slab's fineness is t/c with span as AR; a body's is lr. Two questions,")
print("     one `hull` bucket. Any single lr law is silent about the slabs and vice")
print("     versa, which is what the shipped liftbody pair (#1107) hand-fits around.")

# The per-family view, because a family is what gets opted in and what the generator's
# BODY_LIFT_REFUSAL ledger refuses. lr spread inside a family is the whole argument for a
# function of lr rather than a constant per family: the catalogue keys cd by TYPE, so a
# 0.5 m tank and a 5 m tank bill the same cd today.
print("\nper family: lr spread, bluntness spread, and today's authored cd pair")
fams = {}
for r in rows:
    fams.setdefault(r["fam"], []).append(r)
for f, v in sorted(fams.items(), key=lambda kv: -len(kv[1])):
    lrs = sorted(x["lr"] for x in v)
    ncds = sorted(x["ncd"] for x in v)
    cd = sorted(set((x["cdf"], x["cds"]) for x in v))
    print("  %-16s n=%2d  lr %5.2f..%-5.2f  NcdF %5.3f..%-5.3f  cdF/cdS %s" %
          (f, len(v), lrs[0], lrs[-1], ncds[0], ncds[-1],
           " ".join("%.2f/%.2f" % c for c in cd)))

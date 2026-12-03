#!/usr/bin/env python3
# The signed Newtonian lift slope over every hull def in the catalogue, beside the
# body_lift ceiling finding 05 derives from the drag pair (#1141, R1 step 4).
#
# This is the tool behind findings/06. It does not compute anything the game does not
# already own: the slope comes from `make aero-faceprobe` (utils/aero_faceprobe.cpp,
# --part mode), the ceiling is the pair rule pinned by
# tests/test_aerosweep.cpp::test_the_lifting_body_pair_is_fitted, and the area columns
# come from res/data/parts.json. Run from the repo root:
#
#   make aero-faceprobe
#   python3 reports/aerodynamics-roadmap2026_12_02/findings/survey_lift_slope.py
#
# The probe re-hulls every mesh, so this takes about a minute for 74 defs.
import json, math, re, subprocess, sys

PROBE = "build/linux-v2-znver3/tools/aero_faceprobe"
CAT = "res/data/parts.json"

cat = json.load(open(CAT))
defs = cat["parts"] if isinstance(cat, dict) else cat
hull = [p for p in defs if not (p.get("lift_area") or p.get("control_area"))]

# Family by def name, not by any catalogue field -- there is no family key. Keys are
# prefixes, longest first, so battery_r2.25 lands in `battery`.
def family(name):
    for k in sorted({re.match(r"([a-z_]+?)(?:_r|\d|$)", n).group(1) for n in
                     (p["name"] for p in hull)}, key=len, reverse=True):
        if name == k or name.startswith(k + "_") or name.startswith(k):
            return k
    return "?"

rows = []
for p in hull:
    if not p.get("mesh"):
        rows.append((p["name"], family(p["name"]), None, None, None, 0.0, 0.0, 0.0))
        continue
    out = subprocess.run([PROBE, "--part", p["name"]], capture_output=True,
                         text=True, cwd=".").stdout
    m = re.search(r"cl = ([-+\d.]+) ([-+\d.]+) x alpha", out)
    cd = re.search(r"fwd  \(flow -> -Z\).*?Newtonian Cd ([-\d.]+)", out)
    if not m:
        print("%s: probe gave no lift line" % p["name"], file=sys.stderr)
        continue
    bias, slope = float(m.group(1)), float(m.group(2))
    cds, cdf = p.get("drag_side", 0.0), p.get("drag_forward", 0.0)
    rows.append((p["name"], family(p["name"]), float(cd.group(1)) if cd else None,
                 bias, slope, p.get("body_lift", 0.0), cds, cdf))

print("%-22s %-16s %7s %7s %8s %9s %9s" %
      ("def", "family", "NcdFwd", "bias", "slope", "authored", "ceiling"))
for name, fam, ncd, bias, slope, bl, cds, cdf in rows:
    ceil = 1.05 * 2.0 * math.sqrt(cds * cdf) if cds and cdf else None
    if ncd is None:
        print("%-22s %-16s  no mesh: nothing for the silhouette law to project" % (name, fam))
        continue
    print("%-22s %-16s %7.3f %+7.3f %+8.3f %9s %9s" %
          (name, fam, ncd, bias, slope,
           "%.2f" % bl if bl else "--", "%.3f" % ceil if ceil else "--"))

neg = [r for r in rows if r[4] is not None and r[4] < 0.0]
pos = [r for r in rows if r[4] is not None and r[4] > 0.0]
sl = sorted(r[4] for r in rows if r[4] is not None)
print("\n%d hull defs, %d with a mesh, %d slopes measured" %
      (len(hull), len([r for r in rows if r[2] is not None]), len(sl)))
print("negative slope: %d   positive: %d   median slope: %+.3f" %
      (len(neg), len(pos), sl[len(sl) // 2]))

# Per-family medians, so a family opt-in can be argued with one number.
fams = {}
for r in rows:
    if r[4] is not None:
        fams.setdefault(r[1], []).append(r[4])
print("\nfamily medians (signed slope per rad):")
for f, v in sorted(fams.items(), key=lambda kv: -len(kv[1])):
    v.sort()
    print("  %-20s n=%2d  median %+.3f  range [%+.3f, %+.3f]" %
          (f, len(v), v[len(v) // 2], v[0], v[-1]))

#!/usr/bin/env python3
"""How many authored strips a terrain change puts past the deck-step budget.

One boot per variant; every surface strip of one body is surveyed inside that
boot (--ground-line is repeatable), so the answer is cheap enough to ask while
iterating. It is the siting half of the terrain loop: the rig (utils/terrain_look.py)
prices what a change LOOKS like, this prices whether the shipped airfields still
load under it.

Reddened by: any mutation that raises near-field relief off an authored site. As a
worked baseline at what ships (band 400 m scaled by the map's roughness, capped at base
level, site margin 3000): shipped 43/80 surveyed headings past budget; delete the band
(--terrain-micro 0) and it is 24/80, delete the exemption (--terrain-relief-site 0) and
it is 63/80. Retuning the band's amplitude does NOT redden it: the site core is 1300 m,
wider than a 2000 m runway's farthest corner, so the whole deck sits at mask 0.

Tolerance: BUDGET defaults to 4.00 m, the same deck-step figure make test enforces
against a runway footprint (tests/test_buildings.cpp, #1496). It is NOT the same
measurement: this walks LINES through a site, not the deck's 60 m cross-track
footprint with its banks, so the absolute counts are looser than the suite's and
only the COMPARISON between variants is meaningful.

Blind to: the collision world (ray=, wheel=), a strip's real footprint, whether the
ground reads as ground, and any body whose sites are not in the system's tables.
"""
import argparse
import json
import os
import re
import subprocess
import sys


def sites_of(system, body):
    """world_buildings rows for BODY, inline and through *_files fragments."""
    doc = json.load(open(system))
    rows = list(doc.get("world_buildings", []))
    for frag in doc.get("world_buildings_files", []):
        sub = json.load(open(frag))
        rows += list(sub if isinstance(sub, list) else sub.get("world_buildings", []))
    return [(r["id"], float(r.get("heading_deg", 0.0)))
            for r in rows if r.get("body") == body and r.get("type") == "runway"]


def survey(osp, system, body, lines, extra, timeout):
    cmd = [osp, "--system", system, "--startship",
           f"racer,res/ships/racer.json,{body},pad", "--timeout", str(timeout)]
    for ln in lines:
        cmd += ["--ground-line", ln]
    cmd += extra
    out = subprocess.run(cmd, capture_output=True, text=True,
                         env=dict(os.environ, SDL_VIDEODRIVER="offscreen")).stdout
    groups, cur = [], []
    for line in out.splitlines():
        if line.startswith("[gline]"):
            m = re.search(r"ana=\s*([-+\d.]+)", line)
            if m:
                cur.append(float(m.group(1)))
        elif line.startswith("[glinesum]"):
            m = re.search(r"site=(\S+) az=([-+\d.]+)", line)
            if cur and m:
                groups.append((m.group(1), float(m.group(2)),
                               max(cur) - min(cur)))
            cur = []
    return groups


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--system", default="res/systems/solar_system.json")
    ap.add_argument("--body", default="Earth")
    ap.add_argument("--len", type=float, default=2000.0, metavar="M")
    ap.add_argument("--step", type=float, default=100.0, metavar="M")
    ap.add_argument("--headings", default="0,90,45,-45",
                    help="offsets from each strip's authored heading")
    ap.add_argument("--budget", type=float, default=4.00, metavar="M",
                    help="deck step a strip may have (make test's figure)")
    ap.add_argument("--timeout", type=float, default=6.0)
    ap.add_argument("--osp", default="./osp")
    ap.add_argument("--variant", action="append", default=[], metavar="FLAGS",
                    help="game flags for one arm, quoted, e.g. "
                         '"--terrain-micro 400 --terrain-rough 1000 0.15"')
    ns = ap.parse_args()

    sites = sites_of(ns.system, ns.body)
    if not sites:
        print(f"no runway-type sites for {ns.body} in {ns.system}")
        return 1
    offs = [float(o) for o in ns.headings.split(",")]
    lines = [f"{sid},0,{(hd + off) % 360:.1f},{ns.len:.0f},{ns.step:.0f}"
             for sid, hd in sites for off in offs]

    arms = [("shipped", [])] + [(v, v.split()) for v in ns.variant]
    print(f"{ns.body}: {len(sites)} strips x {len(offs)} headings, "
          f"{ns.len:.0f} m at {ns.step:.0f} m, budget {ns.budget:.2f} m of deck"
          f" step")
    base = None
    for label, extra in arms:
        g = survey(ns.osp, ns.system, ns.body, lines, extra, ns.timeout)
        if not g:
            print(f"  {label:<40} NO ROWS")
            return 1
        over = [x for x in g if x[2] > ns.budget]
        if base is None:
            base = len(over)
        worst = sorted(g, key=lambda x: -x[2])[:3]
        print(f"  {label:<40} over={len(over):3d}/{len(g):3d}"
              f"  worst: " + ", ".join(f"{s} az{a:.0f} {sp:.1f} m"
                                       for s, a, sp in worst))
    return 0


if __name__ == "__main__":
    sys.exit(main())

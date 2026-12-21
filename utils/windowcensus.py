#!/usr/bin/env python3
"""Which CHECKs sample a TIME window, and how narrow each one is (#1643).

The harness reddens an all()/any() whose filter is nothing but `row["t"]` between two
numbers, and that window caught no row at run time. This is the static half of the same
question: which CHECKs live under that rule, and which of their windows are narrow enough
that a shift in the row grid's phase could miss them. It imports the runner's own detector
(mark_window_aggregates), so the census cannot drift from what the harness enforces.

  python3 utils/windowcensus.py [--narrow S]

Prints the census. --narrow S lists the bounded windows under S seconds and exits 1 if
there are any, which is the gate form; without it the census is informational.

The gate is not green today: 1309-a's window is 0.20 s (on --sim-steps, so its rows land
where the author saw them) and 06-ship-switch's is 0.50 s on the wall clock. Read --narrow
as a triage list, not a build gate, until #1483 settles which beds own their step clock.
`pinned` means the case names its own --sim-steps; a sweep that passes --pin-steps (#1475)
puts every wall-clock bed on the step clock too, which no static read of a case file can
see.

The width estimate is a regex over the filter's source text, so a filter that only MENTIONS
t twice still gets a number: a pairing predicate like 1260's `abs(g['t'] - l['t']) < 0.006`
would read as a 0.99 s window. Since #1643 narrowed to spans against plain numbers, such
predicates are not marked any more, so none should appear here; if one does, this file and
the detector have drifted.
"""
import argparse
import ast
import glob
import importlib.util
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUN = os.path.join(ROOT, "e2e", "run.py")


def runner():
    """e2e/run.py as a module, for its parser and its window detector."""
    spec = importlib.util.spec_from_file_location("e2erun", RUN)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def windows_of(expr, R):
    """The filter text of each all()/any() in expr whose filter reads r["t"].

    mark_window_aggregates is what the harness applies, and it rewrites those calls to
    __tw_all/__tw_any with the filter text appended -- so asking it is asking the harness.
    """
    tree = ast.parse(expr, mode="eval")
    if not R.mark_window_aggregates(tree):
        return []
    out = []
    tw = set(R.TW_NAMES.values())
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                and node.func.id in tw and node.args
                and isinstance(node.args[-1], ast.Constant)
                and isinstance(node.args[-1].value, str)):
            out.append(node.args[-1].value)
    return out


def span(text):
    """Width in seconds of a bounded window; None if it has one endpoint or none."""
    nums = [float(m.group(0)) for m in re.finditer(r"\d+\.?\d*", text)]
    return (max(nums) - min(nums)) if len(nums) >= 2 else None


def pinned(case):
    """Does the bed run on the step clock? `--sim-steps` fixes the row grid's phase, so a
    narrow window there is fragile in a way a wall-clock bed's is not (#1483)."""
    return any("--sim-steps" in a for a in case["args"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--narrow", type=float, metavar="S",
                    help="list bounded windows narrower than S seconds and exit 1")
    ap.add_argument("--list", action="store_true", help="print every file with a window")
    args = ap.parse_args()

    R = runner()
    files = sorted(glob.glob(os.path.join(ROOT, "e2e", "cases", "*", "*.txt")))
    n_checks = n_win = n_files = 0
    bounded, open_ends = [], []
    per_file = {}
    for path in files:
        try:
            case = R.parse_cases(path)
        except Exception as e:                       # noqa: BLE001: one bad file is a row
            print("PARSE FAIL %s: %s" % (os.path.basename(path), e))
            continue
        hits = 0
        for expr in case["check"]:
            n_checks += 1
            try:
                ws = windows_of(expr, R)
            except SyntaxError:
                continue
            for w in ws:
                hits += 1
                sp = span(w)
                rec = (sp, os.path.relpath(path, os.path.join(ROOT, "e2e", "cases")), w,
                       pinned(case))
                (bounded if sp is not None else open_ends).append(rec)
        if hits:
            n_files += 1
            per_file[os.path.relpath(path, os.path.join(ROOT, "e2e", "cases"))] = hits
    print("census: %d CHECKs in %d files; %d window aggregates over t in %d files "
          "(%d bounded, %d open-ended)"
          % (n_checks, len(files), len(bounded) + len(open_ends), n_files,
             len(bounded), len(open_ends)))
    if args.list:
        for f, n in sorted(per_file.items(), key=lambda x: (-x[1], x[0]))[:40]:
            print("  %-62s %d" % (f, n))
    # The cohort that can go vacuous on its own: a bounded window on a bed whose row grid
    # has no fixed phase. A step-clocked bed's windows land where the author saw them.
    loose = [r for r in bounded if not r[3]]
    print("bounded windows on unpinned beds (#1483): %d of %d" % (len(loose), len(bounded)))
    narrow = ([r for r in bounded if r[0] < args.narrow]
              if args.narrow is not None else [])
    if args.narrow is not None:
        print("bounded windows under %.2f s: %d" % (args.narrow, len(narrow)))
        for sp, f, w, pin in sorted(narrow):
            print("  %6.2f s  %-5s %-52s  %s" % (sp, "pinned" if pin else "loose", f, w))
        return 1 if narrow else 0
    bounded.sort(key=lambda r: r[0])
    print("narrowest bounded windows:")
    for sp, f, w, pin in bounded[:10]:
        print("  %6.2f s  %-5s %-52s  %s" % (sp, "pinned" if pin else "loose", f, w))
    return 0


if __name__ == "__main__":
    sys.exit(main())

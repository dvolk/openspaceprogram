#!/usr/bin/env python3
"""headercost.py -- how many seconds each of our headers costs to PARSE.

utils/incgraph.py counts include edges, which measures reach, not time: glm
reaches 440 dep lines and costs 0.26 s, json reaches five headers and costs
0.82 s (#1469). This asks the compiler instead.

  python3 utils/headercost.py                 # every src/*.h
  python3 utils/headercost.py game.h vehicle.h
  python3 utils/headercost.py --json          # for scripting a before/after

Each header goes alone into a TU, compiled with the build's own flags from
compile_commands.json (generate it with 'bear -- make'), -fsyntax-only, best
of --repeat (default 2). The empty-TU baseline is subtracted, so a column of
0.00 means "this header is not what you are paying for".

Parse-only, not a full compile: -flto makes a whole compile swing by a second
under load, and the swing buries the thing being measured. --compile asks for
the real thing if you want it anyway.
"""
import argparse
import concurrent.futures
import json
import os
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def build_flags(db_path):
    """The flags one real translation unit gets, minus output."""
    if not os.path.exists(db_path):
        sys.exit(f"{db_path} missing -- run 'bear -- make' first")
    entry = None
    for e in json.load(open(db_path)):
        if e["file"].endswith((".cpp", ".cc")):
            entry = e
            break
    if entry is None:
        sys.exit(f"{db_path} has no .cpp entry")
    argv = entry.get("arguments") or entry["command"].split()
    out, skip = [], False
    for a in argv:
        if skip:
            skip = False
            continue
        if a in ("-c", "-o"):
            skip = a == "-o"
            continue
        if a in ("-MMD", "-MP"):     # dependency dumps are not part of the cost
            continue
        if a.endswith((".cpp", ".cc")):     # the entry's own TU: every probe would
            continue                        # compile it too, and that is the baseline
        out.append(a)
    return out


def probe(header, flags, tmpdir, compile_only, repeat):
    src = os.path.join(tmpdir, "probe.cpp")
    # An absolute -I on the header's own directory so quoted includes resolve
    # the way they do for a sibling .cpp; the header under test is opened by path.
    open(src, "w").write(f'#include "{os.path.abspath(header)}"\n')
    cmd = flags + (["-c", "-o", os.devnull, src] if compile_only
                   else ["-fsyntax-only", src])
    best = None
    for _ in range(repeat):
        t = time.monotonic()
        r = subprocess.run(cmd, capture_output=True, text=True, cwd=ROOT)
        dt = time.monotonic() - t
        best = dt if best is None else min(best, dt)
        if r.returncode:
            return None, next((l for l in r.stderr.splitlines() if "error:" in l),
                              "failed")
    return best, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("headers", nargs="*", help="paths or names under src/ (default: all)")
    ap.add_argument("--repeat", type=int, default=2)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--compile", dest="compile_only", action="store_true",
                    help="-c instead of -fsyntax-only")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()

    flags = build_flags(os.path.join(ROOT, "compile_commands.json"))
    headers = a.headers
    if not headers:
        headers = sorted("src/" + f for f in os.listdir(os.path.join(ROOT, "src"))
                         if f.endswith(".h"))
    named = []
    for h in headers:
        cands = list(dict.fromkeys([h, "src/" + h, "src/" + os.path.basename(h)]))
        p = next((c for c in cands if os.path.exists(os.path.join(ROOT, c))), None)
        if p is None:
            sys.exit(f"no such header: {h}")
        named.append(p)

    tmpdir = tempfile.mkdtemp(prefix="headercost-", dir=os.path.join(ROOT, "tmp"))
    base, _ = probe_header("tmp_empty.h", flags, tmpdir, a)
    with concurrent.futures.ThreadPoolExecutor(max_workers=a.jobs) as ex:
        costs = list(ex.map(lambda h: (h,) + probe(h, flags, tmpdir, a.compile_only,
                                                   a.repeat), named))

    rows = [{"header": h, "seconds": (c - base) if c is not None else None,
             "error": e} for h, c, e in costs]
    if a.json:
        print(json.dumps({"baseline": base, "mode": "compile" if a.compile_only
                          else "parse", "rows": rows}, indent=1))
        return 0 if all(r["error"] is None for r in rows) else 1
    rows.sort(key=lambda r: (r["seconds"] is None, -(r["seconds"] or 0)))
    print(f"# {'compile' if a.compile_only else 'parse'}-only, best of {a.repeat}, "
          f"baseline {base:.2f} s (an empty TU)")
    for r in rows:
        if r["error"]:
            print(f"  {'-':>7s}  {r['header']:32s} {r['error'][:70]}")
        else:
            print(f"  {r['seconds']:6.2f}s  {r['header']}")
    return 0


def probe_header(name, flags, tmpdir, a):
    """An empty TU, for the baseline everything else is measured against."""
    p = os.path.join(tmpdir, name)
    open(p, "w").write("\n")
    return probe(p, flags, tmpdir, a.compile_only, a.repeat)


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""The include graph over src/, read from the build's own -MMD dep files.

Why this exists rather than a grep: grepping #include lines answers "who names
this header", which is not the question that predicts a rebuild or a cut. Two
different numbers matter and they come from two different sources:

  blast  -- how many TUs recompile when a header changes. Authoritative, read
            from the .d files make writes (#1461 measured the game at 33 of 51
            for shader.h). This is what an edit costs.
  edges  -- for each #include edge A -> B, how many TUs reach B ONLY through
            that edge. An edge scoring N of N is pure plumbing: every consumer
            inherited B rather than asking for it, and cutting that edge drops
            N-1 or N of them. Ranking by blast radius instead finds nothing --
            that is how body.h (redundant path, bought 1-2 TUs) looked as
            important as eva.h -> evamath.h (bought 15).

`edges` needs the edge structure, which .d files do not carry, so it parses
`#include "..."` from the sources; `blast` never guesses.

Usage:
  python3 utils/incgraph.py blast [header ...]     # default: every header >=10
  python3 utils/incgraph.py edges [--min N]        # plumbing punch list
  python3 utils/incgraph.py snapshot [dir]         # save the current .d set
  python3 utils/incgraph.py diff [dir]             # before/after, by header
"""
import argparse
import collections
import glob
import os
import re
import shutil
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRCDIR = os.path.join(REPO, "src")
DEFAULT_OBJ = None  # filled by find_objdir()


def find_objdir():
    """The newest game obj dir make has built. tests/obj is excluded: it holds
    the unit-test copies of the same TUs, compiled with different flags."""
    pats = [p for p in glob.glob(os.path.join(REPO, "build", "linux-*", "*", "obj"))
            if not p.endswith("tests/obj")]
    if not pats:
        sys.exit("no build/*/linux-*/obj with .d files -- run `make` first")
    with_d = [p for p in pats if glob.glob(os.path.join(p, "*.d"))]
    if not with_d:
        sys.exit("obj dirs found but no .d in them -- run `make` first")
    return max(with_d, key=lambda p: max(os.path.getmtime(f)
                                         for f in glob.glob(os.path.join(p, "*.d"))))


def our_headers():
    return {f for f in os.listdir(SRCDIR) if f.endswith(".h")}


def read_graph():
    """file -> set(our headers it includes directly). Source-level, so this
    sees the edge A->B that a .d file only shows collapsed into A's closure."""
    hdrs = our_headers()
    pat = re.compile(r'^\s*#\s*include\s*"([^"]+)"')
    edges = collections.defaultdict(set)
    for f in sorted(os.listdir(SRCDIR)):
        if not (f.endswith(".h") or f.endswith(".cpp")):
            continue
        with open(os.path.join(SRCDIR, f), encoding="utf-8", errors="replace") as fh:
            for line in fh:
                m = pat.match(line)
                if m:
                    t = os.path.basename(m.group(1))
                    if t in hdrs:
                        edges[f].add(t)
    return edges


def closure(edges, start, cut=frozenset()):
    seen, stack = set(), [start]
    while stack:
        cur = stack.pop()
        for nxt in edges.get(cur, ()):
            if (cur, nxt) in cut:
                continue
            if nxt not in seen:
                seen.add(nxt)
                stack.append(nxt)
    return seen


def tu_lists(objdir):
    """header -> set(TU .d files) from make's dep files."""
    out = collections.defaultdict(set)
    for df in glob.glob(os.path.join(objdir, "*.d")):
        tu = os.path.basename(df)
        # -MP emits each header as its own target; a .d whose source is gone is not a TU
        if not os.path.exists(os.path.join(REPO, "src", tu[:-2] + ".cpp")):
            continue
        with open(df, encoding="utf-8", errors="replace") as fh:
            txt = fh.read().replace("\\\n", " ")
        for tok in set(txt.split()):
            if tok.endswith(":"):
                continue
            if tok.startswith("src/"):
                out[tok].add(tu)
    return out


def cmd_blast(args):
    lists = tu_lists(args.objdir or find_objdir())
    rows = [(len(v), h) for h, v in lists.items() if h.endswith(".h")]
    if args.headers:
        want = {h if h.startswith("src/") else "src/" + h for h in args.headers}
        rows = [(n, h) for n, h in rows if h in want]
        for h in sorted(want - {h for _, h in rows}):
            print(f"   0  {h}  (no TU in this build lists it)")
    else:
        rows = [(n, h) for n, h in rows if n >= args.min]
    rows.sort(reverse=True)
    total = len([f for f in glob.glob(os.path.join(args.objdir or find_objdir(), "*.d"))
                 if os.path.exists(os.path.join(REPO, "src",
                                                os.path.basename(f)[:-2] + ".cpp"))])
    print(f"# TUs in this build: {total}")
    for n, h in rows:
        print(f"{n:4d}  {h}")


def cmd_edges(args):
    edges = read_graph()
    cpps = sorted(f for f in edges if f.endswith(".cpp"))
    rows = []
    for target in sorted(h for h in edges if h.endswith(".h")):
        base = {c for c in cpps if target in closure(edges, c)}
        if len(base) < args.min:
            continue
        for a in sorted(x for x in edges if target in edges[x]):
            freed = base - {c for c in cpps
                            if target in closure(edges, c, {(a, target)})}
            if freed:
                rows.append((len(freed), len(base), f"{a} -> {target}"))
    rows.sort(reverse=True)
    print(f"# edge -> TUs that reach the header ONLY through it "
          f"(of {len(cpps)} TUs; N of N = pure plumbing)")
    for freed, blast, edge in rows:
        tag = "  <-- pure plumbing" if freed == blast else ""
        print(f"{freed:4d} of {blast:3d}   {edge}{tag}")


def cmd_snapshot(args):
    objdir = find_objdir()
    dst = args.dir or os.path.join(REPO, "tmp", "incgraph_before")
    os.makedirs(dst, exist_ok=True)
    files = glob.glob(os.path.join(objdir, "*.d"))
    for f in files:
        shutil.copy(f, dst)
    with open(os.path.join(dst, "objdir.txt"), "w", encoding="utf-8") as fh:
        fh.write(objdir + "\n")
    print(f"snapshot: {len(files)} .d from {objdir} -> {dst}")


def cmd_diff(args):
    src = args.dir or os.path.join(REPO, "tmp", "incgraph_before")
    if not glob.glob(os.path.join(src, "*.d")):
        sys.exit(f"no .d in {src} -- run `incgraph snapshot` before the edit")
    after_dir = args.objdir or find_objdir()
    tag = os.path.join(src, "objdir.txt")
    taken = ""
    if os.path.exists(tag):
        with open(tag, encoding="utf-8") as fh:
            taken = fh.read().strip()
        if taken and taken != after_dir:
            print(f"# WARNING: snapshot is from {taken}, measuring {after_dir}")
    before = tu_lists(src)
    after = tu_lists(after_dir)
    rows = [(before[h] - after.get(h, set()), h, len(before[h]),
             len(after.get(h, set()))) for h in before]
    rows = [(d, h, b, a) for d, h, b, a in rows if d]
    rows.sort(key=lambda r: -len(r[0]))
    print(f"# before {src}{f' ({taken})' if taken else ''} / after {after_dir}")
    print("# header: TUs freed (before -> after)")
    for d, h, b, a in rows:
        print(f"{len(d):4d}  {b:4d} -> {a:4d}  {h}")
    if not rows:
        print("no change")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("blast", help="TUs per header, from make's .d files")
    b.add_argument("headers", nargs="*")
    b.add_argument("--min", type=int, default=10)
    b.add_argument("--objdir")
    e = sub.add_parser("edges", help="plumbing punch list")
    e.add_argument("--min", type=int, default=10)
    s = sub.add_parser("snapshot", help="save the current .d set")
    s.add_argument("dir", nargs="?")
    d = sub.add_parser("diff", help="compare a snapshot with the current build")
    d.add_argument("dir", nargs="?")
    d.add_argument("--objdir")
    args = ap.parse_args()
    {"blast": cmd_blast, "edges": cmd_edges,
     "snapshot": cmd_snapshot, "diff": cmd_diff}[args.cmd](args)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""include-what-you-use over our TUs: does this include earn its place, and is a
forward declaration enough? The .d graph (utils/incgraph.py) measures rebuild
cost; this answers the completeness question grep cannot -- whether a use needs
the full type or only a name, and therefore which hub edges can actually be cut.

Run it on the files you are about to touch, not the whole tree: IWYU pays a full
parse per TU (glm + SDL + Bullet make that ~30-90 s here), so `make iwyu` on two
or three files is a normal step and 50 files is a coffee.

Flags come from the Makefile (`make print-cxxflags`), never from a copy, so a
-MARCH or -I change cannot silently make this analyze a different TU than the
build compiles. Deps/sanitizers/LTO are dropped: IWYU is a parser, not a
compiler, and -flto makes it argue with itself.

glm noise is filtered, not mapped: IWYU wants every TU to name the glm/detail
and glm/ext headers it uses through glm/glm.hpp, which is a fight with a library
that ships a convenience umbrella. We read the removes, the adds of OUR headers,
and the forward-declaration lines.

Usage:
  python3 utils/iwyu.py src/tick.cpp [src/...]      # or --all
  python3 utils/iwyu.py --jobs 8 src/game.cpp
Raw per-TU output lands in tmp/iwyu/<tu>.txt.
"""
import argparse
import concurrent.futures
import os
import re
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
IWYU_BIN = "include-what-you-use"
# IWYU parses, it does not codegen or emit deps.
DROP_FLAGS = re.compile(r"^(-MMD|-MP|-flto.*|-fsanitize.*|-fprofile.*)$")
GLM_NOISE = re.compile(r"glm/(detail|ext|gtx|trigonometric|matrix|vector|quaternion)")


def cxxflags():
    r = subprocess.run(["make", "-s", "-C", REPO, "print-cxxflags"],
                       capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("make print-cxxflags failed:\n" + (r.stderr or r.stdout))
    toks = r.stdout.split()
    return [t for t in toks if not DROP_FLAGS.match(t)]


def run_tu(flags, tu):
    outdir = os.path.join(REPO, "tmp", "iwyu")
    os.makedirs(outdir, exist_ok=True)
    # A .h handed to the clang driver is C unless told otherwise, and then
    # -std=c++20 is rejected outright: analyze headers as C++.
    cmd = [IWYU_BIN] + flags + (["-x", "c++"] if tu.endswith(".h") else []) + [tu]
    proc = subprocess.run(cmd, capture_output=True, text=True, cwd=REPO)
    raw = proc.stdout + proc.stderr
    with open(os.path.join(outdir, os.path.basename(tu) + ".txt"), "w",
              encoding="utf-8") as fh:
        fh.write(raw)
    return tu, raw


def failed(raw):
    """An IWYU run that never parsed reports 'nothing to remove', which reads
    exactly like a clean file. It is not."""
    return re.search(r"fatal error:|error: invalid argument|"
                     r"expected exactly one compiler job", raw)


def summarise(tu, raw):
    """Compact verdict: what to remove, what to add (ours only), what to
    forward declare. IWYU prints a block per file -- the TU and each header it
    leans on -- so `src/game.h should remove` is a header-level cut."""
    lines = raw.splitlines()
    sections = {}
    cur = None
    for i, ln in enumerate(lines):
        m = re.match(r"^(\S+) should (add|remove) these lines:", ln)
        if m:
            cur = (m.group(1), m.group(2))
            sections[cur] = []
            continue
        if ln.startswith("The full include-list for"):
            cur = None
            continue
        if cur is not None and ln.strip():
            sections[cur].append(ln.strip())
    removes = []
    for (owner, kind), body in sections.items():
        if kind != "remove":
            continue
        for b in body:
            m = re.match(r'-\s*#include\s+"([^"]+)"', b)
            if m:
                removes.append(f"{owner} - {os.path.basename(m.group(1))}")
    adds = []
    for (owner, kind), body in sections.items():
        if kind != "add":
            continue
        for b in body:
            m = re.match(r'#include\s+"([^"]+)"', b)
            if m and not GLM_NOISE.search(m.group(1)):
                adds.append(f"{owner} + {m.group(1)}")
    # A bare `struct X;` / `class X;` in the report is IWYU asking for a
    # forward declaration instead of an include.
    fwd = [ln for ln in lines if re.match(r"^(struct|class|union|enum)\s+\w+;", ln.strip())]
    return removes, sorted(set(adds)), sorted(set(fwd))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("tus", nargs="*", help="source files, e.g. src/tick.cpp")
    ap.add_argument("--all", action="store_true", help="every src/*.cpp")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--raw", action="store_true", help="skip the summary")
    args = ap.parse_args()

    tus = args.tus
    if args.all:
        src = os.path.join(REPO, "src")
        tus = sorted("src/" + f for f in os.listdir(src) if f.endswith(".cpp"))
    if not tus:
        sys.exit("give files or --all")

    try:
        subprocess.run([IWYU_BIN, "--version"], capture_output=True, check=True)
    except (FileNotFoundError, subprocess.CalledProcessError):
        sys.exit("include-what-you-use not found -- `sudo apt-get install iwyu`")

    flags = cxxflags()
    print(f"# {len(tus)} TU(s), {len(flags)} flag tokens from the Makefile, "
          f"-j{args.jobs}")
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        results = list(pool.map(lambda t: run_tu(flags, t), tus))

    all_removes, all_fwd = [], []
    any_fail = False
    for tu, raw in results:
        print(f"\n=== {tu}")
        if args.raw:
            print(raw)
            continue
        err = failed(raw)
        if err:
            any_fail = True
            print("  FAILED to parse -- output below is not a verdict")
            print("  " + err.group(0) + " | " +
                  " / ".join(l for l in raw.splitlines() if "error" in l)[:300])
            continue
        removes, adds, fwd = summarise(tu, raw)
        print("  remove: " + ("; ".join(removes) if removes else "nothing"))
        print("  add:    " + ("; ".join(adds) if adds else "nothing"))
        print("  fwd-decl: " + (" ".join(fwd) if fwd else "none suggested"))
        if "has correct #includes/fwd-decls" in raw:
            print("  (clean)")
        all_removes += removes
        all_fwd += fwd
    if any_fail:
        sys.exit(1)

    cuts = {}
    for r in all_removes:
        owner, _, hdr = r.partition(" - ")
        cuts.setdefault(hdr, []).append(owner)
    if cuts:
        print("\n# dead includes, by header (owner = the file that can drop it)")
        for hdr, owners in sorted(cuts.items(), key=lambda kv: -len(kv[1])):
            print(f"  {hdr:22s} {len(owners)} owner(s): {', '.join(sorted(set(owners)))}")


if __name__ == "__main__":
    main()

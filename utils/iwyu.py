#!/usr/bin/env python3
"""include-what-you-use over our TUs: does this include earn its place, and is a
forward declaration enough? The .d graph (utils/incgraph.py) measures rebuild
cost; this answers the completeness question grep cannot -- whether a use needs
the full type or only a name, and therefore which hub edges can actually be cut.

Run it on the files you are about to touch, not the whole tree: IWYU pays a full
parse per TU (glm + SDL + Bullet make that ~30-90 s here), so `make iwyu` on two
or three files is a normal step and 50 files is a coffee.

Read this tool's output as a suggestion list, never as a verdict on its own:
IWYU says what a file would need if it were self-sufficient, which is stricter
than our convention that a hub header names its subsystems. The useful signal is
which includes it wants to REMOVE, cross-checked against the graph -- a remove
that frees no TU is not worth taking.

Flags come from the Makefile (`make print-cxxflags`), never from a copy, so a
-MARCH or -I change cannot silently make this analyze a different TU than the
build compiles. Deps/sanitizers/LTO are dropped: IWYU is a parser, not a
compiler, and -flto makes it argue with itself.

glm is filtered from the ADDS only: IWYU wants every TU to name the glm/detail
and glm/ext headers it reaches through glm/glm.hpp, which is a fight with a
library that ships a convenience umbrella. A remove of glm/glm.hpp itself is
reported -- we just don't take it.

Usage:
  python3 utils/iwyu.py src/tick.cpp [src/...]      # or --all
  python3 utils/iwyu.py --jobs 8 src/game.cpp
Raw per-file output lands in tmp/iwyu/<file>.txt.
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
# IWYU prints one of these per file it analyzed. Their absence means the run
# never got far enough to have an opinion, which otherwise reads as "clean".
VERDICT = re.compile(r"should (add|remove) these lines:"
                     r"|has correct #includes/fwd-decls")


def cxxflags():
    r = subprocess.run(["make", "-s", "-C", REPO, "print-cxxflags"],
                       capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("make print-cxxflags failed:\n" + (r.stderr or r.stdout))
    toks = r.stdout.split()
    return [t for t in toks if not DROP_FLAGS.match(t)]


def run_file(flags, tu):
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


def parse_error(raw):
    """The first clang diagnostic, for when there is no verdict."""
    for ln in raw.splitlines():
        if "error" in ln or ln.startswith("fatal"):
            return ln.strip()
    return "(no diagnostic; IWYU produced no verdict)"


def summarise(tu, raw):
    """Compact verdict: what to remove, what to add, what to forward declare.
    IWYU prints a block per file -- the TU and every header it leans on -- keyed
    by the file that would change. Only `+` lines are advice; the 'full
    include-list' block echoes what is already there, and reading it as advice
    invents cuts."""
    removes, adds, fwd = [], [], []
    cur = None
    for ln in raw.splitlines():
        m = re.match(r"^(\S+) should (add|remove) these lines:", ln)
        if m:
            cur = m.group(1)
            continue
        if ln.startswith("The full include-list for"):
            cur = None
            continue
        if cur is None or not ln.strip():
            continue
        kind = "remove" if ln.strip().startswith("-") else "add"
        m = re.match(r'[-+]?\s*#include\s+(["<])([^">]+)[">]', ln.strip())
        if m:
            hdr = m.group(2)
            if kind == "add" and GLM_NOISE.search(hdr):
                continue
            rel = os.path.basename(cur)
            if kind == "remove":
                removes.append(f"{rel} - {hdr}")
            else:
                adds.append(f"{rel} + {hdr}")
            continue
        # `+ struct X;` in an add block is IWYU asking for a forward declaration
        # in place of the include it also listed as removable.
        m = re.match(r"^\+\s*(struct|class|union|enum)\s+([A-Za-z_]\w*)\s*;",
                     ln.strip())
        if m and os.path.basename(cur) == os.path.basename(tu):
            fwd.append(f"{m.group(1)} {m.group(2)};")
    return removes, sorted(set(adds)), sorted(set(fwd))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("files", nargs="*", help="source files, e.g. src/tick.cpp")
    ap.add_argument("--all", action="store_true", help="every src/*.cpp")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--raw", action="store_true", help="print raw IWYU output")
    args = ap.parse_args()

    tus = list(args.files)
    if args.all:
        src = os.path.join(REPO, "src")
        tus += sorted("src/" + f for f in os.listdir(src) if f.endswith(".cpp"))
    if not tus:
        sys.exit("give files or --all")
    jobs = max(1, args.jobs)

    try:
        subprocess.run([IWYU_BIN, "--version"], capture_output=True, check=True)
    except (FileNotFoundError, subprocess.CalledProcessError):
        sys.exit("include-what-you-use not found -- `sudo apt-get install iwyu`")

    flags = cxxflags()
    print(f"# {len(tus)} file(s), {len(flags)} flag tokens from the Makefile, "
          f"-j{jobs}")
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        results = list(pool.map(lambda t: run_file(flags, t), tus))

    all_removes = []
    failed_runs = []
    for tu, raw in results:
        print(f"\n=== {tu}")
        if not VERDICT.search(raw):
            failed_runs.append(tu)
            print("  FAILED to parse -- output below is not a verdict")
            print("  " + parse_error(raw))
            if not args.raw:
                continue
        if args.raw:
            print(raw)
            continue
        removes, adds, fwd = summarise(tu, raw)
        print("  remove: " + ("; ".join(removes) if removes else "nothing"))
        print("  add:    " + ("; ".join(adds) if adds else "nothing"))
        print("  fwd-decl: " + (" ".join(fwd) if fwd else "none suggested"))
        if "has correct #includes/fwd-decls" in raw:
            print("  (clean)")
        all_removes += removes
    if failed_runs:
        print(f"\n# {len(failed_runs)} file(s) produced no verdict: "
              + ", ".join(failed_runs))
        sys.exit(1)

    cuts = {}
    for r in all_removes:
        owner, _, hdr = r.partition(" - ")
        cuts.setdefault(hdr, []).append(owner)
    if cuts:
        print("\n# includes IWYU would remove (owner = the file that can drop"
              " it; adds it wants are in the per-file blocks above)")
        for hdr, owners in sorted(cuts.items(), key=lambda kv: -len(kv[1])):
            print(f"  {hdr:22s} {len(owners)} owner(s): {', '.join(sorted(set(owners)))}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""What this interpreter has, against the manifests in this directory (#1359).

The Makefile's PY_MISSING probe used to hand-type its module list, so the gate and the
manifest could drift -- which is the whole complaint of #1359. These files are now the
only place a dependency is named: make asks this script what is missing, CI installs
from its file, and a human can ask the same question at a prompt.

    check.py                 every file, one line per module
    check.py --missing art   import names absent here, space separated (what make wants)
    check.py --check [all]   exit 1 if anything is missing or off-version

Stdlib only on purpose: CI runs `make test-gen` on a runner with no third-party python,
so the tool that explains the gap must not need the gap filled.
"""

import argparse
import os
import sys
from importlib import metadata

HERE = os.path.dirname(os.path.abspath(__file__))

# pip's name is not always the import name. Only the exceptions, not a general table.
IMPORT_NAME = {"Pillow": "PIL"}

SUBSETS = {"all": "requirements.txt", "art": "requirements-art.txt",
           "ci": "requirements-ci.txt"}


def read(subset):
    """(dist_name, pinned_version) per line. Empty version means unpinned."""
    path = os.path.join(HERE, SUBSETS[subset])
    rows = []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.split("#", 1)[0].strip()
            if not line or line.startswith("-"):
                continue
            name, _, ver = line.partition("==")
            rows.append((name.strip(), ver.strip()))
    return rows


def installed(dist):
    try:
        return metadata.version(dist)
    except metadata.PackageNotFoundError:
        return None


def subset_drift(subset):
    """A subset must restate the full manifest exactly. Restating is what lets
    `pip install -r requirements-art.txt` stand alone; this is what stops the two
    copies disagreeing in silence."""
    if subset == "all":
        return []
    full = dict(read("all"))
    out = []
    for dist, want in read(subset):
        if dist not in full:
            out.append(f"{dist} is in {SUBSETS[subset]} but not requirements.txt")
        elif full[dist] != want:
            out.append(f"{dist}: {SUBSETS[subset]} says {want or '(unpinned)'}, "
                       f"requirements.txt says {full[dist] or '(unpinned)'}")
    return out


def agree(have, want):
    """Exact, or the same release under a distro suffix: the system matplotlib here is
    3.10.7+dfsg1, which IS 3.10.7 for every purpose that matters to us."""
    if not want:
        return True
    return have == want or (have or "").startswith(want + "+")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--missing", nargs="?", const="art", metavar="SUBSET",
                    help="print import names this interpreter lacks")
    ap.add_argument("--check", nargs="?", const="all", metavar="SUBSET",
                    help="exit 1 if anything is missing or off-version")
    args = ap.parse_args()
    for bad in (args.missing, args.check):
        if bad is not None and bad not in SUBSETS:
            sys.exit(f"check.py: unknown subset {bad!r} -- try {', '.join(SUBSETS)}")

    subset = args.missing or args.check or "all"
    rows = read(subset)
    missing, wrong = [], []
    for dist, want in rows:
        have = installed(dist)
        if have is None:
            missing.append(dist)
        elif not agree(have, want):
            wrong.append((dist, want, have))

    if args.missing:
        # Import names, because the caller probes with importlib.find_spec.
        print(" ".join(IMPORT_NAME.get(d, d.lower()) for d in missing))
        return 0

    for dist, want in rows:
        have = installed(dist)
        pin = want or "(unpinned)"
        if have is None:
            print(f"  missing   {dist:12s} want {pin}")
        elif (dist, want) in wrong and have != want:
            print(f"  off       {dist:12s} want {pin}, this env has {have}")
        else:
            print(f"  ok        {dist:12s} {have}")
    drift = subset_drift(subset)
    for msg in drift:
        print(f"check.py: {msg}")
    if args.check:
        for dist, want, have in wrong:
            print(f"check.py: {dist} is {have}, manifest wants {want}")
        return 1 if (missing or wrong or drift) else 0
    return 1 if drift else 0


if __name__ == "__main__":
    sys.exit(main())

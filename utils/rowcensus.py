#!/usr/bin/env python3
"""Printed rows vs rows any bed can assert through (docs/architecture.md P9, #1685).

The game prints tagged rows; e2e/run.py's ROW_PARSERS registry is the only set a CHECK
can read. Counting regexes by grepping run.py reports the wrong number both ways: it
counts FORBID/EXPECT patterns as readers, and it misses parsers defined across lines.
So walk the registry's AST instead.

  python3 utils/rowcensus.py [--strict]

Exit 0 normally; --strict exits 1 when printed tags have no registered reader, which is
the gate form for decision #5 in #1685.
"""
import argparse
import ast
import re
import subprocess
import sys

RUN = "e2e/run.py"


def printed_tags():
    """Tags whose literal "[tag]" appears in a src/ string. Cheap on purpose: an exact
    C++ parse would need libclang for a number that only has to be roughly right."""
    out = subprocess.run(
        ["grep", "-rhoE", r'"\[[a-z]+\]', "src/"], capture_output=True, text=True
    ).stdout
    return {s.strip().strip('"[]') for s in out.split()}


def registered_tags():
    """Tags read by a regex that is actually wired into ROW_PARSERS."""
    tree = ast.parse(open(RUN).read())
    strs = lambda n: [c.value for c in ast.walk(n)
                      if isinstance(c, ast.Constant) and isinstance(c.value, str)]
    defs = {t.id: n.value for n in tree.body if isinstance(n, ast.Assign)
            for t in n.targets if isinstance(t, ast.Name)}
    entries = [e for n in tree.body
               if isinstance(n, ast.Assign)
               and getattr(n.targets[0], "id", "") == "ROW_PARSERS"
               for e in n.value.elts]
    tags = set()
    for e in entries:
        if not isinstance(e, ast.Tuple):
            continue
        node = defs.get(e.elts[1].id) if isinstance(e.elts[1], ast.Name) else e.elts[1]
        if node is not None:
            tags |= set(re.findall(r"\\\[([a-z]+)", " ".join(strs(node))))
    return len(entries), tags


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--strict", action="store_true",
                    help="exit 1 if any printed tag has no registered reader")
    ap.add_argument("--list", action="store_true", help="print the unread tags")
    args = ap.parse_args()

    printed = printed_tags()
    n_entries, readers = registered_tags()
    unread = sorted(printed - readers)
    print(f"census: {len(printed)} tags printed in src/, "
          f"{n_entries} parsers in ROW_PARSERS covering {len(readers)} tags, "
          f"{len(unread)} printed with no reader")
    if args.list and unread:
        print("unread: " + " ".join(unread))
    return 1 if (args.strict and unread) else 0


if __name__ == "__main__":
    sys.exit(main())

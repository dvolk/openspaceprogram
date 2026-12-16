#!/usr/bin/env python3
"""outputaudit.py -- census the alarm words a game/test log carries (#1586).

An agent debugging this project greps a run's output for error / fail / warning to
learn whether anything broke. That grep only works if those words mean red. This tool
answers "where is the next false alarm?" without re-reading a whole log by hand: it
groups every hit by the line's [tag], so a healthy run's rows are easy to find and fix.

usage:
  utils/outputaudit.py tmp/test.log              count + examples
  utils/outputaudit.py --strict tmp/test.log     exit 1 if any alarm word appears
  utils/outputaudit.py --fail-only tmp/test.log  hide hits the line marks as red
  utils/outputaudit.py --selftest
"""

import argparse
import collections
import re
import sys

# Whole-word, case-insensitive. `red` deliberately absent: it is the project's word for
# a real problem (tests print "N checks, N red"), so it cannot be reserved.
WORDS = (
    "warning", "warnings", "warn",
    "error", "errors",
    "fail", "fails", "failed", "failing", "failure", "failures",
    "panic", "panicking",
    "abort", "aborts", "aborted", "aborting",
    "fatal",
    "exception", "exceptions",
    "crash", "crashes", "crashed", "crashing",
)
WORD_RE = re.compile(r"(?i)\b(" + "|".join(WORDS) + r")\b")

# A line that says out of band that it IS red: keep those, they are the point. The optional
# [tag] prefix matters: `[terrain] error: ...` is real red, and without it --fail-only hides
# exactly the failures it exists to surface while still exiting 0 under --strict.
RED_RE = re.compile(r"(?i)^\s*(?:\[[a-z0-9_./-]+\]\s*)?(FAILED|FAIL|error\b|check failed|\d+ red\b)")
# Our own line tags, e.g. "[shader]", "[solar]", "[buildings]".
TAG_RE = re.compile(r"^\s*\[([a-z0-9_./-]+)\]")

EXAMPLES = 3


def audit(lines):
    hits = collections.defaultdict(list)
    for line in lines:
        m = WORD_RE.search(line)
        if m is None:
            continue
        tag = TAG_RE.match(line)
        key = tag.group(1) if tag else "<untagged>"
        hits[key].append((line.rstrip("\n"), m.group(1)))
    return hits


def report(hits, fail_only, strict, examples):
    total = sum(len(v) for v in hits.values())
    kept = 0
    for tag in sorted(hits, key=lambda k: (-len(hits[k]), k)):
        rows = hits[tag]
        red = [r for r in rows if RED_RE.match(r[0])]
        real = len(red)
        shown = red if fail_only else rows
        kept += real if fail_only else len(rows)
        verdict = "real" if real == len(rows) else ("mixed" if real else "false")
        print(f"{tag:<16} {len(rows):>5} hits  {verdict}")
        for line, word in shown[:examples]:
            print(f"    [{word}] {line[:160]}")
        if len(shown) > examples:
            print(f"    ... {len(shown) - examples} more")
    print(f"---- {total} alarm-word lines ({kept} counted under the filter)")
    return strict and kept > 0


SELFTEST = [
    ('[shader] sunShader.vs asks for no uniform named Normal\n', False),
    ('[solar] caveat: no body in this system receives any insolation\n', False),
    ('caveat: the airfield at nebr is 0.5m above the ground\n', False),
    ('786 checks, 0 red\n', False),
    ('WARNING: shader has no uniform named color\n', True),
    ('error: --terrain-site-floor needs at least one non-zero band\n', True),
    ('FAILED: the deck sits below the ground\n', True),
    ('[buildings] caveat: runway grading left 0.036 m of bank\n', False),
]

# What RED_RE calls red, on the same lines. A tagged error is red: --fail-only must keep it.
SELFTEST_RED = [
    ('[terrain] error: a transect row came back with no samples\n', True),
    ('[scenarios] FAIL: the deck sits below the ground\n', True),
    ('[surfmap] caveat: this world is banded, the picture is refused\n', False),
    ('[fuel] pump ceiling answered at 0.4 kg/s\n', False),
    ('  27 checks, 0 red\n', False),
]


def selftest():
    bad = 0
    for line, expect in SELFTEST:
        got = bool(WORD_RE.search(line))
        mark = "ok" if got == expect else "WRONG"
        if got != expect:
            bad += 1
        print(f"{mark:<5} match={int(got)} want={int(expect)}  {line.rstrip()}")
    hits = audit([l for l, _ in SELFTEST])
    untagged = hits.get("<untagged>", [])
    if len(untagged) != 3:
        print(f"WRONG   untagged bucket has {len(untagged)}, want 3")
        bad += 1
    # The renamed shader row must be invisible here: that is what the rename buys.
    if "shader" in hits:
        print("WRONG   the [shader] row still trips the grep")
        bad += 1
    for line, want in SELFTEST_RED:
        got = bool(RED_RE.match(line))
        if got != want:
            print(f"WRONG   red={int(got)} want={int(want)}  {line.rstrip()}")
            bad += 1
    # And the filter has to survive that: a tagged error is not a false alarm.
    kept = audit([l for l, _ in SELFTEST_RED])
    tag_err = kept.get("terrain", [])
    if len(tag_err) != 1 or not RED_RE.match(tag_err[0][0]):
        print(f"WRONG   the tagged error row is not counted red ({len(tag_err)})")
        bad += 1
    # The point of the tool: the false hits outnumber the real ones in a healthy log.
    print(f"---- selftest {'no good' if bad else 'ok'} ({len(SELFTEST)} lines, {bad} wrong)")
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("logs", nargs="*", help="log files; '-' or none = stdin")
    ap.add_argument("--strict", action="store_true", help="exit 1 if any line is counted")
    ap.add_argument("--fail-only", action="store_true",
                    help="count only lines already marked red (FAILED, error:, ...)")
    ap.add_argument("--examples", type=int, default=EXAMPLES)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    lines = []
    sources = args.logs or ["-"]
    for name in sources:
        if name == "-":
            lines = sys.stdin.read().splitlines(keepends=True)
        else:
            with open(name, errors="replace") as f:
                lines += f.readlines()
    return 1 if report(audit(lines), args.fail_only, args.strict, args.examples) else 0


if __name__ == "__main__":
    sys.exit(main())

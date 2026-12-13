#!/usr/bin/env python3
"""Generate e2e/INDEX.md from the cases' NAME/CLAIM/KIND headers.

The index is the one page to read before the case files: it says what each
case pins and what kind of evidence it is. `--check` fails when the committed
index is stale (run it after adding or editing a case).
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import run  # noqa: E402

INDEX = os.path.join(HERE, "INDEX.md")
SUBJECTS = ["flight", "crew", "science", "vab", "save", "ui", "render", "harness",
            "content"]
KIND_ORDER = ["invariant", "golden", "harness", "canary"]
KIND_TEXT = {
    "invariant": "a behaviour or a player route the game must keep",
    "golden": "tuned numbers or a content table -- update deliberately when tuning",
    "harness": "CLI/test-engine plumbing, not game spec",
    "canary": "only proves the thing boots",
}


def collect():
    files = sorted(run.glob.glob(os.path.join(run.CASES_DIR, "**", "*.txt"),
                                 recursive=True))
    rows = []
    for path in files:
        case = run.parse_cases(path)
        rel = os.path.splitext(os.path.relpath(path, run.CASES_DIR))[0]
        subject, _, stem = rel.partition(os.sep)
        rows.append({
            "subject": subject,
            "path": rel + ".txt",
            "stem": stem,
            "number": int(stem.split("-", 1)[0]),
            "name": case["name"],
            "kind": case["kind"],
            "claim": case["claim"],
            "known_red": case["known_red"],
            "world": case["world"],
        })
    rows.sort(key=lambda r: (SUBJECTS.index(r["subject"])
                             if r["subject"] in SUBJECTS else 99,
                             r["number"], r["stem"]))
    return rows


def render(rows):
    from collections import Counter
    subjects = Counter(r["subject"] for r in rows)
    kinds = Counter(r["kind"] for r in rows)
    out = [
        "# E2E index",
        "",
        "Generated from each case's `CLAIM` and `KIND` by `python3 e2e/index.py`.",
        "Read this before the case files: a case pins the thing in its claim, and",
        "kind says how much weight the assertions carry. Every case flies the",
        "frozen content snapshot (`e2e/fixtures/world`) unless its kind reads",
        "`(live)` -- `WORLD live`, a claim ABOUT shipped content (#1542).",
        "",
        "| kind | meaning | cases |",
        "|---|---|---|",
    ]
    for k in KIND_ORDER:
        out.append("| `%s` | %s | %d |" % (k, KIND_TEXT[k], kinds.get(k, 0)))
    known = [r for r in rows if r["known_red"]]
    out += [
        "| | **total** | **%d** |" % len(rows),
        "",
        "The whole battery runs: `python3 e2e/run.py` with no selectors, or",
        "`make e2e-all` -- which is what `make release` runs. Nothing caps or",
        "paces a run: how much e2e a change deserves is the caller's",
        "judgement. Select by number, name or path, e.g.",
        "`python3 e2e/run.py save/172 262`.",
        "",
    ]
    # A section rather than a fourth column on every row: two cases in 641 carry
    # the keyword, and the page a triage reads wants them listed together, not
    # scattered and blank everywhere else (#1330).
    if known:
        out += [
            "## known-red (%d)" % len(known),
            "",
            "These cases assert by FAILING: each is the end of a curve its",
            "ticket has not reached, and `KNOWN-RED #NNN` keeps the red out of",
            "`make e2e-all`'s failure count while the ticket stays open. One",
            "going GREEN reddens the run with `KNOWN-RED STALE`, because a",
            "witness that stopped witnessing asserts nothing.",
            "",
            "| case | witness for | pins |",
            "|---|---|---|",
        ]
        for r in known:
            out.append("| `%s` | %s | %s |"
                       % (r["path"], r["known_red"],
                          r["claim"].replace("|", "\\|")))
        out.append("")
    for subject in SUBJECTS:
        group = [r for r in rows if r["subject"] == subject]
        if not group:
            continue
        out += [
            "## %s (%d)" % (subject, len(group)),
            "",
            "| case | kind | pins |",
            "|---|---|---|",
        ]
        for r in group:
            kind = r["kind"] + (" (live)" if r["world"] == "live" else "")
            out.append("| `%s` | %s | %s |"
                       % (r["path"], kind, r["claim"].replace("|", "\\|")))
        out.append("")
    return "\n".join(out).rstrip() + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check", action="store_true",
                    help="fail if INDEX.md is not what the cases say")
    ap.add_argument("--stdout", action="store_true",
                    help="print instead of writing")
    args = ap.parse_args()
    try:
        rows = collect()
    except ValueError as e:
        # This is the gate `make test` runs on every commit, and run.py's case
        # parser raises for a malformed case (a CHECK spelled as a tuple,
        # #650). Report it as the case bug it is instead of a stack trace, so
        # the fix is one file name rather than a traceback to decode.
        print("e2e: %s" % e)
        return 1
    text = render(rows)
    if args.stdout:
        sys.stdout.write(text)
        return 0
    if args.check:
        try:
            old = open(INDEX).read()
        except FileNotFoundError:
            old = ""
        if old != text:
            print("e2e/INDEX.md is stale; run: python3 e2e/index.py")
            return 1
        print("e2e/INDEX.md is current")
        return 0
    with open(INDEX, "w") as f:
        f.write(text)
    print("wrote %s (%d cases)" % (os.path.relpath(INDEX, run.REPO_ROOT),
                                   len(rows)))
    return 0


if __name__ == "__main__":
    sys.exit(main())

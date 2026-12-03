#!/usr/bin/env python3
"""Mutation-test an e2e case: does any authored cd change reddening it?

A golden case that every mutant passes is decoration, and the only way to know which of its pins
carry weight is to break something on purpose and watch which pins die. This runs one case's own
ARGS twice or more -- shipped catalogue, then single-anchor mutants of `res/data/parts.json` -- and
evaluates the case's own CHECK expressions with `e2e/run.py`'s own `parse_drag`, so a verdict here
is the runner's verdict and not a paraphrase of it.

    python3 utils/aero_mutate.py flight/1384-tanker-broadside-fall \
        --mutate type:fuel_tank:drag_side:0.5 \
        --mutate type:fuel_tank:drag_forward:2 \
        --mutate type:fuel_tank:drag_side:2

`--mutate SELECTOR:KEY:FACTOR`, repeatable. SELECTOR is `type:<family>` (every def of that type) or
`def:<name>` (one def). KEY is any authored number on the def -- `drag_side`, `drag_forward`,
`mass`, `price`, whatever; the tool does not care which field it is, only that it is numeric.

SELECTOR is not cosmetic. `utils/aero_who_pays.py` groups by a def's `type`, and the first mutation
pass over the broadside bed printed ALL GREEN because it hammered the def NAMED `fuel_tank` on a
hull that carries five `tank_r1.5h3` and no def by that name: the game loads such a mutant happily
and prints a bit-identical column, with no warning anywhere. Hence the hit count is printed for
every mutant, and a mutant that selects nothing is an error rather than a result. A green table with
small hit counts is the signature of a mutant that did nothing.

Three things this cannot do, so its output does not get over-quoted:

  * it is not a CI gate. Each run pays the case's own wall-clock `--timeout`, so a three-mutant pass
    is minutes, and `--timeout` being wall clock means the ROW COUNT is a property of the box
    (`[drag]` prints on a ~1 Hz wall gate). The per-run stats line therefore shows `rows` moving
    between machines even when the physics does not; nothing here should be quoted as a pin.
  * passing a mutant's test for a pin does not make the pin good. A floor (`> 6 m2`) only answers to
    the direction that lowers it; `drag_side x2` rises above it and stays green, which is expected
    of a floor and not evidence about it. Ask "which direction can this pin see?" separately.
  * a mutant that changes two laws at once proves nothing about either. `drag_*` enters both the
    axial blend (`partCd`) and the crossflow term (`SideCdA`), and it moves restoring moment and
    damping together, so a pin that survives a cd hammer may simply be pinned to something the
    hammer cannot reach. Hammer one key at a time.

The stats printed under each run are the `d["..."]` fields the case's CHECKs actually mention --
min and max over the parsed rows. That is deliberate: the numbers printed are the ones the committed
pins depend on, so a table transcribed out of this output is tied to the pins it describes.
"""
import argparse, json, os, re, shlex, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "e2e"))
import run as e2e  # noqa: E402  parse_drag is the harness's own parser, not a reimplementation

BASE = os.path.join(ROOT, "res/data/parts.json")


def read_case(path):
    """ARGS and CHECK lines, straight off the case file, in file order.

    Reading the pins from the case rather than restating them here is the whole point: a mutation
    driver with its own copy of the CHECKs drifts, and then a green table says nothing about the
    case that ships."""
    args, checks = [], []
    for line in open(path):
        s = line.rstrip("\n")
        if s.startswith("ARGS "):
            args += shlex.split(s[5:])   # as e2e/run.py does: a value may be quoted to carry spaces
        elif s.startswith("CHECK "):
            checks.append(s[6:].strip())
    if not args or not checks:
        sys.exit("%s: %d ARGS words, %d CHECK lines -- nothing to mutate against"
                 % (path, len(args), len(checks)))
    return args, checks


def case_path(sel):
    for cand in (sel, sel + ".txt"):
        p = os.path.join(ROOT, "e2e", "cases", cand)
        if os.path.exists(p):
            return p
    sys.exit("no case %r under e2e/cases/ (pass it relative, e.g. "
             "flight/1384-tanker-broadside-fall)" % sel)


def parse_mutate(spec):
    """`type:fuel_tank:drag_side:0.5` -> (kind, sel, key, factor)."""
    t = spec.split(":")
    if len(t) != 4:
        sys.exit("--mutate wants SELECTOR:KEY:FACTOR, e.g. type:fuel_tank:drag_side:0.5 (got %r)"
                 % spec)
    kind, sel, key, fac = t
    if kind not in ("type", "def"):
        sys.exit("--mutate selector kind must be `type` or `def`, not %r" % kind)
    try:
        f = float(fac)
    except ValueError:
        sys.exit("--mutate factor must be a number, not %r" % fac)
    return kind, sel, key, f


def mutant_cat(kind, sel, key, factor, out):
    """res/data/parts.json with one numeric key scaled on the selected defs. Returns
    (n_defs_hit, [(def, old, new), ...]) so the caller can show what actually moved."""
    cat = json.load(open(BASE))
    parts = cat["parts"] if isinstance(cat, dict) else cat
    moved, hit = [], 0
    for p in parts:
        if (p.get("type") if kind == "type" else p.get("name")) != sel:
            continue
        hit += 1
        if not isinstance(p.get(key), (int, float)):
            continue
        old = p[key]
        p[key] = old * factor
        moved.append((p["name"], old, p[key]))
    if not moved:
        sys.exit("mutant %s:%s selected %d def(s) and moved none: they carry no numeric `%s`. "
                 "Nothing was tested." % (kind, sel, hit, key))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    json.dump(cat, open(out, "w"), indent=1)
    return hit, moved


def fields_of(checks):
    """The d["field"] names the pins mention -- that is what the stats line reports."""
    seen = []
    for c in checks:
        for f in re.findall(r'\bd\[\s*"([a-zA-Z_]\w*)"\s*\]', c):
            if f not in seen:
                seen.append(f)
    return seen


def stats(drag, fields):
    out = []
    for f in fields:
        vals = [d[f] for d in drag if isinstance(d.get(f), (int, float))]
        out.append((f, None if not vals else (min(vals), max(vals))))
    return out


def evaluate(tag, args, checks, parts=None):
    # Two flags the harness adds and a hand-run of the same ARGS would not: --data-dir, so these
    # probe runs cannot write into the real save directory, and --gl-error-checks, which is on for
    # every case unless it says NOGLCHECK. Mirroring them keeps the verdicts here the runner's
    # verdicts; the drains it installs cost a little wall time, which moves the row count, so a
    # driver that skipped them would be measuring a slightly different run.
    data = os.path.join(ROOT, "tmp", "aeromut_data")
    os.makedirs(data, exist_ok=True)
    cmd = [os.path.join(ROOT, "osp")] + args + ["--gl-error-checks", "--data-dir", data]
    cmd += ["--parts", parts] if parts else []
    try:
        r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=900,
                           env=dict(os.environ, SDL_VIDEODRIVER="offscreen"))
    except subprocess.TimeoutExpired:
        sys.exit("%s: the game timed out (case ARGS carry their own --timeout)" % tag)
    drag = e2e.parse_drag(r.stdout)
    print("\n== %s%s" % (tag, "   --parts %s" % os.path.basename(parts) if parts else ""))
    if not drag:
        print("   no parsed rows -- the EXPECT line does not match what this build prints")
        return []
    print("   rows %d" % len(drag))
    for f, mm in stats(drag, fields_of(checks)):
        print("   %-10s %s" % (f, "   --" if mm is None
                               else "%9.3f .. %-9.3f" % mm))
    dead = []
    for expr in checks:
        try:
            ok = bool(eval(expr, {"d": None}, {"drag": drag}))   # noqa: S307 the case's own text
        except Exception as exc:                                  # a blown CHECK is a verdict too
            ok = False
            print("   RAISED  %s  [%s: %s]" % (expr, type(exc).__name__, exc))
        if not ok:
            dead.append(expr)
    return dead


ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
ap.add_argument("case", help="e2e case, relative to e2e/cases (e.g. flight/1384-tanker-broadside-fall)")
ap.add_argument("--mutate", action="append", default=[],
                help="SELECTOR:KEY:FACTOR, e.g. type:fuel_tank:drag_side:0.5. Repeatable.")
a = ap.parse_args()

path = case_path(a.case)
args, checks = read_case(path)
print("case   %s\nARGS   %s\nCHECKS %d" % (os.path.relpath(path, ROOT), " ".join(args), len(checks)))

base_dead = evaluate("shipped catalogue (control)", args, checks)
for expr in base_dead:
    print("   NOTE: this pin is red on the SHIPPED catalogue -- the case does not pass as it "
          "stands, so nothing below separates anything")

table = []
for spec in a.mutate:
    kind, sel, key, fac = parse_mutate(spec)
    out = os.path.join(ROOT, "tmp", "aeromut_%s_%s_%s_%g.json" % (kind, sel, key, fac))
    hit, moved = mutant_cat(kind, sel, key, fac, out)
    uniq = sorted({(nm, o, n) for nm, o, n in moved})
    tag = "%s:%s %s x%g" % (kind, sel, key, fac)
    print("\n   mutant selects %d def(s) of type/def %r; %d moved, e.g. %s"
          % (hit, sel, len(moved),
             ", ".join("%s %g->%g" % u for u in uniq[:4]) + (" ..." if len(uniq) > 4 else "")))
    dead = evaluate(tag, args, checks, out)
    killed = [e for e in dead if e not in base_dead]
    table.append((tag, killed))

print("\n%-38s %s" % ("mutant", "pins it kills (that the shipped catalogue passes)"))
for tag, killed in table:
    print("%-38s %s" % (tag, "%d: " % len(killed) + "; ".join(killed) if killed
                        else "NONE -- every committed pin accepts this mutant"))

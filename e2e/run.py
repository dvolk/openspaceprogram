#!/usr/bin/env python3
"""E2E runner: run selected e2e/cases/<subject>/*.txt against the game binary.

Usage: python3 e2e/run.py <selectors> [--jobs N] [--game PATH] [--limit S]
[--show-cmd] [--kind K] [--rerun-cap N] [--self-test]. No selectors runs the whole battery --
that is what `make release` does. A selector that matches no case refuses the
run with its name even when its neighbours matched (#1061): the count a batch
prints is the count that was ASKED for, not the count that happened to exist.
Nothing caps or paces a run: how much e2e is
worth running is the caller's judgement, not the runner's policy. --limit
overrides
every case's LIMIT (a slow box, or a case you want to drive by hand);
--show-cmd prints the exact command + env so a failure re-runs under a
debugger; --kind runs one kind of case (repeatable). Case keys: NAME CLAIM
KIND NOGLCHECK ARGS EXPECT FORBID
CHECK LIMIT WRITE SEED FILE NOFILE EXIT KNOWN-RED. CLAIM is one sentence: what the
case pins. Every case flies the e2e world (#1542): the runner resolves each res/
path against e2e/fixtures/world via --res-overlay, so tuning res/ cannot redden
the bed. Content correctness is make test's job (the generators' --check plus the
C++ loader tests), not a flight case's. A res/ path that exists only in the e2e
tree passes the existence check -- a test ship never has to ship. A CHECK is ONE expression: a trailing comma makes it a tuple and a bare
list/set/dict literal is truthy whatever it holds, so both are refused at parse
time -- as is a CHECK that does not parse -- rather than passing quietly, which
is how an assertion goes silently dead (#650). An `all()`/`any()` whose input was
EMPTY prints a `#note` line beside the case -- `all([])` is true, so a filtered
aggregate that matched no rows asserts nothing -- and does not redden it, because
an empty filter can be exactly what the case means (#653). A TIME window is not a
filter: `all(... if 4.2 < r["t"] < 4.4)` over a window that caught no row reddens,
because the case's own scripted gesture scheduled rows into that span, so the
sampler missed rather than the world being empty (#1643). That holds only for an
`all()`/`any()` whose filter is nothing but `row["t"]` between two numbers: a filter that
pairs two logs (`r["t"] == f["t"]`) or qualifies the span with a meaning can legitimately
come up empty and keeps #653's note. The mirror failure -- an exact `len(...) == N` row
count shifting by one -- flakes instead of passing silently, and is #1689. `KNOWN-RED #NNN`
marks a case that fails ON PURPOSE -- the end of a curve the fix has not reached, the way
1216-b is the 20 m/s end of the strut curve (#1216) -- so the battery says which reds
are news: its CHECKs run normally, and when they fail the case prints
`KNOWN-RED #NNN (n/m checks)` in its own column instead of counting as `failed`, which
keeps a full-battery run green while the bug stays open; when they pass it reddens with
`KNOWN-RED STALE`, because a witness that no longer witnesses asserts nothing either.
A KNOWN-RED red that contains no CHECK verdict at all -- a crash, a missing EXPECT, a
parser reading zero rows -- stays FAIL: the keyword witnesses its own assertions, not
whatever else went wrong (#1330). The other way a CHECK
goes silently dead is a row that never reached the list: a number that blew up
prints "inf"/"-nan", this file's number fields stop at those letters, and the
whole line is dropped. A case that names a row list now fails with the offending
line quoted when the game printed a line of that tag whose number reads inf or
nan, which the parser could not read (#408). KIND says what sort of
evidence it is -- invariant (behaviour or a
player route), golden (tuned numbers or content tables: update deliberately),
harness (CLI/test plumbing, not game spec) or canary (proves it boots). Both
are required; `python3 e2e/index.py` turns them into e2e/INDEX.md, and the
runner says out loud when that file no longer matches the cases it just walked
(#1386: `make e2e` and `make test` check it, the bare `python3 e2e/run.py` the
workflow actually uses checks nothing). Every
`e2e/...` or `res/...` path a case names -- in ARGS, SEED, or the text of an
EXPECT/FORBID/CHECK -- must exist in the repo, so a fixture that moved fails
with its own path named rather than as a missing assertion; a case that
deliberately pins a refusal of an absent path opts out with a
`# missing-ok: <path>` comment line. GL errors
and crash strings are forbidden by default, so a case names only its own
refusals; NOGLCHECK opts out of the GL drains for timing-sensitive cases.
CHECK sees out and
the parsed logs (orbit/dbg/att/eva/fuel/drainlog/power/dv/mass/drag/shake/cam/
terrain/surf/xfer/porkchop/surfmap/surfmark/solar/mapb/plane/slew/toast/scene) plus
first/last, `re`, and the pure builtins `abs len any all max min float int zip
set sum sorted tuple range` (#910). A CHECK evaluates against an empty
`__builtins__` -- that is what keeps a case out of the filesystem and the
interpreter -- so a helper a case author needs gets added to that list, not
worked around inside the case. Every row of a world-scoped log carries `ship`: the vessel that
was active when the game printed the line, read from the game's own "Active ship
N of M: NAME" marker, or None while the run has never switched; `shipswitch`
lists those handoffs themselves, so a CHECK can name its ship instead of mixing
two vessels' rows (#447). `rec` and `asweep` are the exceptions to "parse stdout": the
flight recorder's trace and --aero-sweep's polar are FILES, so the harness reads them
from the case's scratch --data-dir (flights/*.log, #662; sweeps/*.csv, #1366). The row
lists parse stdout from the LAST "Loaded game from"
line: a successful load
starts a new world, and rows the previous world printed are not evidence about
the one under test (toast/scene stay whole-run -- they describe the run).
The load-through-the-UI shape most save/load cases now take: Game Debug ticks
the e2e fixture root, the sheet picks the "fixtures" game, the slot filter
narrows the list to one row, and the row + Load button do the rest. The load
lands at 4s, so a case's own scripted events shift +5000ms and the clock
resumes on the warp ladder (PERIOD presses) -- a load starts paused, where
--time-accel used to hand a boot load its warp. e2e/convert_load_to_ui.py
generates that preamble. The game reports every scripted --ui-click/--ui-type/
--ui-scroll on stdout, and the runner holds a case to that report (#860): an
action the game never mentioned fails the case, and so does a FAILED line the
case did not pin -- an EXPECT that is a substring of the refusal is how a case
says the refusal is the point. ARGS tokenizes like a
shell, so a value may be quoted to carry spaces. SEED <fixture> <path-under-
data-dir> [AGE_DAYS] stages an existing save into the case's scratch --data-dir.
FILE <path-under-data-dir> [substring...] and NOFILE <path-under-data-dir>
assert on what the GAME wrote there (#271); both take globs, since a game dir is
stamped YYYYMMDD_HHMMSS-<name>. EXIT
<code> is the exit code the case demands (default 0) -- without it a game that
correctly refuses a bad boot flag looks identical to one that crashed.
Artifacts land in tmp/e2e/runs/<stamp>/ + history.csv.
"""

import argparse
import ast
import csv
import datetime
import glob
import json
import math
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor, as_completed

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CASES_DIR = os.path.join(REPO_ROOT, "e2e", "cases")
# The e2e world (#1542): a snapshot of res/{systems,data,ships} EVERY case flies.
# Edit res/ freely; a test that needs new content adds it HERE. The game resolves
# res/ paths against it via --res-overlay. Content correctness is make test's job.
E2E_WORLD = "e2e/fixtures/world"
# --game wins, else the legacy ./osp
GAME = None
DEFAULT_LIMIT = 120.0
DEFAULT_JOBS = 2
# --limit: a wall-clock ceiling on every case, replacing its own LIMIT; the case's
# own --timeout still decides when the game exits. --show-cmd prints the exact
# command + env so a failure can be re-run under a debugger.
LIMIT = None
SHOW_CMD = False
# --visible (watch mode): real borderless windows on the desktop, serial.
# Verdicts are for eyeballing, not grading.
VISIBLE = False
# --pin-steps (#1475): put every wall-clock-scripted case onto the game's deterministic
# step clock. Experimental switch, not the default: it changes how long each case asks
# the game to run, so it has to be measured case by case before any case file adopts it.
PIN_STEPS = False
# Case flags whose rows come out of a background job (the map bake, the porkchop
# grid that answers --xfer-log). A pinned run gets --jobs-sync so those rows land
# inside its short wall window (#1538).
JOB_LOG_FLAGS = ("--surfmap-log", "--porkchop-log", "--xfer-log")
# The whole allowlist for a CHECK, which evaluates against an EMPTY
# __builtins__ (see check_globals): a helper a case needs gets added HERE rather
# than worked around inside the case (#910). `any`/`all` deliberately stay out --
# the runner swaps in rec_any/rec_all, which count a walk that saw no rows.
CHECK_BUILTINS = {
    "abs": abs, "len": len,
    "max": max, "min": min, "float": float, "int": int, "zip": zip,
    "set": set, "sum": sum,
    # Order-pinning trio: a claim that IS a sequence wants `tuple(sorted(...))`;
    # walking two lists by index wants `range`.
    "sorted": sorted, "tuple": tuple, "range": range,
    "re": re,
}
# Every case forbids these, so a case names only its own refusals. "error:" is
# deliberately NOT here -- a clean boot refusal prints it on purpose.
DEFAULT_FORBID = [
    "GL_",
    "Segmentation",
    "Assertion",
    "terminate called",
    "Error compiling shader",
    "Error linking shader program",
]
KINDS = ("invariant", "golden", "harness", "canary")

# The two shapes check_verdict() prints for a failed assertion. KNOWN-RED counts
# them to refuse a red that has neither; they live here so the literals cannot
# drift apart.
CHECK_FAIL_PREFIXES = ("CHECK failed: ", "CHECK raised: ")
# `KNOWN-RED #1216`: an issue number, so `tea.py show 1216` and the case file
# name each other (#1330).
KNOWN_RED_RE = re.compile(r"#\d+")
# RUNS: spawns a case may ask for. Each is a whole game boot, so this is a
# wall-clock ceiling as much as a policy one (#1326).
RUNS_MAX = 4
# Lines that legitimately differ between two runs of one command, so RUNS skips
# them: they say how the PROCESS ran, not what the world did. Everything else --
# every row, in order -- must match, which is the point of the keyword.
RUNS_SKIP_RE = re.compile(r"^\[perf\]|startup took |bake_ms=|\bin [\d.]+ s of wall\b")
# Cost columns that live INSIDE a world row (#1450): [surfmap]'s sweep_ms= and [porkchop]'s
# sweep= are milliseconds the machine spent, printed beside relief= and elev_cache=. Only the
# value is blanked -- a whole-line skip would drop the half worth comparing.
RUNS_COST_RE = re.compile(r"\b(sweep_ms|sweep)=[-\d.]+")
# How many differing line pairs one diagnostic prints; the count travels with them.
RUNS_DIFF_MAX = 3
# Truncation for echoed rows: a [grndlog] line runs past 300 characters.
RUNS_ECHO_CHARS = 160

GUARD_PLAIN = {}  # guarded pattern -> the same pattern minus the tail, for #1449's naming


def rowSrc(*parts):
    """Rewrite a row regex so its separators cannot cross a newline. They are a space-or-tab
    class here, never the whitespace class, which also eats a newline: a row could take its
    tail from the NEXT line (an interleaved or truncated write) and rowRE's guard would then
    be checking that other line (#1451). The rewrite is mechanical and safe because the game
    never emits a tab."""
    src = re.sub(r"\\s([*+])", lambda m: "[ \\t]" + m.group(1), "".join(parts))
    # The rewrite IS the claim, so check it: a `\s?` or `[\s]` added later would reintroduce
    # the newline hole with nothing else saying so. 326 such separators were live across the
    # parsers that compiled straight from re.compile.
    if re.search(r"(?<!\\)\\s", src):
        raise ValueError("rowRE: a newline-capable separator survived the rewrite")
    return src


def rowPat(*parts):
    """A row reader with rowSrc's separator rewrite and NO tail guard (#1451). Every parser in
    ROW_PARSERS compiles through this or rowRE: a raw re.compile is how a truncated line stayed
    a whole row with its last columns lifted off the next line. The guard waits until a tag's
    other shapes -- the ones its parser deliberately skips, like [force]'s per-vector rows or
    [porkchop]'s no-solution line -- have arms of their own."""
    return re.compile(rowSrc(*parts))


def rowRE(*parts):
    """Compile a row reader that refuses a row rather than reading half of it (#1390). The
    columns are optional, so a malformed value only stops its OWN group matching and the match
    ends there: the line still counts as read while every column behind it silently vanishes and
    a CHECK over them asserts an absence the player never had. Plant plane=-nan in an [orbitlog]
    row and lan=/lpe= disappear -- 276 of 9936 such plants did exactly that before this existed.
    No non-space may survive the match, so the row is refused and #408 names it when it spells
    inf or nan. Group numbers are unaffected (the tail captures nothing) and a new column has to
    join its pattern in the same commit that prints it. A shape whose printer emits columns the
    parser does not know yet ([surfmap], [porkchop]) must not take this until those columns are
    IN the pattern, or every real row of it drops. GUARD_PLAIN keeps the unlookahead'd form so
    a refused row can be told from a row this file has no shape for at all."""
    src = rowSrc(*parts)
    rx = re.compile(src + r"(?![^\n]*\S)")
    GUARD_PLAIN[rx] = re.compile(src)
    return rx


ORBIT_RE = rowRE(
    r"\[orbitlog\]\s+t=([\d.]+)s\s+frame=\"([^\"]*)\"\s+r=([-\d.e+]+) m\s+"
    r"v=([-\d.e+]+) m/s\s+sma=([-\d.e+]+) m\s+ecc=([-\d.e+]+)\s+"
    # Units live in the key names (#404): *_r is a radius from the body CENTRE,
    # *_asl metres above mean sea level. The apo_* pair is ABSENT on an open
    # conic; a -1 there would read like a plausible altitude.
    r"peri_r=([-\d.e+]+) m\s+peri_asl=([-\d.e+]+) m\s+"
    r"(?:apo_r=([-\d.e+]+) m\s+apo_asl=([-\d.e+]+) m\s+)?"
    r"inc=([-\d.e+]+) deg\s+"
    r"T=([-\d.e+]+) s\s+ttAp=([-\d.e+]+) s\s+ttPe=([-\d.e+]+) s\s+"
    r"\|h\|=([-\d.e+]+) m2/s\s+E=([-\d.e+]+) J/kg"
    # Plane angles (#171): tick.cpp's single printf ends with plane=/lan=/lpe= on every row, so
    # a row without them lost a column. The value class is the alphabet it has ever emitted --
    # 272k numbers and 86k bare dashes in the corpus; `\S+` once read a printed lan=-nan as data.
    r"\s+plane=(\w+)\s+lan=([-\d.]+)(?: deg)?\s+lpe=([-\d.]+)(?: deg)?"
)
# --ascent-log (src/tick.cpp): the ascent law's own state, one row per log tick.
# phase is the law's side of the contract with the player -- read it, do not grep
# for the orbit it wanted.
ASCENT_RE = rowRE(
    r"\[ascent\]\s+t=([\d.]+)s\s+phase=(\w+)\s+lever=([-\d.e+]+)\s+pitch=([-\d.e+]+) deg\s+"
    # Dashed fields mean "no such number this tick" and carry NO unit
    # (`node_r=-`, never `node_r=- m`); that is what keeps the two-arm forms below
    # unambiguous, and the field AFTER a dash must not start with the unit's
    # letter. A nan matches neither arm, so the row is dropped and named by #408.
    r"(?:peri_asl=([-\d.e+]+) m|peri_asl=-)\s+"
    r"(?:apo_asl=([-\d.e+]+) m|apo_asl=-)\s+"
    r"(?:inc_eq=([-\d.e+]+) deg|inc_eq=-)\s+"
    r"(?:node_r=([-\d.e+]+) m|node_r=-)"
    # The pair the law's lift-off gate compares, so "this stage cannot lift off" is pinnable
    # from the row. Same printf as everything else in the row: a row without the pair lost it.
    r"\s+accel=([-\d.e+]+) m/s2\s+g=([-\d.e+]+) m/s2"
    r"\s+why=\"([^\"]*)\""
    # The ascent profile the autopilot flies by (#675). APPENDED after why=, never
    # inserted mid-line: CHECKs read these rows by group ORDER. Mandatory: tick.cpp's one
    # printf emits all nine columns on every row, so a row without them is a lost column.
    r"\s+alt_asl=([-\d.e+]+) m\s+v_orb=([-\d.e+]+) m/s\s+q=([-\d.e+]+) Pa\s+"
    r"(?:gamma=([-\d.e+]+) deg|gamma=-)"
    r"\s+dv=([-\d.e+]+) m/s\s+grav=([-\d.e+]+) m/s\s+drag=([-\d.e+]+) m/s"
    r"\s+steer=([-\d.e+]+) m/s\s+burns=(\d+)"
)

MAP_RE = rowRE(
    r"\[mapdump\]\s+t=([\d.]+)s\s+slot=(\w+)\s+"
    r"n=\(([-\d.]+),([-\d.]+),([-\d.]+)\)\s+"
    r"e1=\(([-\d.]+),([-\d.]+),([-\d.]+)\)\s+"
    r"e2=\(([-\d.]+),([-\d.]+),([-\d.]+)\)\s+sweep=([-+]\d+)"
    # The AN/DN crossings that slot draws (meters, focus at the origin), or "-".
    # Optional so a dump without them still parses.
    r"(?:\s+an=(\S+)\s+dn=(\S+))?"
)
DBG_RE = rowRE(
    r"\[dbg\]\s+t=([\d.]+)s\s+pos=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+"
    r"alt=([-\d.]+) m\s+vel=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+\|v\|=([-\d.]+) m/s"
)
# --dbg-log's orbital buildings (src/tick.cpp): each driven pose in the body's
# inertial frame, so a CHECK can pin that a station actually propagates (r stays
# on its conic, pos advances) rather than sitting still.
BLDG_RE = rowRE(
    r"\[bldg\]\s+t=([\d.]+)s\s+id=(\S+)\s+pos=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+"
    r"r=([-\d.]+) m\s+live=(\d)"
)
# --pad-shadow-log (src/render.cpp, #1479): the lit verdict a pad's shader got, the star's
# height over that pad's own horizon, and whether the frame marched or reused the verdict.
# lit= is the shader's `shadow` uniform spelled the honest way round: 1 = sunlit.
PADSHADOW_RE = rowRE(
    r"\[padshadow\]\s+t=([\d.]+)s\s+id=(\S+)\s+body=(\S+)\s+"
    r"elev=([-\d.]+|-) deg\s+lit=(\d)\s+march=(\d)\s+driven=(\d)"
)
# --look-hist's scene witness (#1506, src/lookhist.h): mean luma of the top and bottom
# quarter of the frame's ROWS, the lower band's sd and its share off #000000. Bands are
# rows, never colour -- every colour test files a dusk dome as ground (#1589).
LOOKHIST_RE = rowRE(
    r"\[lookhist\]\s+t=([-\d.]+)s\s+(\d+)x(\d+)\s+sky=([-\d.]+)\s+ground=([-\d.]+)"
    r"\s+sd=([-\d.]+)\s+above0=([-\d.]+)%"
)
# --map-dump's station marks (src/gameui.cpp, #872): the maps draw pure imgui
# geometry, so this is the only witness a marker exists. pts=0 on an air platform is
# the feature (no conic to draw); pos vs anchor differ only by placement pose, so
# their distance catches a marker frozen at placement; drawn says a window drew it.
MAPBLDG_RE = rowRE(
    r"\[mapbldg\]\s+t=([\d.]+)s\s+focus=(\S+)\s+id=(\S+)\s+kind=(\w+)\s+"
    r"r=([-\d.]+)\s+pts=(\d+)\s+peri_r=([-\d.]+)\s+gate_r=([-\d.]+)\s+"
    r"pos=([-\d.]+),([-\d.]+),([-\d.]+)\s+anchor=(none|[-\d.]+,[-\d.]+,[-\d.]+)\s+"
    r"drawn=(-?\d+)"
)
# --plane-log (render.cpp drawOrbitPlane): the two plane normals the orbital-plane
# overlay drew, in the RENDER frame, plus the dihedral between them and the
# prograde / normal flight markers as placed, so a marker that leaves the plane
# it belongs on fails a CHECK instead of only looking wrong.
PLANE_RE = rowRE(
    r"\[planelog\]\s+t=([\d.]+)s\s+frame=(\w+)\s+plane=(\w+)\s+inc=([-\d.]+)\s+deg\s+"
    r"n_orb=\(([-\d.]+),([-\d.]+),([-\d.]+)\)\s+"
    r"n_ref=\(([-\d.]+),([-\d.]+),([-\d.]+)\)\s+"
    r"node=\(([-\d.]+),([-\d.]+),([-\d.]+)\)\s+ticks=(\S+)\s+"
    # prg=/nrm= print "-" when the state has no such direction (#870). A row that
    # carries nan instead matches NEITHER branch, so it stays a dropped row that
    # #408's note names.
    r"(?:prg=\(([-\d.]+),([-\d.]+),([-\d.]+)\)|prg=-)\s+"
    r"(?:nrm=\(([-\d.]+),([-\d.]+),([-\d.]+)\)|nrm=-)\s+"
    # rdl is the +/- radial pair (#892). No dash arm: the line from the focus body to
    # the hull always exists, so a row without it is a printer that regressed.
    r"rdl=\(([-\d.]+),([-\d.]+),([-\d.]+)\)"
)
XFER_RE = rowRE(
    r"\[xferlog\]\s+t=([\d.]+)s\s+target=\"([^\"]*)\"\s+"
    # The hull the plan was solved FROM (#809). The line used to name only the
    # target, so a plan belonging to a hull the player had left behind was
    # indistinguishable in the log from one they were actually looking at.
    r"ship=\"([^\"]*)\"\s+"
    r"dv_dep=([-\d.e+]+) m/s\s+dv_cap=([-\d.e+]+) m/s\s+total=([-\d.e+]+) m/s\s+"
    r"tof=([-\d.e+]+) s\s+v_inf=([-\d.e+]+) m/s\s+"
    # r_cap is the capture periapsis RADIUS around the target, r_cap_asl the
    # same point as a HEIGHT above its sea level (#405). Both absent = this
    # solution has no capture burn.
    r"(?:r_cap=([-\d.e+]+) m\s+r_cap_asl=([-\d.e+]+) m\s+)?"
    r"burn=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s*(?:retrograde=(\d))?\s*(?:rev=(\d))?"
)
# --relvel-log (render.cpp): what the HUD's two target relative-velocity markers
# were placed FROM (#873). Billboards in a 3D pass leave no other witness that a
# target of a given KIND reached that code; tgt_v is the target's speed in the
# shared inertial frame, so a CHECK can test the NUMBER against its own conic.
RELVEL_RE = rowRE(
    r"\[relvel\]\s+t=([\d.]+)s\s+target=\"([^\"]*)\"\s+kind=(\w+)\s+"
    r"rel_spd=([-\d.e+]+) m/s\s+tgt_v=([-\d.e+]+) m/s\s+"
    r"rel=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]"
)
# --tgtmark-log (render.cpp): what the HUD's transfer-target mark was HANDED
# (#1145) -- a billboard leaves no other face. r_f is the target's distance from the
# FOCUS body's centre, the authored number a case can hold it to. dir DASHES when
# drawn=0, so an absence parses as an absence, not the stale vector from last frame.
TGTMARK_RE = rowRE(
    r"\[tgtmark\]\s+t=([\d.]+)s\s+target=\"([^\"]*)\"\s+kind=(\w+)\s+"
    r"com=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\] m\s+r_f=([-\d.e+]+) m\s+"
    r"cam=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\] m\s+dist=([-\d.e+]+) m\s+"
    r"dir=(?:\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]|-)\s+drawn=([01])"
)
PORKCHOP_RE = rowRE(
    r"\[porkchop\]\s+t=([\d.]+)s\s+target=\"([^\"]*)\"\s+"
    r"(\d+)x(\d+)\s+dep=\[([-\d.e+]+),([-\d.e+]+)\]s\s+tof=\[([-\d.e+]+),([-\d.e+]+)\]s\s+"
    r"dv_min=([-\d.e+]+) m/s\s+dv_hi=([-\d.e+]+) m/s\s+"
    # sweep= is the grid's own cost in ms, printed last (#1448). The no-solution shape the
    # printer also emits has no dv_ columns and so was never read by this pattern at all.
    r"t_dep_min=([-\d.e+]+) s\s+tof_min=([-\d.e+]+) s\s+sweep=([-\d.]+) ms"
)
# A temperature map reports no albedos at all (its base pixels are RAMP COLOURS), so
# those columns dash and read as None; a world the model cannot price dashes the
# temperature columns and carries a note naming which absence that is (#726/#727).
SURFMAP_RE = rowRE(
    r"\[surfmap\]\s+t=([\d.]+)s\s+body=\"([^\"]*)\"\s+"
    r"(\d+)x(\d+)\s+map=(\S+)\s+level=(\S+)\s+"
    r"albedo=(?:\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]|-)\s+"
    r"shaded=(?:\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]|-)\s+shade=(on|off)\s+"
    r"ocean=(on|off)\s+sites=(\d+)"
    # #1685 P0: the world stamp -- which generator produced this picture (seed) and whether
    # its world was measured (built). A head column, before the optional tails read by position.
    r"\s+seed=([-\d.]+)\s+built=(\d+)"
    r"(?:\s+temp=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+temp_ends=\[([-\d.]+) ([-\d.]+)\]\s+"
    r"temp_ramp=\[([-\d.]+) ([-\d.]+)\]\s+"
    # #794: the authored phase lag, DASHED when no file states one (absence, never a
    # zero), and where the picture's hottest pixel sits: peak_deg is degrees EAST of
    # this bake's subsolar meridian, sun_lon that meridian in the grid's own degrees.
    # peak_deg is printed %+.2f, so its sign is ALWAYS there -- [-\d.]+ eats a '-'
    # and chokes on a '+'.
    r"lag_tau=([-\d.]+)\s+peak_deg=([-+\d.]+)\s+sun_lon=([-\d.]+)\s+"
    # #793: the ground's height, present only where the body's own air profile lapses: the two
    # floors/ceilings are the elevations this grid coloured and the two kelvin figures what the
    # profile is worth there, so a case can tie the picture's cold end to a named mountain.
    # #828: relief_terms= is the coldest and warmest term ANYWHERE between those floors, which
    # is what the palette is priced from. It equals the pair left of it exactly when the lapse
    # never warms with height; on an inversion the coldest ground is the tropopause, not the
    # summit. In the SAME group as relief= -- these tails are positional, and a row that
    # printed one without the other is a broken row, not an old build.
    r"(?:relief=\[([-\d.]+) ([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+"
    r"relief_terms=\[([-\d.]+) ([-\d.]+)\]\s+)?"
    r"temp_mean4=([-\d.]+)\s+datum_mean4=([-\d.]+)\s+anchor=([-\d.]+))?"
    r"(?:\s+temp=-\s+note=\"([^\"]*)\")?"
    # #769: the wind map's tail. wind_ramp= is the span the colours and arrow lengths run over,
    # priced from the GROUND's floor and ceiling, not the file's rows (else Venus paints its
    # whole world in the bottom 3% of the palette); wind_cells= is the only observable the
    # arrows have. Same dash law as temp=: wind=- plus a note naming which absence.
    # #772/#777: WHICH rows drew those arrows -- bands or the uniform grid -- which wind_cells=
    # alone cannot tell apart. In the SAME group as wind=: src/surfmap.cpp prints all eight
    # columns in one row, so a tail that stops halfway is a broken row, not an older build's
    # wind row (splitting them let a half-parsed row read as a wind row and lose its pins).
    r"(?:\s+wind=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+wind_ends=\[([-\d.]+) ([-\d.]+)\]\s+"
    r"wind_ramp=\[([-\d.]+) ([-\d.]+)\]\s+"
    r"wind_rows=(\d+)\s+wind_cells=(\d+)"
    r"\s+wind_bands=(\d+)\s+wind_arrow_rows=(\d+)\s+wind_rows_from=(grid|bands))?"
    r"(?:\s+wind=-\s+note=\"([^\"]*)\")?"
    # #1571: the biome census -- each named bucket's share of the picture's AREA, cos-lat weighted,
    # empty buckets left out. Refused as temp=/wind= are (a dash plus a note naming which absence);
    # census and note are one alternation, so a row carrying both cannot parse at all.
    r"(?:(?:\s+biome=-)(?:\s+note=\"([^\"]*)\")?"
    r"|(?:\s+biome=([a-z]+=[\d.]+(?:,[a-z]+=[\d.]+)*)))?"
    # #839: did THIS bake sample the ground's heights, or reuse the previous bake's grid? The
    # column prints after every tail because the tails above are positional. `-` is an absent
    # QUESTION, not a miss. The group is deliberately NOT optional, so a row that lost the
    # column stops matching; anchor_src= is only here so the match can reach past it.
    r"(?:\s+anchor_src=\"[^\"]*\")?"
    r"\s+elev_cache=(hit|miss|-)"
    # sweep_ms= is this bake's own cost, printed after every tail and never dashed (#1448).
    r"\s+sweep_ms=([-\d.]+)"
)
# --surfmap-log's SECOND tag: the sites the Surface Map window actually marks
# (src/gameui.cpp), on a 1 s gate. [surfmap]'s sites= counts a different file's filter and
# cannot see a draw loop that draws nothing (#1133), so every row carries marks=.
# lon/lat are the degrees the mark's pixel comes from, not the pixel (lon unwraps to
# [0, 360)); kind= is the glyph, label= what happened to its name, side= which patch it
# took -- the only part of the declutter a log can show.
SURFMARK_RE = rowRE(
    r"\[surfmark\]\s+t=([\d.]+)s\s+body=\"([^\"]*)\"\s+marks=(\d+)"
    r"(?:\s+id=\"([^\"]*)\"\s+kind=\"([^\"]*)\"\s+label=\"([^\"]*)\"\s+side=\"([^\"]*)\""
    r"\s+twin=(\d)\s+lon=([-\d.]+) deg\s+lat=([-\d.]+) deg)?"
)
# --surfmap-log's THIRD tag: the ground-track arrow #1283 draws off the ship dot, from the
# same six numbers the draw call uses (src/gameui.cpp). east/north are the COM's velocity in
# the body's ROTATING frame at the SUB-SATELLITE point -- not the inertial velocity the orbit
# lines use, which is why a hull parked on the deck prints hs=0.00. hdg and arrow= dash when
# no arrow was drawn; arrow= is the pixel length after surfTrackArrow's clamps, so the floor
# and ceiling the player sees are testable without reading pixels.
SURFV_RE = rowRE(
    r"\[surfv\]\s+t=([\d.]+)s\s+body=\"([^\"]*)\"\s+east=([-\d.]+) m/s\s+"
    r"north=([-\d.]+) m/s\s+hs=([-\d.]+) m/s\s+hdg=([-\d.]+|-) deg\s+arrow=([-\d.]+) px"
    r"\s+nose=([-\d.]+) deg"
)
# --solar-log (tick.cpp's kGateSolar): the star as the world states it, and the ground
# under the hull. A dashed albedo or bb_T is NOT a zero -- that body authors no bond
# albedo (#722). Also the only end-to-end read of src/solar.h, so a CHECK can re-derive
# the black-body balance and fail if the C++ spells sigma or the /4 differently.
SOLAR_RE = rowRE(
    r"\[solar\]\s+t=([\d.]+)s\s+star=\"([^\"]*)\"\s+dist=([-\d.e+]+|-) m\s+"
    r"flux=([-\d.e+]+|-) W/m2\s+elev=([-\d.]+|-) deg\s+flat=([-\d.e+]+|-) W/m2\s+"
    r"body=\"([^\"]*)\"\s+albedo=([-\d.]+|-)\s+ground_T=([-\d.]+|-) K\s+bb_T=([-\d.]+|-) K"
    # #724 rung C: the ground UNDER THIS HULL right now. Absent is a dash rather than a
    # number: an unpriced knob has no default (groundtemp.h), so a CHECK must ask for None.
    r"\s+underfoot_T=([-\d.]+|-) K"
    # #801: WHICH rung of the ground law priced that number, so a reader can tell that on most
    # of a generated system underfoot_T is our arithmetic and not a source's reading.
    r"\s+underfoot_src=(\"[^\"]*\"|-)"
    r"\s+swing=([-\d.]+|-)\s+lag=([-\d.]+|-)"
    r"\s+air_T=([-\d.]+|-) K"
    # #837: lag is the third knob of the same law, and underfoot_T is a LAGGED answer whenever
    # it is a number. Dash = the file states no lag, NOT a stated zero (which prints 0.0000 =
    # "this ground peaks at noon"). #724 rung D closes the row as arithmetic:
    # air_T = prof_T + follow * w * (underfoot_T - prof_T).
    r"\s+prof_T=([-\d.]+|-) K\s+w=([-\d.]+|-)\s+follow=([-\d.]+|-)"
)
# --slew-log (vehicle.cpp slew_log): the attitude target the autopilot steers toward, in
# the ship's own frame; pairs with --plane-log's n_orb, so a prograde hold that aims at the
# ground's motion shows up as a target sitting off the plane. stick= is the manual keys'
# demand, -1..1, printed whether or not a law is latched -- under a latched law the hand is
# still an asker (#1137).
SLEW_RE = rowRE(
    r"\[slew\]\s+t=([\d.]+)\s+mode=(\S+)\s+stick=\[([-+\d. ]+)\]\s+E=([-\d.]+)\s+rad\s+\([-\d.]+ deg\)\s+"
    # #421: the rate split on the frame the law drives -- the axis that closes the error, the
    # nose axis (an uncommanded roll), and the third. "The actuators MOVED the hull" cannot be
    # asked of E alone: E also rises when nothing acts and the target merely drifts.
    r"w_slew=([-\d+.]+)\s+w_roll=([-\d+.]+)\s+w_third=([-\d+.]+)\s+\|w\|=([-\d+.]+)\s+"
    # #608's two pointing authorities: what the actuators can lever THIS tick (TVC rides the
    # armed thrust, so a coasting TVC-only hull reads 0) and what the ignited stage could lever
    # at full throttle. Tells "cannot turn" from "not burning".
    r"alpha=([-\d.]+)\s+alpha_full=([-\d.]+)\s+Ieff=([-\d.]+)\s+"
    r"w_des=([-\d+.]+)\s+w_cap=(\S+)\s+.*?"
    # #599's torque pair: what the stick and latched laws summed for the last actuated substep,
    # and what was delivered, measured off the forces those passes bill. ask >> spent is the
    # hardware refusing; spent > ask is a gimbal holding last substep's aim; ask == 0 with
    # E > 0 is a law handed no authority at all.
    r"tau_ask=([-\d.]+)\s+tau_spent=([-\d.]+)\s+.*?"
    r"nose=\[([-\d.+]+) ([-\d.+]+) ([-\d.+]+)\]\s+"
    r"target=\[([-\d.+]+) ([-\d.+]+) ([-\d.+]+)\]"
)
# The SAME --slew-log prints a different row while kill-rot is latched
# (vehicle.cpp:3948): no target, so no error E, no alpha, no nose/target pair -- only the
# rate it is fighting and the torque pair. Parsed into the same list (mode="killrot")
# because the question is #595's: did a law ASK, did the hardware SPEND, did the hull
# RESPOND. Keys the row omits are None, so a case that mixes modes names its mode.
KILLROT_RE = re.compile(
    r"\[slew\]\s+t=([\d.]+)\s+mode=killrot\s+stick=\[([-+\d. ]+)\]\s+\|w\|=([-\d.]+)\s+rad/s\s+"
    r"w=\[([-+\d. ]+)\]\s+tau_ask=([-\d.]+)\s+tau_spent=([-\d.]+)"
)
# ... and a third while ONLY the manual stick is held (#1130): no latched law, so again no
# E, no alpha and no nose/target pair -- but the stick's own ask, the rate, and the same
# torque pair. stick= is roll / pitch / yaw, -1..1.
STICK_RE = re.compile(
    r"\[slew\]\s+t=([\d.]+)\s+mode=stick\s+stick=\[([-+\d. ]+)\]\s+"
    r"\|w\|=([-\d.]+)\s+rad/s\s+"
    r"w=\[([-+\d. ]+)\]\s+tau_ask=([-\d.]+)\s+tau_spent=([-\d.]+)"
)
# The fourth shape --slew-log prints (#1474): a latched law with nothing to point at, so the
# row IS the refusal. Its own list, not rows in `slew`: 19 cases do arithmetic over every row
# of that list, so a None-valued refusal there raises inside max() instead of saying so.
SLEWREFUSE_RE = rowRE(
    r"\[slew\]\s+t=([\d.]+)\s+mode=(\S+)\s+(no-target|no-frame)"
)
# --perf's frame-cost record (#676): one row per window, every number a per-frame average,
# parsed so a build can be DIFFED against a build instead of read as prose at exit. win= is
# in the row because the window is gated on wall seconds and cannot close mid-frame, so
# windows are not equal length when the frame rate moves. A case may assert only the SHAPE
# (the six phases sum to work, render's five halves sum to render); absolute costs are
# wall-clock readings off a shared box, so a timing CHECK would be flaky.
PERF_KEYS = ("t", "win", "frames", "fps", "work", "events", "logic", "jobs",
             "refresh", "render", "present", "paint", "composite", "ui",
             "imgui_gl", "tail", "ticks", "ms_per_tick", "idled",
             "draws", "worst", "over")
PERF_INT_KEYS = ("frames", "ticks", "idled", "over")
PERF_RE = rowRE(
    r"\[perf\]\s+t=([\d.]+)s\s+win=([\d.]+)s\s+frames=(\d+)\s+fps=([-\d.]+)\s+"
    r"work=([-\d.]+)ms\s+events=([-\d.]+)ms\s+logic=([-\d.]+)ms\s+"
    r"jobs=([-\d.]+)ms\s+refresh=([-\d.]+)ms\s+render=([-\d.]+)ms\s+"
    r"present=([-\d.]+)ms\s+paint=([-\d.]+)ms\s+composite=([-\d.]+)ms\s+"
    r"ui=([-\d.]+)ms\s+imgui-gl=([-\d.]+)ms\s+tail=([-\d.]+)ms\s+"
    r"ticks=(-?\d+)\s+ms/tick=([0-9.]+|-)\s+idled=(\d+)\s+"
    r"draws=([-\d.]+)\s+worst=([-\d.]+)ms\s+over=(\d+)"
)
# Game::toast mirrors every on-screen message to stdout ("the on-screen toast is transient,
# the log is not"), so a hotkey that only changes a flag still leaves an observable line.
# Parsed as plain strings: what a case wants is which messages appeared and in what order.
TOAST_RE = rowPat(r"\[toast\] (.*)")
ATT_RE = rowRE(
    r"\[attlog\]\s+t=([\d.]+)s\s+"
    r"nose=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\]\s+"
    r"right=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\]\s+"
    r"up=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\]\s+"
    r"w=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\]\s+"
    r"\|w\|=([-\d.]+) rad/s"
    # #1056: WHICH model wrote the row -- 0 Bullet integrated it, 1 it coasted on its
    # conic, 2 it is a frozen park (pose pinned to the node, rate left over from the world
    # it left). Mandatory: vehicle.cpp prints it on every row, so a row without it is a bug.
    r"\s+railed=(\d)"
)
EVA_RE = rowRE(
    r"\[evalog\]\s+t=([\d.]+)s\s+mode=(\w+)\s+grounded=(\d)\s+"
    r"pos=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+"
    r"vel=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+"
    r"face=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+alt=([-\d.]+) m"
    # #1688: how far the suit sits under (+) or over (-) the ground it is DRAWN on --
    # Bullet hulls live at collider_depth, the leaves that get drawn live deeper.
    r"\s+sink=([-\d.]+) m"
    # Mandatory from viewyaw= through ladder=: tick.cpp's single printf emits all four on
    # every row, so a row missing one is the printer losing a column, not an older log.
    r"\s+viewyaw=([-\d.]+)\s+rcs=(\d+)\s+mass=([-\d.]+)kg\s+ladder=(\d+)"
    # #1158: how far off the grabbed ladder's line the body actually hangs, along
    # the ladder's out normal. Optional because only ladder rows print it at all.
    r"(?:\s+hangoff=([-\d.]+) m)?"
)
# --water-log (src/tick.cpp, #1650): depth= is the COM's signed height against the sea
# sphere (+ = under), vol=/frac= sum the per-part displaced volume and their fractions (so
# frac passes 1 on a multi-part hull), vrel= is speed through the corotating water.
WATER_RE = rowRE(
    r"\[water\]\s+t=([\d.]+)s\s+depth=([-\d.]+) m\s+vol=([-\d.]+) m3\s+frac=([-\d.]+)\s+"
    r"Fb=([-\d.]+) N\s+Fd=([-\d.]+) N\s+vrel=([-\d.]+) m/s\s+wet=([01])"
)
# printImpact (src/tick.cpp): a contact past kHardImpactSpeed, water entry included
# (kind=splash). impulse= prints '-' there because an entry has no manifold behind it, and
# other= says `terrain` for a splash as it does for a ground hit.
FLASH_RE = rowRE(
    # No 's' suffix on t=: printImpact emits t=%.3f then jumps to ship=, unlike the
    # per-timestep logs.
    r"\[flash\]\s+t=([\d.]+)\s+ship=\"([^\"]*)\"\s+active=([01])\s+kind=(\w+)\s+"
    r"part=(\S+)\s+uid=(\d+)\s+speed=([-\d.]+)\s+impulse=(\S+)\s+"
    r"other=(ship:\"[^\"]*\"|\S+)\s+point=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+"
    r"n=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]"
)
# applyWaterForces via tick.cpp's --water-log gate (#1666): one row per WET part behind the hull
# row, which can only show the SUM -- so nothing could ask which part the waterline cut. A part
# clipping to zero volume prints nothing: a row set is "the wet parts", not "all of them".
WATERPART_RE = rowRE(
    r"\[waterpart\]\s+t=([\d.]+)s\s+part=(\S+)\s+uid=(\d+)\s+"
    r"vol=([-\d.]+)\s+m3\s+frac=([-\d.]+)"
)
# applyImpactCost (src/tick.cpp, #1555): emitted only when a law actually stopped a part, so
# an empty list is the claim that a hit was free, not that nothing printed.
DAMAGE_RE = rowRE(
    r"\[damage\]\s+t=([\d.]+)\s+ship=\"([^\"]*)\"\s+part=(\S+)\s+uid=(\d+)\s+"
    r"health=(-?\d+)\s+speed=([-\d.]+)\s+kind=(\w+)"
)
# reportLostVessel (src/game.cpp): where a hull stops being a flight (#1553's cliff, #1666's
# splash floor). Both shapes of the tag are parsers -- the roster line reads crew coming HOME,
# not the vessel's end -- because the unread-row guard names a [lost] line no shape covers (#408).
LOST_RE = rowRE(
    r"\[lost\]\s+t=([\d.]+)\s+vessel='([^']*)'\s+speed=([-\d.]+)\s+"
    r"experiments_lost=(\d+)\s+crew_home=(\d+)\s+active=([01])"
)
LOST_ROSTER_RE = rowRE(
    r"\[lost\]\s+(\d+) crew returned to the roster from '([^']*)' carrying (\d+) finding\(s\)"
)
# build_start_vehicles (src/vehicle.cpp, #1518): the pad a --startship bed stands on. deck_m
# is what that site lifts everything standing on it, so a bed bounds a height against its own
# stand instead of the survey figure the site carries this month; "-" = an orbiting site's.
# ground_asl=/wet= (#1685 P0) are the ground UNDER the stand, metres above the datum and
# whether that sits below it -- below sea where a body authors one; "-" on a DRIVEN site
# (orbital or air), which has no fixed surface position to stand on.
BEDPAD_RE = rowRE(
    r'\[bedpad\]\s+ship="([^"]*)"\s+body=(\S+)\s+site=(\S+)\s+'
    r"deck_m=([-+\d.]+)\s+hdg_site=([-+\d.]+)\s+hdg_asked=([-+\d.]+)"
    r"(?:\s+spawn_along=([-+\d.]+))?"
    r"\s+ground_asl=([-+\d.]+)\s+wet=([-01])"
)
# --ground-line (buildings.cpp groundLineProbe, #1535): a walked line across one site,
# one row per sample. ray=none = the collision world has nothing here; wheel= is what
# Vehicle::groundContact answers, the higher of the collider and the analytic surface.
GLINE_RE = rowRE(
    # ray= needs its own \s*: the printer pads that field (%+8.3f), so a site whose
    # ground stands under 100 m ASL emits "ray= +9.302" and every hit row used to be
    # refused -- only ray=none rows parsed (seen when #1655 moved ksc_runway 161 m -> 13 m).
    r"\[gline\]\s+d=\s*([-+\d.]+)\s+ana=\s*([-+\d.]+)\s+ray=\s*(none|[-+\d.]+)"
    r"(?:\s+over_ground=\s*([-+\d.]+))?\s+wheel=\s*([-+\d.]+)"
    r"(?:\s+tilt=\s*([-+\d.]+))?"
)
# --sky-dim-log (render.cpp skyGain, #1484): the sun-in-view gate and the one low-passed
# number it drives. fade= is what the sky carries BETWEEN frames, the state a world change
# used to inherit and now zeroes (#1484).
SKYDIM_RE = rowRE(
    r"\[skydim\]\s+t=([\d.]+)s\s+sun_off=([-\d.]+)\s+limb=([-\d.]+)\s+"
    r"in_view=([-\d.]+)\s+lit=([-\d.]+)\s+fade=([-\d.]+)\s+gain=([-\d.]+)"
)
# --sun-place (#1583): the star's elevation over one named place, sign kept -- a negative
# reading says the pose is night, which pixel luma gets wrong both ways. A body with no
# star dashes both columns rather than answering 0, which would read as a sunrise.
SUN_RE = rowRE(
    r"\[sun\]\s+t=([\d.]+)s\s+body=\"([^\"]*)\"\s+place=([-+\d.]+),([-+\d.]+)\s+"
    r"elev=([-+\d.]+|-)\s+deg\s+subsolar=([-+\d.]+,[-+\d.]+|-)"
)
# --leg-log (#1158): one row per suspension element -- a gear wheel or a leg footpad -- and
# where its own DRAWN contact face sits relative to the ground. gap= is that distance ("air"
# when the contact ray misses), comp= the compression the ride height comes from, travel= the
# authored stroke, k= and c= the rates the ground pass is actually USING, which strut sizing
# raises past a designed ride (#1215). A row from the airborne branch (gap=air, no comp=) does
# not match, so every parsed row has a real gap and comp.
LEGLOG_RE = rowRE(
    r'\[leglog\]\s+t=([\d.]+)s\s+ship="(.+?)"\s+(leg|gear)\s+uid=(\d+)\s+'
    r"mesh=([-\d.]+) m\s+gap=([-\d.]+) m\s+"
    r"comp=([-\d.]+) m\s+travel=([-\d.]+)\s+"
    r"slide=([-\d.]+) drawgap=([-\d.]+)\s+"
    r"sleeve=([-\d.]+)\s+"
    r"k=([-\d.]+) N/m\s+c=([-\d.]+) N s/m"
    # c= is NOT optional: the printer and this parser ship in the same tree, so a row without it
    # is a printer that lost the column, not a field nobody asked for. Same shape as POWER_RE's
    # net=. slide=/drawgap= are held to the same rule (#1166): an optional column cannot tell a
    # strut that stopped telescoping from one that was never asked to. sleeve= too (#1302): the
    # number comes off the draw, so a strut that stopped wearing its oleo sleeve reddens a case
    # instead of leaving the gap looking like a def that never asked for a sleeve.
)
# --ground-log (vehicle.cpp logGroundContact): the force half of --leg-log (#1260), one row per
# contact per SUBSTEP. Columns are non-optional for the same reason as above: printer and parser
# ship in one tree. gap=/drawgap= are the point of #1268: comp= is clamped at 1.25 x travel by
# applyGroundForces, so once a strut is solid on its stop that column stops telling the truth
# about depth. gap= keeps counting (travel minus the UNCLAMPED stroke) and drawgap= is the face
# the player sees; both run ALONG the strut rather than vertically.
GRNDLOG_RE = rowRE(
    r'\[grndlog\]\s+t=([\d.]+)s\s+ship="(.+?)"\s+(leg|gear)\s+uid=(\d+)\s+'
    r"arm=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+"
    r"n=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+"
    r"Fn=([-\d.]+) Ft=([-\d.]+)\s+"
    r"roll=([-\d.]+) pitch=([-\d.]+) yaw=([-\d.]+)\s+"
    r"comp=([-\d.]+) gap=([-\d.]+) drawgap=([-\d.]+) slip=([-\d.]+)"
)
DRAINLOG_RE = rowRE(
    r"\[drainlog\]\s+t=([\d.]+)s\s+dt=([\d.]+)s\s+ship=\"([^\"]*)\"\s+"
    # The gN= list is spelled rather than eaten by `(.*)`: with a catch-all the tail guard
    # has nothing to refuse, so a printer that lost "kg/s" or a rate's key still read a row
    # (#1459). 1492 real rows across the battery match this form and nothing else.
    r"thrust=([-\d.]+)N((?:\s+g\d+=[-\d.]+)*)\s+kg/s"
)
# --power-log (vehicle.cpp power_log): the whole electrical model in one row. gen/const_draw
# are watts, charge/capacity watt-hours pooled across the battery parts; powered= gates the
# reaction wheels, so no power means no attitude control. charge MOVES by
# (gen - const_draw - active - prop) x dt, so active= and prop= are those terms printed rather
# than inferred (#643, #1605): what the hull is BILLING, not what its drums or discs are rated at.
POWER_RE = rowRE(
    r"\[powerlog\]\s+t=([\d.]+)s\s+ship=\"([^\"]*)\"\s+powered=(\d+)\s+"
    r"gen=([-\d.]+)W\s+solar=([-\d.]+)W\s+sunlit=(\d)\s+"
    r"const_draw=([-\d.]+)W\s+charge=([-\d.]+)Wh\s+"
    r"capacity=([-\d.]+)Wh\s+active=([-\d.]+)W\s+prop=([-\d.]+)W\s+net=([-\d.]+)W"
    # #659: the net powerTick balanced on, so a readout quotes a printed figure instead of
    # re-adding the terms. NOT optional: printer and parser ship in the same tree, so a row
    # missing the field is a printer that LOST it, and the strict arm makes that a row #408
    # names rather than a None nobody asked for.
    # #1050: solar= is the variable half of gen (printed rather than inferred, like active=),
    # and sunlit= is the hull's shadow record -- the only way a case can tell "Kerbin is
    # between me and the star" from "my panels face the wrong way", which solar= alone cannot.
)
# --prop-log (vehicle.cpp prop_log): one row per DISC (#1619). omega=/step=/spin= come off
# the LAST painted frame, so a bed reads what the renderer did rather than what the law
# wanted -- the same rule as --leg-log's sleeve=. step= is the strobe check: one frame's turn.
PROPLOG_RE = rowRE(
    r"\[proplog\]\s+t=([\d.]+)s\s+ship=\"([^\"]*)\"\s+uid=(\d+)\s+armed=(\d)\s+"
    r"thrust=([-\d.]+)N\s+watts=([-\d.]+)W\s+air=([-\d.]+)kg/s\s+wake=([-\d.]+)m/s\s+"
    r"bound=(shaft power|blades|no air|-)\s+omega=([-\d.]+)\s+step=([-\d.]+)\s+spin=([-\d.]+)\s+"
    r"swung=([-\d.]+)"
)
# --dv-log (vehicle.cpp dv_log): the running delta-v budget, cumulative since the ship
# existed. dv_del integrates the force the integrator was handed, dv_rocket the Tsiolkovsky
# cost of the propellant drained, dv_along the delivered impulse projected onto the velocity.
# mass is the ANALYTIC ship (getMass); hullmass is the compound Bullet accelerates, rebuilt
# only past kMassRebuildFrac -- they differ BY DESIGN, so pin the band, not a tolerance. A
# case takes the DIFFERENCE between two rows: that is one burn. dv_left is the coarse
# one-burn getDeltaV() (#41); dv_staged is the staged plan (#948), monotone under a stage press.
DV_RE = rowRE(
    r"\[dv\]\s+t=([\d.]+)s\s+ship=\"([^\"]*)\"\s+mass=([-\d.]+)\s*kg\s+"
    r"hullmass=([-\d.]+)\s*kg\s+thrust=([-\d.]+)N\s+dv_del=([-\d.]+)\s+"
    r"dv_along=([-\d.]+)\s+dv_rocket=([-\d.]+)\s+prop=([-\d.]+)\s*kg\s+"
    r"ve=([-\d.]+) m/s\s+dv_left=([-\d.]+)\s+m/s\s+dv_staged=([-\d.]+)\s+m/s"
)
# --mass-log (vehicle.cpp mass_log): one line per VEHICLE per sample, so the fleet's mass
# adds up -- a decoupler hands its subtree to a new Vehicle, so the active ship's rows alone
# cannot show whether a split kept the mass it moved (#367). hullmass is absent for a hull out
# of the world, and railed= is printed on every row so its absence stays a stated fact.
MASS_RE = rowRE(
    r"\[mass\]\s+t=([\d.]+)s\s+ship=\"([^\"]*)\"\s+parts=(\d+)\s+"
    r"mass=([-\d.]+)\s*kg(?:\s+hullmass=([-\d.]+)\s*kg)?\s+railed=(\d)"
)
# --map-log (gameui_map.cpp): what the orbital map's rail cache is holding, once a pass
# (#1471). rails= is read AFTER the pass pruned, keys= is what the live lists allow.
MAPRAIL_RE = rowRE(
    r"\[maprail\]\s+t=([\d.]+)s\s+rails=(\d+)\s+hulls=(\d+)\s+keys=(\d+)"
    r"\s+pruned=(\d+)\s+total=(\d+)"
)
# --fleet-log (tick.cpp): every hull on ONE tick, in the focus body's inertial node (#1250).
# pos/vel are that hull's state in the frame named by node=, so two rows at the same t can be
# differenced directly -- the only way to see a hull being re-expressed; rel is its offset from
# the ACTIVE hull, the distance the player watches. node= is in the row because that frame
# follows the FOCUS body: rows either side of an SoI handoff sit in different frames. t is
# printed to microseconds because a case divides a position delta by a time delta, and
# millisecond rounding on t alone is worth ~1000 m^2 of residual at 2 km/s.
FLEET_RE = rowRE(
    r"\[fleet\]\s+t=([\d.]+)s\s+ship=\"([^\"]*)\"\s+active=(\d)\s+rails=(\d)\s+"
    r"frame=\"([^\"]*)\"\s+node=\"([^\"]*)\"\s+pos=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+"
    r"vel=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+"
    r"rel=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+d=([-\d.]+)\s+m"
)
# The gear latch (#1305): one row per G press. refused= is absent when the latch moved, so
# both readings a case cares about ("standing on its gear, so this press must do nothing" and
# "this one stowed it") are visible without scraping the toast. bearing= is the gate the game
# itself used -- any gear wheel or leg carrying load -- NOT what grounded= asks: a hull rolling
# out at 50 m/s is not grounded and still must not lose the wheels under it.
# --spin-log (vehicle.cpp spin_log): the hull's rotational state, on two lines -- kinematics
# and the tidal gravity torque. #1305 needs the pair: stowing gear re-homes mass inside the
# compound, and a gravity law pulling at the authored mounts bills thousands of N m for a hull
# nobody touched. Each regex stays inside one line; parse_spin pairs them by order.
SPIN_RE = rowRE(
    r"\[spin\]\s+t=([\d.]+)s\s+ship=(\S+)\s+parts=(\d+)\s+mass=([-\d.]+)\s*kg\s+"
    r"com=\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]\s+railed=(\d)"
    r"(?:\s+\|v\|=([-\d.]+) m/s)?"
    r"(?:\s+w=\[([-\d.e+]+) ([-\d.e+]+) ([-\d.e+]+)\])?"
    r"(?:\s+\|w\|=([-\d.e+]+) rad/s)?"
)
SPIN_TAU_RE = re.compile(r"\[spin\]\s+tidal gravity torque \|tau\|=([-\d.e+]+)")
GEAR_RE = rowRE(
    r"\[gear\]\s+t=([\d.]+)s\s+ship=\"([^\"]*)\"\s+stowed=(\d)\s+"
    r"wheels=(\d+)\s+legs=(\d+)\s+bearing=(\d)"
    r"(?:\s+refused=(\w+))?"
)
DRAG_RE = rowRE(
    r"\[drag\]\s+t=([\d.]+)s\s+alt_asl=([-\d.]+) m\s+rho=([-\d.e+]+) kg/m3\s+"
    r"\|v\|=([-\d.]+) m/s\s+\|F\|=([-\d.]+) N"
    r"(?:\s+\|L\|=([-\d.]+) N)?(?:\s+L_up=([-\d.]+) N)?(?:\s+Up=([-\d.]+))?"
    r"(?:\s+\|tau\|=([-\d.]+) Nm)?"
    r"\s+Cd=([-\d.]+)"
    r"(?:\s+A=([-\d.]+) m2)?(?:\s+(?:AoA=([-\d.e+]+) deg|AoA=-))?"
    r"(?:\s+Chute=([-\d.]+) m2)?"
    # #560: Induced= dashes with the flow fields now. Like the other dashed-with-units
    # fields, the dash carries no unit, so it needs its own branch: [-\d.]+ would eat the
    # '-' and float() would throw.
    r"(?:\s+(?:Induced=([-\d.]+) m2|Induced=-))?"
    r"(?:\s+(?:Beta=([-\d.e+]+) deg|Beta=-))?"
    r"(?:\s+(?:CpL=([-\d.e+]+) m|CpL=-))?"
    # The lift pair (#454) prints as a unit -- both numbered or both dashed
    # (src/tick.cpp) -- so it is one optional group, not two.
    r"(?:\s+(?:CLa=([-\d.e+]+) m2/rad|CLa=-)\s+(?:SM=([-\d.e+]+) m|SM=-))?"
    # #455: the lifting/steering surfaces' OWN form-drag CdA, printed last so every older
    # parser keeps working. Before it that bill was inside A=/Cd=, so a case could not tell
    # "the body is blunt" from "the wings are being charged as plates". #559 dashes it.
    r"(?:\s+(?:Profile=([-\d.]+) m2|Profile=-))?"
    # #455: the lever of the COMBINED form drag (hull + surfaces), signed, printed
    # numbered or dashed -- one group, not two, because it prints as one reading.
    r"(?:\s+(?:FormCp=([-\d.e+]+) m|FormCp=-))?"
    # #552 A3: the AIR at the altitude this line names -- what the body's profile says there
    # (drag.h through vehicle.h:dragAtm) -- plus the Mach number of the air-relative flow.
    # One group, not four: the game prints all four together or dashes all four (no air).
    # These need a DIGIT-anchored pattern, unlike the [-\d.]+ used above: those carry a
    # trailing unit, so a dashed "AoA=-" cannot match the numeric branch. These have none,
    # and a bare "-" does match [-\d.]+ -- so the dashed row parsed as T=- and float() threw.
    r"(?:\s+(?:T=(-?\d+(?:\.\d+)?) p=(-?\d+(?:\.\d+)?) a=(-?\d+(?:\.\d+)?)"
    r" Mach=(-?\d+(?:\.\d+)?)"
    r"|T=- p=- a=- Mach=-))?"
    # #694: Ld= -- the air's force split about the air-relative flow, L over D, which is the
    # ratio a glide ratio equals. Since #699 it is also what |L| over the CHARGED bills gives
    # (q x (1.2 CdA + Induced + Profile)); over the RAW A=/Cd= product the same recipe reads
    # higher by the --drag-cd factor, which the line prints un-multiplied. Unitless, so the
    # numeric branch is digit-anchored and the dashed alternative is spelled out.
    r"(?:\s+(?:Ld=(-?\d+(?:\.\d+)?)|Ld=-))?"
    # #947: SideCdA=/SideCp= -- the crossflow normal bill on the parts the along-flow union
    # hides, and its signed lever. One group: tick.cpp prints the pair together off the same
    # lastDragAlphaValid gate as AoA, because the reading is meaningless without a flow to be
    # perpendicular to. Printed LAST so older parsers keep matching. Both carry a trailing
    # unit, so the wide [-\d.]+ class is safe (see the digit-anchored T=/p=/a=/Mach= note).
    r"(?:\s+(?:SideCdA=([-\d.]+) m2 SideCp=([-\d.e+]+) m|SideCdA=- SideCp=-))?"
    # #1097: BodyCdA=/BodyCp= -- the hull's OWN normal force (body lift: authored body_lift x
    # the EXPOSED silhouette x cos a, SIGNED: negative is net downforce) and its CdA-weighted
    # lever. One group like the Side pair, appended last, both unit-anchored.
    r"(?:\s+(?:BodyCdA=([-\d.e+]+) m2 BodyCp=([-\d.e+]+) m|BodyCdA=- BodyCp=-))?"
    # #1207: JetA= -- m2 of air-breathing INTAKE THE FLOW ACTUALLY REACHES on this hull (each
    # engine's authored jet_intake_area times how much of its own shadow the silhouette union
    # let through: Vehicle::lastJetCaptureArea). The thrust law still meters the burn against
    # the authored mouth at free-stream density wherever the part sits, so a nacelle behind pod
    # and tank prints 0.000 while its engine pushes as if the mouth were on the nose -- the gap
    # #1207 wants billed. Dashed with no usable flow; unit-anchored on m2.
    r"(?:\s+(?:JetA=([-\d.]+) m2|JetA=-))?"
    # #1221: tas= -- the speed the row's forces were actually paid on. |v| on the same line is
    # speed over the GROUND; where the body authors wind the two differ by more than a factor
    # of two in q, so arithmetic off |v| squares the wrong number.
    # #1222: FlowL=/FlowD= -- lastFlowLift/lastFlowDrag as numbers, not only as their ratio
    # Ld=. |L| counts only the lifting PARTS' vectors while Ld= resolves the WHOLE aero force
    # (hull included) about the flow, so sqrt(FlowL^2 + FlowD^2) IS |F| and FlowL - |L| is the
    # hull's own share -- the "is my fuselage helping?" number. One group for all three, off
    # the same lastDragAlphaValid gate as AoA; printed last so older parsers keep matching.
    r"(?:\s+(?:tas=([-\d.]+) m/s FlowL=([-\d.]+) N FlowD=([-\d.]+) N"
    r"|tas=- FlowL=- FlowD=-))?"
    # #1258: tauR=/tauP=/tauY= -- the aero torque resolved on the HULL's own axes (roll about
    # the nose, pitch about right, yaw about up: [grndlog]'s vocabulary, #1260). |tau| prints a
    # vector's SIZE, so on a hull rolling down a runway that size is almost all pitch and no
    # column said which axis any of it was on. Same gate, printed last. %+.1f prints a leading
    # +, so the class carries + as well as -.
    r"(?:\s+(?:tauR=([-+\d.]+) tauP=([-+\d.]+) tauY=([-+\d.]+) Nm|tauR=- tauP=- tauY=-))?"
    # #1290: Fright=/Fup=/Fnose= -- the aero FORCE resolved on those same hull axes. The row has
    # |F| (a magnitude) and the flow pair (a split about the FLOW), so at a few degrees of
    # sideslip nothing said which way ACROSS the hull the air pushes. +right is the pilot's
    # right (attitudeBasis()[0] is the port side), and sqrt(Fright^2 + Fup^2 + Fnose^2) IS |F|.
    # Same gate, printed last.
    r"(?:\s+(?:Fright=([-+\d.]+) Fup=([-+\d.]+) Fnose=([-+\d.]+) N"
    r"|Fright=- Fup=- Fnose=-))?"
    # q= / qpeak= -- the whole-hull dynamic pressure the row's forces were billed in, and the
    # largest q this hull has ever stood in (max-Q: the figure an airframe is sized against).
    # Two shapes, deliberately unlike every column above. q= never dashes: rho= on the same row
    # is already a number and 0 is that column's own reading for "no air". qpeak= dashes when
    # the hull has never met air, because q = 0 is ALSO what a hull parked in still air prints
    # legitimately and a never-flown hull must not claim that reading.
    r"(?:\s+q=([-\d.]+) Pa (?:qpeak=([-\d.]+) Pa|qpeak=-))?"
    # #1373: SideArm=/BodyArm= -- how long each aero family's lever IS, as that family's torque
    # over its own force. SideCp=/BodyCp= are dot(r, nose): a signed station AHEAD of the COM,
    # which is NOT the length a torque was bought with. Neither column brackets the other. Each
    # dashes on its OWN condition, so the two branches are separate: lastDragAlphaValid dashes
    # both, and a family with no line of action to quote dashes just its Arm -- a printed 0.00
    # is then a reading, not an absence. Both carry a trailing " m". Appended last.
    r"(?:\s+(?:SideArm=([-\d.]+) m|SideArm=-)\s+(?:BodyArm=([-\d.]+) m|BodyArm=-))?"
    # #1387: CpLArm=/FormArm= -- the same lever for the two AXIAL columns. CpL=/FormCp= (already
    # in the row) are dot(r, nose): where along the nose the axial bill sits. For a force that
    # points ALONG the flow that is the component of the offset that turns nothing, so the two
    # columns can be far apart. CpLArm is the hull union's axial force alone, FormArm that force
    # plus every surface's own planform drag. Same dash machinery as the pair above. Printed last.
    r"(?:\s+(?:CpLArm=([-\d.]+) m|CpLArm=-)\s+(?:FormArm=([-\d.]+) m|FormArm=-))?"
    # rowRE's tail guard is why no column above needs a hand-written dash arm and why "printed
    # last" is not a rule here: a column that fails to match drops the ROW, named by #408.
)
# --force-log's header row (src/tick.cpp): what the aero pass billed, and whether the per-force
# list it billed adds up to the force and torque the ship actually got. dF=/dTau= are the
# closures, not measurements -- on a correct frame they are 0 -- so asserting them asserts "the
# list I can inspect IS the list the ship was pushed by" (#1328). The header prints every force's
# sum, the rows under it the individual forces. Both carry t= and a QUOTED hull="%s": a hull
# named with a space would otherwise make `\S+` swallow the wrong word and read zero rows.
FORCELOG_RE = rowRE(
    r"\[force\] t=([-\d.]+)s hull=\"([^\"]*)\" vecs=(\d+) aero=(\d+) other=(\d+)"
    r" aeroSum F=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\] N"
    r" tau\(R/P/Y\)=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\] Nm"
    r" dF=([-\d.]+) N dTau=([-\d.]+) Nm silent=(\d+)"
)
# One force of that ledger, printed under its header: the kind by name, WHO billed it, the arm
# it was applied at, the force, and the moment that arm buys. Kind names hold spaces, so the
# kind is everything between the timestamp and part=. The part field is one token: a catalogue
# def name, "(bodies_union)" for the hull's axial form drag, or "-" for a force that is not any
# one part's (#1353). A checker needs these because the header's dF= is computed by the same
# code that computes the sum it is checked against: re-summing the rows in python is the only
# independent closure the log offers.
FSROW_RE = rowRE(
    r"\[force\] t=([-\d.]+)s\s+(.+?)\s+part=(\S+)\s+arm=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\] m"
    r" F=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\] N \|F\|=([-\d.]+)"
    r" tauR=([-+\d.]+) tauP=([-+\d.]+) tauY=([-+\d.]+) Nm"
    r"(?: alpha=([-+\d.]+) deg)?"
)
# The rows behind the header that are not forces (#1353): a part that got no row of its own,
# with the route that left it out. Same arm vocabulary as a force row -- the mount, rel COM, on
# (port, up, nose) -- because that separates two parts sharing a def name when a part index is
# banned (#1058). The why= text is the whole point, so it is captured rather than matched: a
# route's sentence may be reworded, its being named at all may not. No $ here because these
# lines are matched inside one big string, and without re.MULTILINE $ means only the end of it.
SILENT_RE = rowPat(
    r"\[force\] t=([-\d.]+)s\s+no bill of its own\s+part=(\S+)\s+"
    r"arm=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\] m"
    r" cdA=([-\d.]+) refused=([-\d.]+) why=(.*)"
)
# --drag-log's control surfaces (src/tick.cpp): one [ctrl] line under each [drag] line, one
# "name[index](axis)=±deg" term per surface the aero pass scored. It carries no t= of its own --
# it prints inside the same log gate -- so parse_ctrl borrows the timestamp of the [drag] row
# above. Every surface prints even at zero travel, so a missing row means the aero pass did not
# run or the part is not a surface, NOT that a surface held at zero.
CTRL_ITEM_RE = re.compile(
    r"([^\s\[]+)\[(\d+)\]\((\w+)\)=([-+]\d+\.\d+)deg"
    # #1219: maxrate= -- the fastest one-substep hinge movement this surface made since the
    # last [ctrl] row, deg/s. Optional so a pre-hinge-law capture still parses. The only way
    # the row can see a slew at all: the gate is 1 s and a hardover at 120 deg/s takes ~0.17 s,
    # so the angle column alone samples the plate already parked at its stop.
    r"(?: maxrate=(\d+(?:\.\d+)?))?")
# #485's [surface] row: one group per lifting or steering part --
# "<label> a=<deg> q=<Pa>[ mach=<n>][ watts=<W>]". The angle is signed into SHIP axes (up
# for a wing or tailplane, right for a fin), NOT each mount's own convention, so a mirrored
# twin pair reads alike and a pair that actually differs is the signal, not the noise.
SURFACE_ITEM_RE = re.compile(
    # #732: the angle carries its own dash when the part met the aero pass but the law has no
    # lift frame to measure it in. It has to be a PARSED absence, not a dropped item: every
    # [surface] reader walks these rows by position, so an unparseable token silently shortens
    # the list and misaligns every later pairing rather than failing.
    r"(\S+) a=(-|[-+]\d+(?:\.\d+)?) q=(\d+(?:\.\d+)?)"
    # #552 A3: this surface's OWN Mach number (its flow speed over the sound speed its air
    # implies). Optional so a run captured before the field still parses.
    r"(?: mach=(\d+(?:\.\d+)?))?"
    # #730: the watts the air is taking off this surface (its own q x its own CdA x its own flow
    # speed). Optional so a pre-#730 capture still parses; the #730 case fails loudly on None
    # rather than reading a 0 that was never printed.
    r"(?: watts=(\d+(?:\.\d+)?))?"
)
SHAKE_RE = rowRE(
    r"\[shakelog\]\s+t=([\d.]+)s\s+a=([-\d.]+) m/s2\s+"
    r"amp=([-\d.]+) m\s+off=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\]"
)
# --cam-log: the camera the render pass left this frame. yaw/pitch are what a --sim-mouse drag
# is supposed to change; rmb= and mmb= (its pan twin, events.cpp) say whether the gesture reached
# the camera at all -- a part window under the cursor eats the drag. hi=/lo= never dash: they are
# the turntable's live stops that pin= compares against, and pitch never lands outside [lo, hi]
# because ComputeView() pulls it back. A body focus narrows both to the backdrop band (#1301).
CAM_RE = rowRE(
    r"\[camlog\]\s+t=([\d.]+)s\s+mode=(\w+)\s+focus=\"([^\"]*)\"\s+"
    r"yaw=([-+\d.]+) rad\s+pitch=([-+\d.]+) rad\s+dist=([-+\d.]+) m\s+"
    r"fwd=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\]\s+"
    r"up=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\]\s+"
    # pole is the angle between the turntable's yaw axis and the local vertical (90 deg = a
    # left/right drag rolls the image instead of orbiting it); roll is how tilted that vertical
    # looks on screen; gf blends the turntable between the hull's attitude and the north-up
    # surface frame. lv/roll/pole/ax1/camh dash when there is no local vertical (no ship, or a
    # body focus); pole/gf/pin also dash outside orbit mode. roll goes NOISY rather than dashing
    # when the view line runs along lv, so a case pins it at a side view, never at the poles.
    r"(?:lv=\[([-+\d.]+) ([-+\d.]+) ([-+\d.]+)\]|lv=\[-\])\s+"
    r"roll=(?:([-+\d.]+) deg|-)\s+"
    r"pole=(?:([-+\d.]+) deg|-)\s+"
    # spin=/lon= are the body-focus pair (#1301), dashing for a ship focus exactly where pole=
    # stops dashing: spin is the turntable's up against the focused body's spin axis, lon the
    # camera's longitude in that body's equatorial frame. A fixed yaw with lon advancing is the
    # backdrop drift -- the surface creeping through the frame.
    r"spin=(?:([-+\d.]+) deg|-)\s+"
    r"lon=(?:([-+\d.]+) deg|-)\s+"
    r"ax1=(?:([-+\d.]+) deg|-)\s+"
    r"gf=(?:([-+]\d+\.\d+)|-)\s+"
    r"camh=(?:([-+\d.]+) m|-)\s+"
    r"hi=([-+\d.]+) rad\s+lo=([-+\d.]+) rad\s+"
    # pan=/aim= are the #919 aim offset: panning moves no part of the position, so a case pins
    # a drag as aim moving while dist/yaw/pitch/camh do not.
    r"pan=(?:\[([-+\d.]+) ([-+\d.]+)\]|-)\s+"
    r"aim=(?:\[([-+\d.]+) ([-+\d.]+)\]|-)\s+"
    r"pin=(hi|lo|-)\s+rmb=(\d)\s+mmb=(\d)\s+cap=(\d)"
    # #1069: fov (deg) -- the frustum angle, so the flight scroll (events.cpp) is pinnable.
    # Mandatory: render.cpp prints it on every row.
    r"\s+fov=([-\d.]+)"
)
TERRAIN_RE = rowRE(
    r"\[terrain\]\s+t=([\d.]+)s\s+body=\"([^\"]*)\"\s+patches=(\d+)\s+"
    r"deepest=(\d+)\s+max_depth=(\d+)\s+collider=(\d+)\s+collision=(\d+)\s+"
    r"deep_off=([-\d.e+]+) m\s+cam_r=([-\d.e+]+) m\s+camcol=(-?\d+)\s+inflight=(\d+)\s+"
    r"relief_over=(\d+)\s+relief_ratio=([-\d.]+)"
)
# The same [terrain] tag also carries the boot's authored-relief bill from src/system.cpp
# (craters, volcanoes, valleys, shelf, dunes, terraces, latitude ramps): no t=, prose tail.
# Third reader on one tag so #1449 can tell a row it has from a shape it lacks.
TERRAINAUTH_RE = rowRE(r"\[terrain\]\s+([A-Za-z]+):\s+(.+)$")
# --terrain-log's seed half (#1570): the sim-clock drill of the column under one hull, one
# row per drilling tick. levels= is what that tick built; reached= is the difference between
# "the tree got deep somewhere" and "this hull's ground arrived".
GROUNDSEED_RE = rowRE(
    r"\[groundseed\]\s+t=([\d.]+)s\s+hull=\"([^\"]*)\"\s+body=\"([^\"]*)\"\s+"
    r"depth=(\d+)\s+levels=(\d+)\s+reached=([01])"
)
# tick.cpp's missing-ground tripwire (#1559). col=/coll= name WHICH failure it is (#1682):
# coll=0 means the hull rides the analytic field, coll=1 a hull exists and the ship is under
# it. The prose tail is IN the pattern so rowRE's guard refuses a row cut mid-sentence.
GROUND_RE = rowRE(
    r"\[ground\]\s+t=([\d.]+)\s+ship=\"([^\"]*)\"\s+active=([01])\s+"
    r"r=([-\d.e+]+)\s+surface=([-\d.e+]+)\s+depth=([-\d.]+)\s+"
    r"col=(-?\d+)\s+coll=([01])\s+"
    r"-- the authored surface is here and Bullet found nothing"
)
# #1682: the same hull, but CAPPED while its column builds -- it may still sink, only not
# at falling speed. depth= is how far the belly got under, for= how long the cap has held.
GROUNDHOLD_RE = rowRE(
    r"\[groundhold\]\s+t=([\d.]+)\s+ship=\"([^\"]*)\"\s+active=([01])\s+"
    r"for=([\d.]+)\s+s\s+depth=([-\d.]+)\s+m\s+col=(-?\d+)\s+coll=([01])\s+"
    r"-- eased onto the surface while its column has no collider"
)
# --terrain-mesh (src/terrainaudit.cpp): one pose header plus one row per patch depth. Two
# parsers, one tag, so neither's rows count as unread for the other (tag_sibling_patterns).
TMESHPOSE_RE = rowRE(
    r"\[tmesh\]\s+t=([\d.]+)s\s+body=\"([^\"]*)\"\s+r=([-\d.e+]+)\s+md=(\d+)\s+"
    r"cam_r=([-\d.e+]+)\s+deep_off=([-\d.e+]+)"
)
TMESH_RE = rowRE(
    r"\[tmesh\]\s+d=(\d+)\s+n=(\d+)\s+w_min=([-\d.e+]+)\s+w_mean=([-\d.e+]+)\s+"
    r"w_max=([-\d.e+]+)\s+nom=([-\d.e+]+)\s+min_over_nom=([-\d.e+]+)\s+"
    r"mean_over_nom=([-\d.e+]+)\s+spread=([-\d.e+]+)\s+"
    r"at_min=([-\d.]+),([-\d.]+)\s+at_max=([-\d.]+),([-\d.]+)"
)
# [surfinfo]: the hull's state and its aero frame. aoa prints "-" outside an atmosphere or at
# rest in air, so it gets its own alternative rather than a wider class that would eat the "-".
# beta (#450) sits next to it but since #787 dashes on a STRICTER test: the flow must also
# project onto the hull's nose-right plane (constants.h:kBetaIllCondDeg), so a row can carry
# aoa and dash beta -- a flow straight up a hull's mast. Nothing may select rows on beta being
# present and then be satisfied by selecting none; a case that does says so explicitly.
SURF_RE = rowRE(
    r"\[surfinfo\]\s+t=([\d.]+)s\s+alt_agl=([-\d.e+]+) m\s+"
    r"alt_asl=([-\d.e+]+) m\s+vs=([-\d.e+]+) m/s\s+hs=([-\d.e+]+) m/s\s+"
    r"lat=([-\d.e+]+) deg\s+lon=([-\d.e+]+) deg\s+pitch=([-\d.e+]+) deg\s+"
    r"roll=([-\d.e+]+) deg\s+hdg=([-\d.e+]+) deg\s+"
    # aprg (#498) is the Game Debug window's Prg (air): nose to AIR-relative prograde, dashing
    # on the same flow floor as aoa. The pair aprg/[orbinfo] prg is the gap between flying
    # through the air and flying the orbit.
    r"(?:aprg=([-\d.e+]+) deg|aprg=-)\s+"
    r"(?:aoa=([-\d.e+]+) deg|aoa=-)\s+"
    r"(?:beta=([-\d.e+]+) deg|beta=-)\s+"
    # cla/sm (#499), the SURFACE window's stability pair: cla dashes with aoa (no air), sm
    # dashes alone when the lifting surfaces stop agreeing -- so each needs two arms.
    r"(?:cla=([-\d.e+]+) m2/rad|cla=-)\s+"
    r"(?:sm=([-\d.e+]+) m|sm=-)\s+"
    r"(?:tas=([-\d.e+]+) m/s|tas=-)\s+"
    # wind_up (#767) is the third component of the body's wind table and dashes on exactly the
    # same test as wind_east/north: a body that authors no wind at all. It answers 0 for every
    # body that does, because no published sheet states a large-scale updraft.
    r"(?:wind_east=([-\d.e+]+) m/s|wind_east=-)\s+"
    r"(?:wind_north=([-\d.e+]+) m/s|wind_north=-)\s+"
    r"(?:wind_up=([-\d.e+]+) m/s|wind_up=-)\s+"
    r"acc=([-\d.e+]+) m/s2\s+"
    r"body=\"([^\"]*)\"\s+bme=\"([^\"]*)\"\s+sit=\"([^\"]*)\""
)
# [dockwin] is the Docking window's publish (gameui.cpp), one row per kDockReadSec tick while the
# window is open. The measurable form carries the dial's figures; every other state -- no arm, no
# target, a hull on the rails, a pair in different frames -- prints its why token alone because
# there is no port-to-port line to plot (#1026-b). The optional group IS that split, so a case
# reading twist= sees None on a refused row rather than losing the row.
DOCKWIN_RE = rowRE(
    r"\[dockwin\] a=\"([^\"]*)\" b=\"([^\"]*)\" why=([a-z]+)"
    r"(?:\s+align=([-\d.e+]+),([-\d.e+]+)\s+turn=([-\d.e+]+),([-\d.e+]+)"
    r"\s+push=([-\d.e+]+),([-\d.e+]+)\s+drift=([-\d.e+]+),([-\d.e+]+)"
    r"\s+twist=([-\d.e+]+)\s+rng=([-\d.e+]+)\s+gap=([-\d.e+]+)\s+cap=([-\d.e+]+)"
    r"\s+speed=([-\d.e+]+)"
    r"\s+along=([-\d.e+]+)\s+closing=([-\d.e+]+))?"
    r"\s+at=([-\d.]+),([-\d.]+)\s+size=([-\d.]+),([-\d.]+)"
)
# [hsi] is the heading-and-landing half of the HSI window (gameui.cpp, #1243): one row per
# instrument tick while that half is drawn, i.e. while a ground building is selected as the
# hull's nav target. The figures come from hsi::measure() (hsi.h), the same pure answer
# tests/test_hsi.cpp pins, so a case reads what the panel showed rather than re-deriving it.
# track= is ABSENT rather than dashed when the hull is too slow to have a ground heading.
HSI_RE = rowRE(
    r"\[hsi\] ship=\"([^\"]*)\" pad=\"([^\"]*)\" why=([a-z]+)"
    # Two spellings of the range and of the rate along it (#1285): dist is the straight line and
    # clos its rate, arc the ground distance the card prints and gclo the rate along that ground
    # -- the pair etaSeconds divides. Required: every binary from here on prints both.
    r"\s+dist=([-\d.e+]+) arc=([-\d.e+]+) along=([-\d.e+]+) across=([-\d.e+]+) above=([-\d.e+]+)"
    r"\s+off=([-\d.e+]+) path=([-\d.e+]+) glide=([-\d.e+]+) hdg=([-\d.e+]+)"
    r"\s+rwy=(\d+)\s+clos=([-\d.e+]+) gclo=([-\d.e+]+) sink=([-\d.e+]+)"
    r"(?:\s+track=([-\d.e+]+)\s+trk=([-\d.e+]+))?"
    # #1253 turned that panel into a compass CARD, and ImDrawList is hit-tested by nothing: a
    # case cannot --ui-click a needle, so the card's own geometry prints here or it is unpinnable.
    # viewhdg=/roll= are the angles the card is rotated by (both dash when the game has no
    # answer, which it does not whenever the nose points at the local vertical); rollptr= is
    # where its bank pointer is drawn. cdil=/cdig= are the localizer and glidescope needles as
    # FRACTIONS of the deviation box's half-width (+ = the FLY TO THE NEEDLE rule); trk= is the
    # ground track bearing, where the crab dot sits.
    r"\s+viewhdg=([-\d.e+]+)\s+roll=([-\d.e+]+)\s+rollptr=([-\d.e+]+)"
    r"\s+cdil=([-\d.e+]+)\s+cdig=([-\d.e+]+)"
    # ctr=/rad= are the card's centre and radius in window pixels; latx=/glidy=/rollx=/crab= are
    # those same four marks as the PIXELS that were drawn, offset from that centre. The two
    # spellings are deliberate: the fraction is what the scale laws say, the pixel is what the
    # draw call was handed, and a mirrored bar or a flipped hsiAt() moves only the pixel. Any of
    # them dashes when its mark was not drawn.
    r"\s+ctr=([-\d.e+,]+)\s+rad=([-\d.e+]+)\s+latx=([-\d.e+]+)\s+glidy=([-\d.e+]+)"
    r"\s+rollx=([-\d.e+]+)\s+crab=([-\d.e+,]+)"
    r"\s+at=([-\d.]+),([-\d.]+)\s+size=([-\d.]+),([-\d.]+)"
    # The off-scale chevrons (#1255): the apex pixel of each mark the card draws OUTSIDE the
    # deviation box when a needle is clamped past its full scale -- pixel, not boolean, on
    # purpose: +-1 would report the mark correctly even after it slid back inside the box, which
    # is the failure this field exists to catch. osln/osgn count how many went up. Optional as a
    # pair so a pre-#1255 log still parses; both then read None, as a card with no chevron does.
    r"(?:\s+oslax=([-\d.e+]+)\s+osgly=([-\d.e+]+))?"
    r"(?:\s+osln=([-\d.e+]+)\s+osgn=([-\d.e+]+))?"
    # The place mark (#1286): bear= is the bearing from the hull to the point dist= measures to,
    # place= the lozenge the card drew at it on the rose ring. Both are on the line because the
    # card's yellow stroke (hdg=, the heading a landing at the approached end is FLOWN) was being
    # read as the direction the airport LIES. bear= dashes when the direction does not exist (the
    # deck's reference point within hsi::kBearFloorM, in the hull's horizontal plane); place=
    # dashes for that too AND for having no rose to put a mark on.
    r"(?:\s+bear=([-\d.e+]+)\s+place=([-\d.e+,]+))?"
    # The funnel verdict (#1341): authored / outofreach / none. Optional so a pre-#1341 log
    # still parses -- it then reads None, which is none of the three words.
    r"(?:\s+funnel=([a-z]+))?"
    # Which END the row is allowed to claim (#1287): "chosen", or "abeam" when the two thresholds
    # are closer together than the card's own course hair. Optional so a pre-#1287 log parses.
    # end=- on rows whose why != measured (ends[16] at the printer): without this arm the row
    # reads clean up to funnel= and silently leaves disttxt/eta/eta_at None (#1459).
    r"(?:\s+(?:end=([a-z]+)|end=-))?"
    # The distance corner's painted TEXT (#1285): exactly what the card said, "6.2 km" or
    # "17.0 Mm" -- the larger of dist= and arc= -- so a case can hold the PAINTED string to the
    # row rather than trusting the choice. Quoted because it carries a space. Optional.
    r'(?:\s+disttxt="([^"]*)")?'
    # The ETA corner (#1347): the estimate in sim seconds, and the clock time the corner actually
    # showed ("07:21", or "07:21+1" a day out). eta_at= dashes on its own when an estimate exists
    # but is over kEtaMaxDays of the clock away, so both arms take the dash and read None.
    r"(?:\s+eta=([-\d.e+]+)\s+eta_at=([-\d:+]+))?"
    # The sim instant this tick was painted at (#1347): eta_at= is a CLOCK answer, and a case
    # cannot hold the corner to the calendar without knowing when the reading was taken.
    r"(?:\s+t=([-\d.]+)s)?"
)
# --gatehud-log (render.cpp): what the approach-gate ladder was PLACED by (#1345). Ten line
# loops leave no face a case can reach, so this is the whole witness: why= and funnel= are the
# HSI card's own verdict words, gates= is how many squares got laid -- the rung's ten cut short
# wherever the funnel stopped answering. A refused row carries no placement at all. gates=,
# laid= and along= are on BOTH arms: gates=0 makes a refusal a number, laid= counts the Draw
# calls the painter made (so gates= cannot disagree with the loop), along= pins WHERE the
# ladder switches on instead of only that it did.
GATEHUD_RE = rowRE(
    r"\[gatehud\]\s+t=([\d.]+)s\s+site=\"([^\"]*)\"\s+why=([a-z]+)\s+funnel=([a-z]+)"
    r"(?:\s+end=([a-z]+))?"          # #1287: "abeam" is a laid-ladder refusal
    r"\s+gates=(\d+)\s+along=(?:([-\d.e+]+) m|-)\s+"
    r"(?:step=([-\d.e+]+) m wide=([-\d.e+]+) m tall=([-\d.e+]+)"
    r" m base=\[([-\d.e+]+) ([-\d.e+]+) ([-\d.e+]+)\] m"
    r" dir=\[([-\d.e+]+) ([-\d.e+]+) ([-\d.e+]+)\] out=([-\d.e+]+) m near=(\d+)\s+)?"
    r"laid=(\d+)\s+drawn=([01])"
    # #1603: the rung position of the frame that walks the ladder. Optional, because a refused
    # row paints no frame and so has no phase to report.
    r"(?:\s+pulse=([-\d.e+]+) rungs)?"
)
# [orbinfo] is the ORBITAL window's own numbers; prg/rtg are the ONLY place the CONIC's
# prograde angle prints. apo_* print "-" for an open conic, lan/lpe for a missing node line
# and prg/rtg for a conic with no prograde to measure to (#870), so those get the two-arm
# treatment; the peri_* trio and period print whatever the conic says and go through num(),
# which reads an open conic's inf or nan as None -- left as a float it would slip into a
# CHECK and make every comparison with it quietly false (#901).
ORBINFO_RE = rowRE(
    r"\[orbinfo\]\s+t=([\d.]+)s\s+body=\"([^\"]*)\"\s+vel=([-\d.e+]+) m/s\s+"
    r"r=([-\d.e+]+) m\s+"
    r"(?:apo_r=([-\d.e+]+) m|apo_r=-)\s+"
    r"(?:apo_asl=([-\d.e+]+) m|apo_asl=-)\s+"
    r"(?:apo_t=([-\d.e+]+) s|apo_t=-)\s+"
    r"peri_r=([-\d.e+]+) m\s+peri_asl=(\S+) m\s+peri_t=(\S+) s\s+"
    r"period=(\S+) s\s+inc=([-\d.e+]+) deg\s+ecc=([-\d.e+]+)\s+"
    r"sma=([-\d.e+]+) m\s+plane=(\S+)\s+"
    r"(?:lan=([-\d.e+]+) deg|lan=-)\s+"
    r"(?:lpe=([-\d.e+]+) deg|lpe=-)\s+"
    r"(?:prg=([-\d.e+]+) deg|prg=-)\s+"
    r"(?:rtg=([-\d.e+]+) deg|rtg=-)\s+"
    r"energy=([-\d.e+]+) J/kg"
)
# What a --timeout run says about its own sim clock (#402): "the sim advanced X s in Y s of
# wall clock", and the WARNING that follows when the 10-frame catch-up cap threw some of the
# remaining wall time away. Without it a wall-clock run read as full flight and could quietly
# have been a fraction of it.
SIM_ADVANCED_RE = re.compile(r"the sim advanced ([\d.]+) s in ([\d.]+) s of wall")
SIM_DROPPED_RE = re.compile(r"catch-up cap \([^\)]*\) discarded another ([\d.]+) s")
# A scene CHANGE only. The two refusal lines ("already in X -- push refused",
# "X is the floor -- pop refused") name no from/to pair, so they are not rows:
# a refused transition must not anchor anything.
SCENE_RE = rowRE(r"\[scene\]\s+(\w+) -> (\w+)\s+\((\w+)\)\s+t=([\d.]+)s")

DRAINLOG_RATE_RE = re.compile(r"g(\d+)=([-\d.]+)")
FUEL_RES_TEXT = r"[A-Za-z0-9]+:[-\d.]+/[-\d.]+\[[^\]]*\]"
FUEL_RE = rowRE(
    r"\[fuel\]\s+t=([\d.]+)s\s+ship=\"([^\"]*)\""
    # The group list and the links= suffix are spelled, not swallowed by `(.*)`: over a
    # catch-all the tail guard refuses nothing, so a row missing a resource's brackets or
    # carrying a new column still read as a whole row (#1459). 673 real rows take this form.
    r"((?:[ \t]+g\d+=[ \t]*%s(?:[ \t]+%s)*)+(?:[ \t]+links=\S+)?)"
    % (FUEL_RES_TEXT, FUEL_RES_TEXT)
)
# Unit repeat cannot cross into the next group: it requires `:` after the
# name while a group id is followed by `=`.
FUEL_GROUP_RE = re.compile(
    r"g(\d+)=((?:\s*[A-Za-z0-9]+:[-\d.]+/[-\d.]+\[[^\]]*\])*)"
)
FUEL_RES_RE = re.compile(r"([A-Za-z0-9]+):([-\d.]+)/([-\d.]+)\[([^\]]*)\]")
FUEL_LINK_RE = re.compile(r"links=(\S+)")
FUEL_LINK_PAIR_RE = re.compile(r"g?(\d+)->g?(\d+)")

# Every parser that turns ONE stdout tag into a list of rows, as the guard at the CHECKs needs
# it: (namespace name, the regex that reads it, what that regex was fed). These patterns are
# POSITIONAL, so a column inserted mid-line by a printer -- a normal, reasonable thing for the
# game to do -- matches nothing, the list comes back empty, and `all(...)` over an empty list
# is TRUE. What caught it was a case that COUNTS its rows; the near miss to guard against is
# the case that only walks `all(...)`, which would have gone green reading nothing.
ROW_PARSERS = [
    ("orbit", ORBIT_RE, "world"), ("ascent", ASCENT_RE, "world"),
    ("mapb", MAP_RE, "world"), ("mapbldg", MAPBLDG_RE, "world"),
    ("dbg", DBG_RE, "world"), ("bldg", BLDG_RE, "world"),
    ("padshadow", PADSHADOW_RE, "world"),
    ("lookhist", LOOKHIST_RE, "world"),
    ("plane", PLANE_RE, "world"), ("xfer", XFER_RE, "world"),
    ("relvel", RELVEL_RE, "world"), ("tgtmark", TGTMARK_RE, "world"),
    ("porkchop", PORKCHOP_RE, "world"), ("surfmap", SURFMAP_RE, "world"),
    ("surfmark", SURFMARK_RE, "world"), ("surfv", SURFV_RE, "world"),
    ("solar", SOLAR_RE, "world"), ("slew", SLEW_RE, "world"),
    ("slewrefuse", SLEWREFUSE_RE, "world"), ("perf", PERF_RE, "out"),
    ("toast", TOAST_RE, "out"), ("att", ATT_RE, "world"), ("eva", EVA_RE, "world"),
    ("water", WATER_RE, "world"), ("waterpart", WATERPART_RE, "world"),
    ("flash", FLASH_RE, "world"),
    ("damage", DAMAGE_RE, "world"),
    ("lost", LOST_RE, "world"),
    ("bedpad", BEDPAD_RE, "out"),
    # Whole run, not the post-load slice: a fade question spans the load it is asking about.
    ("skydim", SKYDIM_RE, "out"),
    ("sun", SUN_RE, "out"),
    # Also the whole run: --ground-line prints at boot and the process exits there.
    ("gline", GLINE_RE, "out"),
    ("leglog", LEGLOG_RE, "world"), ("grndlog", GRNDLOG_RE, "world"),
    ("drainlog", DRAINLOG_RE, "world"), ("power", POWER_RE, "world"), ("dv", DV_RE, "world"),
    ("proplog", PROPLOG_RE, "world"),
    ("mass", MASS_RE, "world"), ("fleet", FLEET_RE, "world"),
    ("maprail", MAPRAIL_RE, "world"),
    ("gear", GEAR_RE, "world"), ("spin", SPIN_RE, "world"),
    ("drag", DRAG_RE, "world"), ("shake", SHAKE_RE, "world"),
    # The [force] tag also heads the per-vector rows this parser skips; line_tag still
    # resolves it, so the printed-vs-read guard counts those lines as printed. That is
    # wanted: a header carrying inf is a row a case would otherwise walk past.
    ("forcelog", FORCELOG_RE, "world"),
    ("forcelogrow", FSROW_RE, "world"),
    ("forcelogsilent", SILENT_RE, "world"),
    ("cam", CAM_RE, "world"), ("terrain", TERRAIN_RE, "world"),
    ("terrainauth", TERRAINAUTH_RE, "out"),
    ("groundseed", GROUNDSEED_RE, "world"), ("ground", GROUND_RE, "world"),
    ("groundhold", GROUNDHOLD_RE, "world"),
    ("surf", SURF_RE, "world"),
    ("tmesh", TMESH_RE, "world"), ("tmeshpose", TMESHPOSE_RE, "world"),
    ("orbinfo", ORBINFO_RE, "world"), ("dockwin", DOCKWIN_RE, "world"),
    ("hsi", HSI_RE, "world"), ("gatehud", GATEHUD_RE, "world"),
    ("scene", SCENE_RE, "out"), ("fuel", FUEL_RE, "world"),
]


def line_tag(rx):
    """The '[tag]' a parser's regex starts with, or None when it does not start with one
    (an item-level regex reads inside a line, not a line of its own -- none of those live in
    ROW_PARSERS, so today every entry has a tag; the None path is for one that does not)."""
    m = re.match(r'\[([a-z]+)\]', rx.pattern.replace("\\[", "[").replace("\\]", "]"))
    return None if m is None else "[%s]" % m.group(1)


def dropped_nonfinite_rows(rx, printed):
    """Of the lines the game printed for one parser, the ones it could not read because
    a number in them is spelled inf or nan (#408). Every row parser is anchored on its
    tag (line_tag), so match() asks the same question finditer does at that offset."""
    return [ln for ln in printed if rx.match(ln) is None and NONFINITE_RE.search(ln)]


def dropped_unreadable_rows(rx, printed):
    """The same question without the inf/nan filter: lines the game printed for this
    parser that it could not read at all. Only worth asking of a parser written to be
    all-or-nothing (STRICT_ROW_TAGS), because most parsers deliberately skip shapes
    their tag also carries -- [force] heads a header row and per-vector rows, and
    scanning every tag this way reports tens of thousands of rows nobody meant to read.
    DRAG_RE earned the question (#1387's fourth review pass): its trailing lookahead
    turns "a column this file cannot read" from a hole into a refused row, which is the
    right answer but a silent one -- a case whose CHECK walks the surviving rows stays
    green over a world that lost rows, and dropped_nonfinite_rows() only speaks for rows
    that spell inf or nan."""
    return [ln for ln in printed if rx.match(ln) is None]


# Parsers whose every printed row is meant to be read, so a refusal is a bug in this
# file or in the printer and has to be named even when it is not an inf/nan row.
STRICT_ROW_TAGS = {"[drag]"}


def tag_sibling_patterns(rx, tag):
    """Every other pattern in this file that starts with the same tag (#1459). [force] is read
    by three parsers, [spin] by SPIN_RE and its torque line, [slew] by three; a row a sibling
    reads is not an unread row, and without that, arming any one of them named the others'
    whole output as missing. Patterns are found by their leading literal, so a shape nobody
    reads at all still gets named."""
    out = []
    for obj in list(globals().values()):
        if isinstance(obj, re.Pattern) and obj is not rx and line_tag(obj) == tag:
            out.append(obj)
    return out


def sibling_reads_any(rx, tag, printed):
    """Do the OTHER parsers of this tag read any of these lines? The one-place form of the
    question the empty-list guard needs, so a case naming [slew]'s sample parser is not told
    its regex is broken when the world only printed refusals (#1474)."""
    sibs = tag_sibling_patterns(rx, tag)
    return any(p.match(ln) for ln in printed for p in sibs)


def named_in_checks(name, check_exprs):
    """Does a CHECK use `name` as an identifier rather than inside a quoted string? A case
    that pins "[mass]" in its own regex never walks that list (see LIT_STR_RE)."""
    return any(re.search(r"\b%s\b" % name, LIT_STR_RE.sub('""', expr))
               for expr in check_exprs)


def row_list_watched(name, tag, check_exprs):
    """Which row lists a case is held to. Normally only the ones a CHECK names, because a run
    prints tags it was never asked about. STRICT_ROW_TAGS are held to unnamed: their parser
    refuses a whole row by choice, so a printer change sat green across the 20 cases that
    armed --drag-log without walking it (#1525)."""
    return tag in STRICT_ROW_TAGS or named_in_checks(name, check_exprs)


def guarded_unread_diag(name, tag, rx, printed, read_n, blown):
    """Name every row a GUARDED parser could not read (#1449). The guard means the rows this
    file reads are whole rows, so an unread row of a guarded tag is a disagreement between
    this regex and the printer, and the case walking the list is quietly shorter. The plain
    half of the pattern says which kind: it matched and only the lookahead refused (the
    printer grew a column this regex has not met, or a value stopped matching one), or it
    never matched at all (a row shape with no arm here, like [porkchop]'s no-solution line).
    [drag] is skipped -- STRICT_ROW_TAGS already names it."""
    if tag in STRICT_ROW_TAGS:
        return []
    plain = GUARD_PLAIN.get(rx)
    if plain is None:
        return []
    blown_s = set(blown)
    sibs = tag_sibling_patterns(rx, tag)
    unread = [ln for ln in printed if ln not in blown_s and not rx.match(ln)
              and not any(p.match(ln) for p in sibs)]
    if not unread:
        return []
    head = ("%s: the %s parser read %d of the %d %s line(s) it was offered"
            % (name, name, read_n, len(printed), tag))
    by_guard = [ln for ln in unread if plain.match(ln)]
    by_shape = [ln for ln in unread if not plain.match(ln)]
    out = []
    for kind, rows, why in (
        ("refused by this file's tail guard", by_guard,
         "it parses up to a column and strands the rest, so the printer grew a column this "
         "regex has not met or a value stopped matching one"),
        ("unread in every form", by_shape,
         "this regex has no arm for the shape the printer emitted")):
        for ln in rows[:2]:
            out.append("%s: the row below was %s -- %s: %s" % (head, kind, why, ln))
        if len(rows) > 2:
            out.append("%s: ... %d more %s row(s)" % (head, len(rows) - 2, kind))
    return out


def strict_refusal_diag(name, tag, rx, printed, read_n, blown):
    """The lines naming rows this parser refused for a reason that is NOT inf/nan.
    Silent for every parser but the all-or-nothing ones (STRICT_ROW_TAGS): most tags
    carry shapes their parser skips on purpose -- [force] heads a header row and the
    per-vector rows under it -- and asking this of them names tens of thousands of rows
    nobody meant to read. A refusal under DRAG_RE is this file's own choice (see its
    trailing lookahead), so it must be spoken rather than left as a list shorter than
    the world printed. `blown` is what the inf/nan naming above already said."""
    if tag not in STRICT_ROW_TAGS:
        return []
    # A set: `blown` is every inf/nan row of the run and `printed` every line this
    # parser was offered, so a list membership test here is O(rows x lines) (#1427).
    blown_s = set(blown)
    unread = [ln for ln in dropped_unreadable_rows(rx, printed) if ln not in blown_s]
    out = []
    for ln in unread[:2]:
        out.append("%s: the %s parser read %d of the %d %s lines the game printed -- the "
                   "one below is one it refused outright, so anything reading the survivors "
                   "sees a shorter list than the world produced: %s"
                   % (name, name, read_n, len(printed), tag, ln))
    if len(unread) > 2:
        out.append("%s: ... %d more %s line(s) refused (%d of %d printed)"
                   % (name, len(unread) - 2, tag, len(unread), len(printed)))
    return out


def num(s):
    """ONE spelling, for every row parser, of "this field carries no number" (#901).

    An absent group (a field the row format does not have) is None, a dashed field is
    None, and a token that is not a FINITE number is None too. That last case is the one
    the strict numeric arms never produce -- their character class holds no letters -- so
    it only arrives through a lenient any-token arm, where float() happily answers inf or
    nan. A CHECK against such a float is quietly false in every direction, which is the
    hole #408 was filed for; reading it as None makes the same CHECK fail or raise
    instead. The row still parses, so #408's dropped-row naming does NOT fire here -- the
    loud answer is the CHECK itself, and a case that wants the row named should be using
    a strict arm."""
    if s is None:
        return None
    try:
        f = float(s)
    except ValueError:
        return None
    return f if math.isfinite(f) else None


# Every log row describes the vessel that was ACTIVE when it printed, and the game says who
# that is -- four spellings, all on their own line: the handoff, the handoff after a removal,
# the removal that left the choice alone, and the removal that left nothing to control. A
# marker carries no timestamp, so a row's own t= cannot say which side of a switch it fell
# on; line order can, and losing it is what turned a ship-switch bug into an experiment (#447).
SHIP_SWITCH_RE = re.compile(
    r"(?:Active ship \d+ of \d+: |Removed '[^']*'; active ship \d+ of \d+: )"
    r"([^\n]*)"
    r"|Removed '[^']*' \(active unchanged: (.*)\)"
    r"|Removed '[^']*'; nothing left to control -- no active vessel")
NO_VESSEL = ""


def marker_name(m):
    """The vessel a marker names -- whichever of its two shapes carried one. ''
    (NO_VESSEL) for the shipless game and for 'active unchanged: (none)', which is
    the same state in the game's own words. The third alternative's closing paren is
    part of the pattern, not the name: a display name may hold a ')' itself."""
    name = m.group(1) if m.group(1) is not None else m.group(2)
    return NO_VESSEL if name is None or name.strip() == "(none)" else name.strip()


def ship_segments(text):
    """[(ship, chunk)] split at the active-ship markers, in line order. The marker
    belongs to the vessel it names, so each chunk starts at its marker. `ship` is None
    before the first marker: the run never switched, so those rows describe the ship it
    started with, which is the ship the case chose."""
    marks = list(SHIP_SWITCH_RE.finditer(text))
    if not marks:
        return [(None, text)]
    parts = []
    if marks[0].start():
        parts.append((None, text[:marks[0].start()]))
    for i, m in enumerate(marks):
        end = marks[i + 1].start() if i + 1 < len(marks) else len(text)
        parts.append((marker_name(m), text[m.start():end]))
    return parts


def parse_scoped(text, parser):
    """Run a row parser over the log one vessel at a time so every dict row knows which
    ship was active when the game printed it: row["ship"] (#447). Rows keep their line
    order across the segments. A parser whose own line already names the ship -- [fuel],
    [mass], [drainlog] all print ship= -- keeps that name, because the line is the more
    precise source: it says which vessel the ROW is about, where the marker only says
    which one was active. No row regex spans a line, so splitting at a marker boundary
    cannot cut a row in half."""
    rows = []
    for ship, chunk in ship_segments(text):
        for row in parser(chunk):
            if isinstance(row, dict) and "ship" not in row:
                row["ship"] = ship
            rows.append(row)
    return rows


def parse_shipswitch(text):
    """The markers themselves as rows, so a case can say how many handoffs happened and
    to whom instead of regexing stdout. This is the only row list that is not a [tag]
    table, so it is deliberately not in ROW_PARSERS: the printed-vs-read guards there
    count lines that start with a tag."""
    rows = []
    for m in SHIP_SWITCH_RE.finditer(text):
        line = m.group(0)
        rows.append({
            "name": marker_name(m),
            "verb": ("switch" if line.startswith("Active ship") else
                     "none" if "nothing left to control" in line else
                     "unchanged" if "active unchanged" in line else "removed"),
        })
    return rows


# A tag is not a row. The same tags also carry NOTES no parser above can read ("[solar]
# WARNING: ...", "[mapdump] no active ship", "[porkchop] ... no-solution", "[scene] ... push
# refused"). The empty-list guard counts printed rows, so it must not count these: a case
# whose list is legitimately empty would be told its regex and the printer disagree.
# A word that IS a column name is not a note: [gear] prints refused=<why> and [force] prints
# refused=<number>, and treating those rows as notes hid them from every dropped-row pass
# (#1449). The prose notes this filter exists for never put an = after the word.
NOTE_WORDS = re.compile(r"\b(WARNING|FAILED|caveat|refused|no-solution|no active ship)\b(?!\s*=)")
# A number that blew up prints "inf" or "-nan", and every number field in the parsers above
# is [-\d.e+]+ -- it takes the sign and stops at the letters, so the field never closes, the
# whole row fails to match and disappears: len(<list>) comes up short, last() is an older row,
# and the CHECKs assert about the rows that survived (#408). The lookaround is not decoration
# -- "--info-log", "information" and "inflight" merely start with these letters.
NONFINITE_RE = re.compile(r"(?<![A-Za-z0-9_.])[-+]?(?:inf|nan)(?![A-Za-z0-9_])",
                          re.IGNORECASE)
# A CHECK's own string literals, masked before a parser name is looked for in the expression:
# "orbit" inside `last(cam)["mode"] == "orbit"` names a parser's word without that case
# walking the list, and a drift in the parser would land its diagnosis on the wrong case.
LIT_STR_RE = re.compile(r"\"[^\"]*\"|'[^']*'")

# A repo-relative fixture path a case names, resolved against the repo root (the game runs with
# cwd=REPO_ROOT). One shape for every place a path can appear: ARGS values are comma-joined
# (--startship name,def,body,pad) and a flag can carry its path as --foo=res/..., so matching
# whole tokens only would miss both. A backslash stays part of the token so a CHECK that
# escapes punctuation for its OWN regex ("res/ships/racer\.json") reads as one path;
# fixture_path() undoes the escapes. The lookbehind is not decoration: "e2e/fixtures/save_x"
# contains "res/save_x", which is no path the repo has.
FIXTURE_PATH_RE = re.compile(r"(?<![A-Za-z0-9_/-])(?:e2e|res)/[A-Za-z0-9_.\\/-]+")
# A case that pins a REFUSAL of a path deliberately has no such file. It opts out
# of the existence check with a `# missing-ok: <path>` comment line.
MISSING_OK_RE = re.compile(r"^#\s*missing-ok:\s*(\S+)")

# The --ui-* flags that schedule an action, and the log tag the game reports that action under
# (uiinput.cpp). A case that schedules an action the game never reported did not run the story
# its CHECKs weigh (#860), so the runner pairs them up. --ui-focus belongs here too even though
# its rows look nothing like the others: an aim can now fail outright -- every pixel that picks
# the part stands under an imgui window (#1132) -- and a case that never noticed was red for
# some downstream row instead of for the aim that never happened.
UI_ACTION_FLAGS = {"--ui-click": "uiclick", "--ui-scroll": "uiscroll",
                   "--ui-type": "uitype", "--ui-focus": "uifocus"}


def fixture_path(token):
    """The path as the repo would spell it. A CHECK may escape punctuation for
    its own regex, and resdir::path() accepts a leading "./", so both spellings
    name one file -- and a `# missing-ok:` line has to match either spelling."""
    token = token.replace("\\", "")
    return token[2:] if token.startswith("./") else token


def under_data_dir(pattern, case_path, key):
    """A FILE/NOFILE pattern is relative to the case's scratch --data-dir. An
    absolute one would silently escape it -- os.path.join drops the first
    argument -- so it is a case bug, caught at parse time."""
    if os.path.isabs(pattern):
        raise ValueError("%s: %s path must be under the scratch data dir, not "
                         "absolute: %r" % (os.path.basename(case_path), key,
                                           pattern))
    return pattern


def check_fixture_paths(pairs, case_path, allowed):
    """A fixture that moved leaves its case pointing at the old path. The game
    then reports it cannot open the def, so the case fails on a missing EXPECT
    -- which reads like a behaviour change and hides the real bug (#360: the
    vehicle defs moved under e2e/vehicles/ and two cases kept the old path).
    Check every path a case names, at parse time, so the diagnosis names the
    dead path instead. `pairs` is (where-it-appeared, token); `allowed` is the
    case's own missing-ok list."""
    allowed = {fixture_path(p) for p in allowed}
    for key, token in pairs:
        token = fixture_path(token)
        if token in allowed:
            continue
        # A res/ path may live only in the e2e world (#1542): a test ship or
        # system added for a case never ships, and the overlay resolves it.
        frozen = (token.startswith("res/")
                  and os.path.exists(os.path.join(REPO_ROOT, E2E_WORLD, token)))
        if not frozen and not os.path.exists(os.path.join(REPO_ROOT, token)):
            raise ValueError("%s: %s names a path the repo does not have: %r "
                             "(a deliberate missing path needs a "
                             "'# missing-ok: %s' line)"
                             % (os.path.basename(case_path), key, token, token))


def check_check_shapes(exprs, case_path):
    """A CHECK is ONE expression. `CHECK cond, "and why"` parses to a tuple,
    and a non-empty tuple is always true, so the assertion passes whatever the
    game did (#650). Refuse it where the case is parsed -- every commit reaches
    this through e2e/index.py --check -- rather than at eval time, after the
    game has been booted for it. Its sibling shapes go with it, because they
    are the same dead assertion one keystroke away: a bare list/set/dict
    literal (true whenever it is not empty), a tuple parked inside an
    `and`/`or`, and an UNCALLED lambda -- `CHECK (lambda e: cond)` evaluates to
    a function, which is truthy, so the case passes whatever the game printed.
    (#735 shipped one: the CHECK was written for one argument and its argument
    list was edited away, leaving the call off. It was green over a correct run
    and, when tested, green over a wrong one.) Calling it -- `CHECK (lambda e:
    cond)(re.search(...).group(0))` -- is the shipped idiom and stays legal.
    Comprehensions stay legal -- `CHECK {r["t"] for r in rows if
    r["x"]}` really does mean "some rows matched". Deliberately narrow
    otherwise: it does NOT demand a bool, because 58 shipped CHECKs are
    `re.search(...)`, which hands back a Match and means the right answer
    anyway. A tuple that only appears at run time (`CHECK first(pairs)`) is
    caught by check_verdict below."""
    def dead_container(node):
        if isinstance(node, ast.Tuple):
            return "a tuple (a trailing comma makes one)"
        if isinstance(node, (ast.List, ast.Set, ast.Dict)):
            return "a container literal"
        if isinstance(node, ast.Lambda):
            return "a lambda with nothing passed to it"
        return None

    name = os.path.basename(case_path)
    for expr in exprs:
        try:
            tree = ast.parse(expr, mode="eval")
        except SyntaxError as e:
            raise ValueError("%s: CHECK does not parse: %s (%s)"
                             % (name, e.msg, expr[:60]))
        why = dead_container(tree.body)
        if why is None and isinstance(tree.body, ast.BoolOp):
            for val in tree.body.values:      # (a, b) and "a note"
                why = dead_container(val)
                if why is not None:
                    break
        if why is not None:
            raise ValueError("%s: CHECK is %s, not one assertion -- it is "
                             "ALWAYS true: %s" % (name, why, expr[:60]))


# EXPECT and FORBID are substring tests, never patterns -- deliberate, since the game's stdout
# is the spec and a substring is a fact -- but that leaves a trap: a line written as a regex is
# not wrong-shaped, it is simply DEAD. A backslash in stdout text is essentially never real
# output, and a bracket group spelling a character class (not a literal like "[v0]") is a
# pattern wearing literal clothes.
REGEX_SHAPED_RE = re.compile(
    r"\\[sSwWdDb.+*?|{}]|[()]\*|\[[\da-zA-Z]*-[\da-zA-Z]*\]|\[\\[dsw]\]"
)


def check_literal_shapes(expect, forbid, case_path):
    name = os.path.basename(case_path)
    for key, texts in (("EXPECT", expect), ("FORBID", forbid)):
        for text in texts:
            if REGEX_SHAPED_RE.search(text):
                raise ValueError(
                    "%s: %s is a literal substring, not a regex -- this line can "
                    "never match. Write the exact text, or move the pattern into a "
                    "CHECK (re.search / re.findall). Offending line: %s"
                    % (name, key, text[:80]))


def parse_cases(path):
    name = os.path.basename(path)
    claim = ""
    kind = ""
    noglcheck = False
    args = []
    expect = []
    forbid = []
    check = []
    writes = []
    seeds = []
    files = []
    nofiles = []
    limit = DEFAULT_LIMIT
    # Paths a case deliberately names without the file existing (see
    # MISSING_OK_RE), collected from `# missing-ok: <path>` comment lines.
    missing_ok = []
    # EXIT: the exit code the case demands. Default 0; a boot-time refusal is a PASS only
    # if the process exits nonzero, which no case could ask for before this key.
    want_exit = 0
    # KNOWN-RED: the issue this case witnesses by failing (#1330). "" means the
    # case is meant to pass, which is every case but the witnesses.
    known_red = ""
    # RUNS: spawn the same ARGS this many times, independently (#1326). One case file is one
    # spawn, so no case can ask "does this command give the same answer twice?" -- which is
    # the question #1262 is actually about.
    runs = 1
    with open(path) as f:
        for raw in f:
            line = raw.strip()
            if line.startswith("#"):
                m = MISSING_OK_RE.match(line)
                if m:
                    missing_ok.append(m.group(1))
                continue
            if not line:
                continue
            key, _, rest = line.partition(" ")
            key = key.upper()
            rest = rest.strip()
            if key == "NAME":
                name = rest
            elif key == "CLAIM":
                claim = rest
            elif key == "KIND":
                kind = rest.lower()
            elif key == "NOGLCHECK":
                noglcheck = True
            elif key == "ARGS":
                # shlex, not split(): a value may be quoted to carry spaces
                # (--ui-click 2000,"Game Menu/Tracking Station").
                args.extend(shlex.split(rest))
            elif key == "EXPECT":
                expect.append(rest)
            elif key == "FORBID":
                forbid.append(rest)
            elif key == "CHECK":
                check.append(rest)
            elif key == "LIMIT":
                limit = float(rest)
            elif key == "EXIT":
                want_exit = int(rest)
            elif key == "KNOWN-RED":
                # One witness per case: a case that names two issues is asking
                # which one its red answers for (#1330).
                if known_red:
                    raise ValueError("%s: KNOWN-RED given twice (%r, %r)"
                                     % (os.path.basename(path), known_red, rest))
                if not rest:
                    raise ValueError("%s: KNOWN-RED needs the issue it "
                                     "witnesses, e.g. `KNOWN-RED #1216` (#1330)"
                                     % os.path.basename(path))
                known_red = rest
            elif key == "RUNS":
                if runs != 1:
                    raise ValueError("%s: RUNS given twice (%d, %r)"
                                     % (os.path.basename(path), runs, rest))
                try:
                    want_runs = int(rest)
                except ValueError:
                    raise ValueError("%s: RUNS wants a count, e.g. `RUNS 2`, not %r"
                                     % (os.path.basename(path), rest))
                if want_runs < 2 or want_runs > RUNS_MAX:
                    raise ValueError("%s: RUNS must be 2..%d -- 1 is what every "
                                     "other case does, and more than %d is a "
                                     "survey, not a case"
                                     % (os.path.basename(path), RUNS_MAX, RUNS_MAX))
                runs = want_runs
            elif key == "WRITE":
                wpath, _, wcontent = rest.partition(" ")
                writes.append((wpath.strip(), wcontent.strip()))
            elif key == "SEED":
                # SEED <fixture dir> <dest under the scratch data dir> [AGE_DAYS]: stages an
                # existing save tree, so a case reaches "the player already has saves" without
                # running the game twice. AGE_DAYS re-stamps the seeded save.json: a checkout
                # gives every fixture the same mtime, and "which save is last?" is decided by it.
                src, _, rest2 = rest.partition(" ")
                dst, _, age = rest2.partition(" ")
                src, dst, age = src.strip(), dst.strip(), age.strip()
                if not src or not dst:
                    raise ValueError("%s: SEED needs <fixture> <dest>"
                                     % os.path.basename(path))
                seeds.append((src, dst, int(age) if age else None))
            elif key == "FILE":
                # FILE <path under the scratch data dir> [substring ...]: the game's own output,
                # which no stdout assertion can reach (#271). The path may glob -- a game dir is
                # stamped YYYYMMDD_HHMMSS-<name>, so no case can name it outright. Substrings are
                # shlex-split: quote one that carries a space.
                fpath, _, fbody = rest.partition(" ")
                files.append((under_data_dir(fpath.strip(), path, key),
                              shlex.split(fbody)))
            elif key == "NOFILE":
                # NOFILE <path under the scratch data dir>: must NOT match anything (an orphaned
                # ship file, a temp the save left). Vacuous if the pattern can never match -- a
                # typo passes without testing it, so pair it with a FILE on the same directory.
                nofiles.append(under_data_dir(rest, path, key))
            else:
                raise ValueError("%s: unknown key %r" % (os.path.basename(path), key))
    if not args:
        raise ValueError("%s: no ARGS" % os.path.basename(path))
    # Every repo-relative path the case names, wherever it names it: the inputs it hands the
    # game, and the assertion text it expects the game to echo back. The (?:e2e|res)/ prefix
    # in FIXTURE_PATH_RE is the shape filter -- most of ARGS' tokens are flags and timings.
    fixture_paths = []
    for tok in args:
        fixture_paths.extend(("ARGS", p) for p in FIXTURE_PATH_RE.findall(tok))
    fixture_paths.extend(("SEED", src) for src, _, _ in seeds)
    for key, texts in (("EXPECT", expect), ("FORBID", forbid), ("CHECK", check)):
        for text in texts:
            fixture_paths.extend((key, p)
                                 for p in FIXTURE_PATH_RE.findall(text))
    check_fixture_paths(fixture_paths, path, missing_ok)
    check_check_shapes(check, path)
    check_literal_shapes(expect, forbid, path)
    if known_red:
        if not KNOWN_RED_RE.fullmatch(known_red):
            raise ValueError("%s: KNOWN-RED must name the issue it witnesses "
                             "(#1330), e.g. `KNOWN-RED #1216`, not %r"
                             % (os.path.basename(path), known_red))
        # A witness asserts through its CHECKs; a KNOWN-RED case without any has a red that
        # proves nothing (#653's dead-assertion note). Refuse it at parse instead.
        if not check:
            raise ValueError("%s: KNOWN-RED %s with no CHECK -- the CHECK is "
                             "the witness (#1330)"
                             % (os.path.basename(path), known_red))
    if not claim:
        raise ValueError("%s: no CLAIM (one sentence: what does this pin?)"
                         % os.path.basename(path))
    if kind not in KINDS:
        raise ValueError("%s: KIND must be one of %s, not %r"
                         % (os.path.basename(path), ", ".join(KINDS), kind))
    return {
        "name": name,
        "claim": claim,
        "kind": kind,
        "noglcheck": noglcheck,
        "args": args,
        "expect": expect,
        "forbid": forbid,
        "check": check,
        "writes": writes,
        "seeds": seeds,
        "files": files,
        "nofiles": nofiles,
        "limit": limit,
        "exit": want_exit,
        "known_red": known_red,
        "runs": runs,
    }


def parse_orbit(out):
    rows = []
    for m in ORBIT_RE.finditer(out):
        (t, frame, r, v, sma, ecc, peri_r, peri_asl, apo_r, apo_asl, inc, T,
         ttAp, ttPe, h, E, plane, lan, lpe) = m.groups()
        rows.append({
            "t": float(t), "frame": frame, "r": float(r), "v": float(v),
            "sma": float(sma), "ecc": float(ecc),
            # *_r radius from the body centre, *_asl metres above its mean sea level (#404).
            "peri_r": float(peri_r), "peri_asl": float(peri_asl),
            "apo_r": num(apo_r), "apo_asl": num(apo_asl),
            "inc": float(inc), "T": float(T),
            "ttAp": float(ttAp), "ttPe": float(ttPe), "h": float(h),
            "E": float(E),
            # Always there: tick.cpp's printf ends with this tail on every row. lan/lpe are
            # the string "-" when the reference plane has no node to measure against.
            "plane": plane, "lan": lan, "lpe": lpe,
        })
    return rows


def parse_ascent(out):
    rows = []
    for m in ASCENT_RE.finditer(out):
        (t, phase, lever, pitch, peri, apo, inc_eq, node, accel, gpull,
         why, alt_asl, v_orb, q, gamma, dv_exp, grav, drag, steer, burns) = m.groups()
        # A dashed field captures as an absent group, so it reads as None (#894).
        row = {
            "t": float(t), "phase": phase, "lever": float(lever),
            "pitch": float(pitch), "peri_asl": num(peri), "apo_asl": num(apo),
            "inc_eq": num(inc_eq), "node_r": num(node), "why": why,
        }
        # Always captured: the row's own printf emits the pair, so a row missing it is refused
        # rather than reported as None.
        row["accel"] = num(accel)
        row["g"] = num(gpull)
        # #675's profile, mandatory for the same reason. gamma additionally DASHES: a hull
        # below orbit.h's conic speed floor has the column and no angle, so a CHECK that means
        # "no reading" tests alt_asl, which never dashes.
        for key, val in (("alt_asl", alt_asl), ("v_orb", v_orb), ("q", q),
                         ("gamma", gamma), ("dv_exp", dv_exp), ("grav", grav),
                         ("drag", drag), ("steer", steer)):
            row[key] = num(val)
        row["burns"] = None if burns is None else int(burns)
        rows.append(row)
    return rows


def parse_mapb(out):
    rows = []
    for m in MAP_RE.finditer(out):
        (t, slot, nx, ny, nz, e1x, e1y, e1z, e2x, e2y, e2z, sweep,
         an, dn) = m.groups()
        def node(s):
            # "-" (or absent) = this slot has no crossing to mark.
            if not s or s == "-":
                return None
            return tuple(float(v) for v in s.strip("()").split(","))
        rows.append({
            "t": float(t), "slot": slot,
            "n": (float(nx), float(ny), float(nz)),
            "e1": (float(e1x), float(e1y), float(e1z)),
            "e2": (float(e2x), float(e2y), float(e2z)),
            "sweep": int(sweep),
            "an": node(an), "dn": node(dn),
        })
    return rows


def parse_plane(out):
    rows = []
    for m in PLANE_RE.finditer(out):
        (t, frame, plane_name, inc, ox, oy, oz, rx, ry, rz,
         nx, ny, nz, ticks, px, py, pz, sx, sy, sz, dx, dy, dz) = m.groups()
        rows.append({
            "t": float(t), "frame": frame, "plane": plane_name,
            "inc": float(inc),
            "n_orb": (float(ox), float(oy), float(oz)),
            "n_ref": (float(rx), float(ry), float(rz)),
            # n_ref x n_orb: the ascending node (orbit.h's convention).
            "node": (float(nx), float(ny), float(nz)),
            # "-" when the planes are coplanar: no node to point at.
            "ticks": ticks,
            # The prograde marker and the normal axis (the + side, like n_orb), unit, as the
            # billboards were placed. None when the state has no such direction to place them
            # from (#870): a hull resting on a world that does not turn has a conic speed of
            # solver jitter, and the markers are absent rather than pointing at that jitter.
            "prg": None if px is None else (float(px), float(py), float(pz)),
            "nrm": None if sx is None else (float(sx), float(sy), float(sz)),
            # The radial pair (#892): the line from the focus body to the hull, unit, lifted
            # into the frame the row says it is drawing in. In a bubble frame this is NOT the
            # hull's position in that frame -- the bubble's origin is the building.
            "rdl": (float(dx), float(dy), float(dz)),
        })
    return rows


def parse_dbg(out):
    rows = []
    for m in DBG_RE.finditer(out):
        (t, px, py, pz, alt, vx, vy, vz, v) = m.groups()
        rows.append({
            "t": float(t), "pos": (float(px), float(py), float(pz)),
            "alt": float(alt), "vel": (float(vx), float(vy), float(vz)),
            "v": float(v),
        })
    return rows


def parse_padshadow(out):
    rows = []
    for m in PADSHADOW_RE.finditer(out):
        (t, bid, body, elev, lit, march, driven) = m.groups()
        rows.append({
            "t": float(t), "id": bid, "body": body,
            "elev": None if elev == "-" else float(elev),
            "lit": int(lit), "march": int(march), "driven": int(driven),
        })
    return rows


def parse_lookhist(out):
    rows = []
    for m in LOOKHIST_RE.finditer(out):
        (t, w, h, sky, ground, sd, above0) = m.groups()
        rows.append({
            "t": float(t), "w": int(w), "h": int(h), "sky": float(sky),
            "ground": float(ground), "sd": float(sd), "above0": float(above0),
        })
    return rows


def parse_bldg(out):
    rows = []
    for m in BLDG_RE.finditer(out):
        (t, bid, px, py, pz, r, live) = m.groups()
        rows.append({
            "t": float(t), "id": bid,
            "pos": (float(px), float(py), float(pz)), "r": float(r),
            "live": int(live),
        })
    return rows


def parse_mapbldg(out):
    rows = []
    for m in MAPBLDG_RE.finditer(out):
        (t, focus, bid, kind, r, pts, peri_r, gate_r, px, py, pz, anc, drawn) = m.groups()
        rows.append({
            "t": float(t), "focus": focus, "id": bid, "kind": kind,
            "r": float(r), "pts": int(pts), "peri_r": float(peri_r),
            "gate_r": float(gate_r),
            "pos": (float(px), float(py), float(pz)),
            # "none" for an air platform: its pose is the wind law, so there is no
            # placement anchor to compare the mark against.
            "anchor": None if anc == "none" else tuple(float(v) for v in anc.split(",")),
            "drawn": int(drawn),
        })
    return rows


# Every shape --slew-log prints is parsed into ONE list, so a case that mixes modes has to name
# the mode it means. Keys a row does not print are None rather than absent: a missing key makes
# a case's arithmetic raise on one mode and pass on another. One builder, because three
# near-identical literals are how a new column gets added to two shapes and missed on the third.
SLEW_ROW_KEYS = ("E", "w_slew", "w_roll", "w_third", "wnorm", "alpha", "alpha_full",
                 "Ieff", "w_des", "w_cap", "tau_ask", "tau_spent", "nose", "target",
                 "wxyz", "stick")


def _slew_row(t, mode, **kw):
    row = {"t": float(t), "mode": mode}
    row.update(dict.fromkeys(SLEW_ROW_KEYS, None))
    row.update(kw)
    return row


def parse_slew(out):
    rows = []
    for m in SLEW_RE.finditer(out):
        (t, mode, ask, e, w_slew, w_roll, w_third, wmag, alpha, alpha_full, ieff,
         w_des, w_cap, tau_ask, tau_spent, nx, ny, nz, tx, ty, tz) = m.groups()
        rows.append(_slew_row(
            t, mode,
            E=float(e),
            w_slew=float(w_slew), w_roll=float(w_roll), w_third=float(w_third),
            wnorm=float(wmag),
            alpha=float(alpha), alpha_full=float(alpha_full), Ieff=float(ieff),
            # What the law wants and the ceiling on it (#678). w_cap prints "-" when unlimited:
            # a 0 there would read as a law forbidden to move, so it parses to None.
            w_des=float(w_des),
            w_cap=None if w_cap == "-" else float(w_cap),
            tau_ask=float(tau_ask), tau_spent=float(tau_spent),
            nose=(float(nx), float(ny), float(nz)),
            target=(float(tx), float(ty), float(tz)),
            # The hand on the axis alongside the law (#1137) -- the row cannot say which of
            # tau_ask is whose, but it can say whether anyone was holding a key.
            stick=tuple(float(v) for v in ask.split()),
        ))
    # Kill-rot rows, same list, keys the row does not print set to None.
    for m in KILLROT_RE.finditer(out):
        t, ask, wmag, wxyz, tau_ask, tau_spent = m.groups()
        rows.append(_slew_row(
            t, "killrot",
            wnorm=float(wmag),
            tau_ask=float(tau_ask), tau_spent=float(tau_spent),
            wxyz=tuple(float(v) for v in wxyz.split()),
            stick=tuple(float(v) for v in ask.split()),
        ))
    # Stick-only rows (#1130), same list and same reasoning.
    for m in STICK_RE.finditer(out):
        t, ask, wmag, wxyz, tau_ask, tau_spent = m.groups()
        rows.append(_slew_row(
            t, "stick",
            wnorm=float(wmag),
            tau_ask=float(tau_ask), tau_spent=float(tau_spent),
            wxyz=tuple(float(v) for v in wxyz.split()),
            stick=tuple(float(v) for v in ask.split()),
        ))
    rows.sort(key=lambda r: r["t"])
    return rows


def parse_slewrefuse(out):
    """The refusal rows, as their own list (#1474): t, the law that asked, and which kind of
    nothing it had no answer for."""
    return [{"t": float(t), "mode": mode, "why": why}
            for t, mode, why in SLEWREFUSE_RE.findall(out)]


def parse_perf(out):
    rows = []
    for m in PERF_RE.finditer(out):
        r = dict(zip(PERF_KEYS, m.groups()))
        for k in PERF_KEYS:
            if k == "ms_per_tick":
                continue
            r[k] = int(r[k]) if k in PERF_INT_KEYS else float(r[k])
        # ms/tick prints "-" when the window ran no ticks (a paused run): a rate over zero ticks
        # is not a number, so it parses to None, not 0.0 -- as w_cap in parse_slew (#678).
        r["ms_per_tick"] = None if r["ms_per_tick"] == "-" else float(r["ms_per_tick"])
        rows.append(r)
    rows.sort(key=lambda r: r["t"])
    return rows


def parse_toast(out):
    return [m.group(1).strip() for m in TOAST_RE.finditer(out)]


def parse_xfer(out):
    rows = []
    for m in XFER_RE.finditer(out):
        (t, target, ship, dv_dep, dv_cap, total, tof, v_inf, r_cap, r_cap_asl,
         bx, by, bz, retro, rev) = m.groups()
        rows.append({
            "t": float(t), "target": target,
            # The subject: whose journey this is (#809).
            "ship": ship,
            "dv_dep": float(dv_dep), "dv_cap": float(dv_cap),
            "total": float(total), "tof": float(tof),
            "v_inf": float(v_inf),
            # None = no capture burn. r_cap is a radius from the target's centre; r_cap_asl is
            # the height over its sea level (#405).
            "r_cap": num(r_cap), "r_cap_asl": num(r_cap_asl),
            "burn": (float(bx), float(by), float(bz)),
            # -1 = a log line from before the field existed, not "prograde".
            "retrograde": int(retro) if retro is not None else -1,
            "rev": int(rev) if rev is not None else -1,
        })
    return rows


def parse_relvel(out):
    rows = []
    for m in RELVEL_RE.finditer(out):
        (t, target, kind, rel_spd, tgt_v, rx, ry, rz) = m.groups()
        rows.append({
            "t": float(t), "target": target,
            # station / ship / dock: which target the markers followed (#873). A closing speed,
            # not a burn: [xferlog]'s dv_ fields are burns.
            "kind": kind, "rel_spd": float(rel_spd),
            # |target velocity| in the focus body's inertial frame.
            "tgt_v": float(tgt_v),
            # target - you, in the ship's own render frame: the retro marker's direction, and
            # -rel for the prograde one.
            "rel": (float(rx), float(ry), float(rz)),
        })
    return rows


def parse_tgtmark(out):
    rows = []
    for m in TGTMARK_RE.finditer(out):
        (t, target, kind, cx, cy, cz, r_f, ex, ey, ez, dist,
         dx, dy, dz, drawn) = m.groups()
        rows.append({
            "t": float(t), "target": target,
            # body / ship / station: which kind of target the mark followed.
            "kind": kind,
            # The target's own point in this pass's render frame -- the same targetState() the
            # solver and [relvel] lift (#1145).
            "com": (float(cx), float(cy), float(cz)),
            # |com| about the focus body's centre: an authored distance, so a CHECK can hold the
            # mark to the target's real orbit.
            "r_f": float(r_f),
            # The eye, in the same frame as com -- what makes dir checkable.
            "cam": (float(ex), float(ey), float(ez)),
            # Eye to target, which the marker's screen size ignores by design.
            "dist": float(dist),
            # The unit vector the billboard itself was handed; None when the row dashes it,
            # which is the guard above the draw saying no.
            "dir": (float(dx), float(dy), float(dz)) if dx is not None else None,
            "drawn": int(drawn),
        })
    return rows


def parse_porkchop(out):
    rows = []
    for m in PORKCHOP_RE.finditer(out):
        (t, target, n_dep, n_tof, dep_lo, dep_hi, tof_lo, tof_hi,
         dv_min, dv_hi, t_dep_min, tof_min, sweep) = m.groups()
        rows.append({
            "t": float(t), "target": target,
            "n_dep": int(n_dep), "n_tof": int(n_tof),
            # The window the sweep searched, not just what it found in it.
            "dep_lo": float(dep_lo), "dep_hi": float(dep_hi),
            "tof_lo": float(tof_lo), "tof_hi": float(tof_hi),
            "dv_min": float(dv_min), "dv_hi": float(dv_hi),
            "t_dep_min": float(t_dep_min), "tof_min": float(tof_min),
            # What the grid cost, so a case can put a ceiling on the planner's own work. The
            # arm takes a bare "-", so num(): a dashed cost reads None, not a crashed parser.
            "sweep_ms": num(sweep),
        })
    return rows


def parse_surfmap(out):
    rows = []
    for m in SURFMAP_RE.finditer(out):
        (t, body, w, h, mtype, level, ar, ag, ab, sr, sg, sb, shade, ocean,
         sites, seed, built, tmin, tmean, tmax, elo, ehi, trlo, trhi,
         lag_tau, peak_deg, sun_lon,
         rel_lo, rel_hi, rel_off_lo, rel_off_hi, rel_term_lo, rel_term_hi,
         mean4, datum4, anchor, note,
         wmin, wmean, wmax, welo, wehi, wrlo, wrhi, wrows, wcells,
         wbands, warrowrows, wrowsfrom, wnote,
         bnote, bcensus, elev_cache, sweep_ms) = m.groups()
        # A temperature row that carries neither its numbers nor a reason is a MALFORMED row, not
        # a ground row: the whole temp tail is optional in the regex, so a regression mangling
        # only those columns would otherwise turn every temperature row into a ground row. Fail
        # loudly, and fail HERE -- converting first raises TypeError from float(None), which
        # says nothing about which column went missing.
        if mtype == "temperature" and tmin is None and note is None:
            raise ValueError(
                "surfmap row claims map=temperature but carries neither temp= nor note=: "
                + m.group(0))
        # Same law for the wind map (#769): a row that says it drew one while printing neither
        # its numbers nor a reason is a mangled row, not a refusal.
        # And the same for the biome picture (#1571): the census travels with the picture, so a
        # map=biome row that printed neither is a mangled row rather than a refusal.
        if mtype == "biome" and bcensus is None and bnote is None:
            raise ValueError(
                "surfmap row claims map=biome but carries neither biome= nor note=: "
                + m.group(0))
        if mtype == "wind" and wmin is None and wnote is None:
            raise ValueError(
                "surfmap row claims map=wind but carries neither wind= nor note=: "
                + m.group(0))
        trip = lambda a, b, c: None if a is None else (float(a), float(b), float(c))
        # A column that printed '-' is an ABSENCE, the same as one the row never printed: both
        # read as None, and neither is a 0.0 a CHECK could mistake for a measurement (#727).
        dash_s = lambda s: None if s is None or s == "-" else float(s)
        rows.append({
            "t": float(t), "body": body,
            "w": int(w), "h": int(h),
            # #745: which picture this row describes, and the level it was drawn at.
            "map": mtype, "level": level,
            # #1685 P0: the world stamp -- which generator, and whether measured.
            "seed": float(seed), "built": int(built),
            # A dashed column is None, not a zero: under a temperature map there is no albedo
            # to average (the base pixels are ramp colours).
            "albedo": trip(ar, ag, ab),
            "shaded": trip(sr, sg, sb),
            "shade": shade, "ocean": ocean, "sites": int(sites),
            # The sweep's own temperatures: what it painted, the ends the LAW states at the
            # datum, the ends the PICTURE runs over, the area-weighted mean in T^4 with and
            # without the height term, and the anchor the relief-free mean comes back to
            # exactly. #793: with relief on, temp_mean4 sits BELOW the anchor by the mean
            # lapse over real terrain, so the identity pin belongs on datum_mean4.
            "temp": trip(tmin, tmean, tmax),
            "temp_ends": (float(elo), float(ehi)) if elo is not None else None,
            "temp_ramp": (float(trlo), float(trhi)) if trlo is not None else None,
            # #794: the sign of peak_deg is what no unit test of the law can see, because cos h
            # is even in h. All three dash for different reasons (no lag authored, no span to
            # have a hottest pixel in, no star to have a meridian from); dash_s reads a dash as
            # None rather than handing it to float(), whose TypeError names no column.
            "lag_tau": dash_s(lag_tau),
            "peak_deg": dash_s(peak_deg),
            "sun_lon": dash_s(sun_lon),
            # [floor m, ceiling m, K at the floor, K at the ceiling] -- only on a body whose air
            # profile lapses; None where the ground has no height term at all.
            "relief": (float(rel_lo), float(rel_hi), float(rel_off_lo), float(rel_off_hi))
                      if rel_lo is not None else None,
            # #828: [coldest K, warmest K] over the whole floor..ceiling span, which is what the
            # palette is actually priced from. Equal to relief[2:] reversed when the lapse never
            # warms with height; a tropopause inside that span moves the cold end off the summit.
            "relief_terms": (float(rel_term_lo), float(rel_term_hi))
                            if rel_term_lo is not None else None,
            "temp_mean4": None if mean4 is None else float(mean4),
            "datum_mean4": None if datum4 is None else float(datum4),
            "anchor": None if anchor is None else float(anchor),
            "note": note,
            # #839: 'hit' = this bake painted from heights an earlier bake sampled for this body
            # at this size; 'miss' = it sampled them itself; '-' = the picture reads no height at
            # all (a banded body, a refused field, a temperature map on air whose profile does not
            # lapse). A string, not None-or-bool: the three states are different news.
            "elev_cache": elev_cache,
            "sweep_ms": num(sweep_ms),
            # #769: "wind" is what the sweep painted over the ground; "wind_ends" is what the
            # body's file states at its rows; "wind_ramp" is the span the PICTURE runs over. The
            # gap between ends and ramp is the information: no ground stands in either row.
            "wind": trip(wmin, wmean, wmax),
            "wind_ends": (float(welo), float(wehi)) if welo is not None else None,
            "wind_ramp": (float(wrlo), float(wrhi)) if wrlo is not None else None,
            "wind_rows": None if wrows is None else int(wrows),
            "wind_cells": None if wcells is None else int(wcells),
            # How many (lat,lon) bands the table holds, how many rows the plan drew, and which
            # plan drew them ('bands' or 'grid'). None on a refusal, which prints no numbers.
            "wind_bands": None if wbands is None else int(wbands),
            "wind_arrow_rows": None if warrowrows is None else int(warrowrows),
            "wind_rows_from": wrowsfrom,
            "wind_note": wnote,
            # #1571: {bucket: percent of the picture's area}, e.g. {'ocean': 71.5, 'lowlands':
            # 27.7}. They sum to 100 within rounding, since every pixel lands in a bucket; an empty
            # bucket is absent from the dict rather than 0.0, so a CHECK can ask for one by name.
            "biome": None if bcensus is None else
                     {kv.split("=")[0]: float(kv.split("=")[1])
                      for kv in bcensus.split(",")},
            "biome_note": bnote,
        })
    return rows


def parse_surfmark(out):
    # The marks the Surface Map window draws. See SURFMARK_RE: this is the draw-side witness,
    # where [surfmap]'s sites= is the bake-side count.
    rows = []
    for m in SURFMARK_RE.finditer(out):
        (t, body, marks, mid, kind, label, side, twin, lon, lat) = m.groups()
        rows.append({
            "t": float(t), "body": body, "marks": int(marks),
            "id": mid,
            "kind": kind,
            "label": label,
            "side": side,
            # 1 for the copy of a site painted across the map's seam (#1324). marks= counts drawn
            # copies, so twin= is what keeps "count raised" and "appears twice" apart.
            "twin": None if twin is None else int(twin),
            "lon": None if lon is None else float(lon),
            "lat": None if lat is None else float(lat),
        })
    return rows


def parse_surfv(out):
    # The ground-track arrow #1283 draws off the ship dot. See SURFV_RE. nose= is the hull's own
    # bearing (#1321): attitude rather than track, the one direction a standing hull has.
    rows = []
    for m in SURFV_RE.finditer(out):
        (t, body, east, north, hs, hdg, arrow, nose) = m.groups()
        rows.append({
            "t": float(t), "body": body, "east": float(east), "north": float(north),
            "hs": float(hs), "hdg": None if hdg == "-" else float(hdg),
            "arrow": float(arrow), "nose": float(nose),
        })
    return rows


def parse_solar(out):
    # A dashed column reads as None, same as every other optional column: the row prints '-' when
    # the WORLD states nothing, and a CHECK that wants "absent" must ask for None, not 0.0.
    rows = []
    for m in SOLAR_RE.finditer(out):
        (t, star, dist, flux, elev, flat, body, albedo, ground_t, bb_t,
         underfoot_t, underfoot_src, swing, lag, air_t, prof_t, wgt, follow) = m.groups()
        num = lambda s: None if s == "-" else float(s)
        rows.append({
            "t": float(t), "star": star, "body": body,
            "dist": num(dist), "flux": num(flux), "elev": num(elev),
            "flat": num(flat), "albedo": num(albedo),
            "ground_T": num(ground_t), "bb_T": num(bb_t),
            "underfoot_T": num(underfoot_t), "swing": num(swing),
            # #801: the rung in the printer's own words, quotes stripped; None when the row
            # dashes, which is the same "the world states nothing" as the dash above.
            "underfoot_src": None if underfoot_src == "-" else underfoot_src.strip('"'),
            # #837: radians of phase, the authored knob behind a lagged underfoot_T. None is
            # the file stating nothing; 0.0 is a stated noon peak.
            "lag": num(lag),
            # MEASURED at the hull (vehicle.cpp's lastAirT), not recomputed for the log.
            "air_T": num(air_t), "prof_T": num(prof_t), "w": num(wgt),
            "follow": num(follow),
        })
    return rows


def parse_att(out):
    rows = []
    for m in ATT_RE.finditer(out):
        (t, nx, ny, nz, rx, ry, rz, ux, uy, uz, wx, wy, wz, wnorm,
         railed) = m.groups()
        nose = (float(nx), float(ny), float(nz))
        right = (float(rx), float(ry), float(rz))
        up = (float(ux), float(uy), float(uz))
        w = (float(wx), float(wy), float(wz))
        # The rate resolved on the ship's OWN frame -- the one the attitude path speaks (#571) --
        # so a case can tell pitch from yaw. The sign follows the AXIS, not the key: the stick
        # drives pitch about -right and yaw about -up (applyRotationForce in src/vehicle.cpp), so
        # holding W or A reads NEGATIVE. Pin magnitudes, or pin a sign knowing that.
        wroll = w[0]*nose[0] + w[1]*nose[1] + w[2]*nose[2]
        wpitch = w[0]*right[0] + w[1]*right[1] + w[2]*right[2]
        wyaw = w[0]*up[0] + w[1]*up[1] + w[2]*up[2]
        rows.append({
            "t": float(t), "nose": nose, "right": right, "up": up, "w": w,
            "wnorm": float(wnorm),
            # Signed, and the abs_ forms pre-computed: free vars in a CHECK
            # generator resolve against globals, not the locals namespace.
            "wroll": wroll, "wpitch": wpitch, "wyaw": wyaw,
            "awroll": abs(wroll), "awpitch": abs(wpitch), "awyaw": abs(wyaw),
            # 0 under physics, 1 coasting on the conic, 2 a frozen park (#1056). The rails' own
            # answer is trustworthy on 1; a 2 row prints a rate nothing is spending, so a heading
            # pin that wants a moving hull asks for 1.
            "railed": None if railed is None else int(railed),
        })
    return rows


def parse_eva(out):
    rows = []
    for m in EVA_RE.finditer(out):
        (t, mode, grounded, px, py, pz, vx, vy, vz,
         fx, fy, fz, alt, sink, viewyaw, rcs, mass, ladder, hangoff) = m.groups()
        rows.append({
            "t": float(t), "mode": mode, "grounded": int(grounded),
            "pos": (float(px), float(py), float(pz)),
            "vel": (float(vx), float(vy), float(vz)),
            "face": (float(fx), float(fy), float(fz)),
            "alt": float(alt),
            # + sunk into the drawn ground, - floating off it (#1688).
            "sink": float(sink),
            # viewyaw, not yaw: cam["yaw"] is the camera azimuth (and the other
            # input to the same attitude law, #241).
            "viewyaw": float(viewyaw) if viewyaw is not None else None,
            # what the render pass gates the RCS puff on (#242).
            "rcs": int(rcs) if rcs is not None else None,
            "mass": float(mass) if mass is not None else None,
            # the grabbed ladder part's uid, 0 = none (#1073).
            "ladder": int(ladder) if ladder is not None else None,
            # how far off the ladder line the body hangs, along its out normal (#1158).
            "hangoff": float(hangoff) if hangoff is not None else None,
        })
    return rows


def parse_water(out):
    rows = []
    for m in WATER_RE.finditer(out):
        (t, depth, vol, frac, fb, fd, vrel, wet) = m.groups()
        rows.append({
            "t": float(t), "depth": float(depth), "vol": float(vol),
            "frac": float(frac), "fb": float(fb), "fd": float(fd),
            "vrel": float(vrel), "wet": int(wet),
        })
    return rows


def parse_waterpart(out):
    rows = []
    for m in WATERPART_RE.finditer(out):
        (t, part, uid, vol, frac) = m.groups()
        rows.append({
            "t": float(t), "part": part, "uid": int(uid),
            "vol": float(vol), "frac": float(frac),
        })
    return rows


def parse_flash(out):
    rows = []
    for m in FLASH_RE.finditer(out):
        (t, ship, active, kind, part, uid, speed, impulse, other,
         px, py, pz, nx, ny, nz) = m.groups()
        rows.append({
            "t": float(t), "ship": ship, "active": int(active), "kind": kind,
            "part": part, "uid": int(uid), "speed": float(speed),
            # '-' = the printer has no impulse for this kind (splash).
            "impulse": float(impulse) if impulse != "-" else None,
            "other": other,
            "point": (float(px), float(py), float(pz)),
            "n": (float(nx), float(ny), float(nz)),
        })
    return rows


def parse_damage(out):
    rows = []
    for m in DAMAGE_RE.finditer(out):
        t, ship, part, uid, health, speed, kind = m.groups()
        rows.append({
            "t": float(t), "ship": ship, "part": part, "uid": int(uid),
            "health": int(health), "speed": float(speed), "kind": kind,
        })
    return rows


def parse_lost(out):
    rows = []
    for m in LOST_RE.finditer(out):
        t, vessel, speed, experiments, crew_home, active = m.groups()
        rows.append({
            "t": float(t), "vessel": vessel, "speed": float(speed),
            "experiments": int(experiments), "crew_home": int(crew_home),
            "active": int(active),
        })
    return rows


def parse_leglog(out):
    rows = []
    for m in LEGLOG_RE.finditer(out):
        t, ship, kind, uid, mesh, gap, comp, travel, slide, drawgap, sleeve, k, c = m.groups()
        rows.append({
            "t": float(t), "ship": ship, "kind": kind, "uid": int(uid),
            # The part's DRAWN bottom, positive: -min(z) over Body::hullVerts, so it reads like
            # the def's leg_foot / wheel_radius it is compared against. A case that does not pin
            # this column is reading a gap measured from wherever the logger guessed.
            "mesh": float(mesh),
            # How far that drawn bottom sits above the ground the row measured, and never an
            # absence: a row where the probe got no answer prints gap=air with no comp= and does
            # not match this regex. A row that HAS a gap is not necessarily touching either --
            # an airborne leg reads its distance to the terrain below -- so the beds gate on
            # comp= rather than on gap= being present.
            "gap": float(gap),
            # Suspension compression, 0..kStopMax*travel, computed off MESH (the drawn bottom)
            # rather than the def face, so gap + comp == travel whenever the stop clamp is
            # inactive. `gap` is the strut's remaining stroke, not what the player sees.
            "comp": float(comp), "travel": float(travel),
            # What the mesh is DRAWN down its strut axis, and the resulting visible float
            # (#1166). drawgap is the authored wheel_float/leg_float on a settled hull; if it
            # ever equals gap again the telescope stopped drawing, and the 1158-a/b pins say so.
            "slide": float(slide), "drawgap": float(drawgap),
            # The oleo post the renderer HUNG from the mount to cover that slide (#1302): read
            # off the draw, so -1 means nothing was drawn (no sleeve art, no slide to fill, or a
            # --no-paint run). It is the last PAINTED frame's number, so it trails slide= by a
            # frame while a hull is still settling.
            "sleeve": float(sleeve), "k": float(k),
            # c/k is the damping ratio in one read: the sizing scales the two together, so a
            # heavy hull whose k is 5x authored reads c 5x too.
            "c": float(c),
        })
    return rows


def parse_proplog(out):
    rows = []
    for m in PROPLOG_RE.finditer(out):
        (t, ship, uid, armed, thrust, watts, air, wake, bound,
         omega, step, spin, swung) = m.groups()
        rows.append({
            "t": float(t), "ship": ship, "uid": int(uid), "armed": int(armed),
            "thrust": float(thrust), "watts": float(watts), "air": float(air),
            "wake": float(wake), "bound": bound,
            # The painter's, not the law's: 0 until a frame turns the mesh, and -1-free by
            # construction because a disc that draws nothing simply never advances (#1619).
            "omega": float(omega), "step": float(step), "spin": float(spin),
            # The angle recovered from the model matrix the draw was handed. A painter that
            # computes an angle and never multiplies it in reports 0 here and reddens the bed.
            "swung": float(swung),
        })
    return rows


def parse_grndlog(out):
    rows = []
    for m in GRNDLOG_RE.finditer(out):
        (t, ship, kind, uid, ax, ay, az, nx, ny, nz, fn, ft,
         roll, pitch, yaw, comp, gap, drawgap, slip) = m.groups()
        rows.append({
            "t": float(t), "ship": ship, "kind": kind, "uid": int(uid),
            # The contact patch offset from the hull COM in the HULL's own axes (attitudeBasis
            # columns [port, up, nose]), so a parked hull reads the same arm at any heading. Its
            # first term is positive to the pilot's LEFT, so the starboard main is armx<0.
            # leglog says where a wheel is; this says what it is pushing with.
            "armx": float(ax), "army": float(ay), "armz": float(az),
            # The contact normal in WORLD axes -- the body's equatorial frame, where +y is the
            # spin axis. So local up there is NOT [0 0 1] except at the equator: n.y is the
            # site's LATITUDE, not a slope, and taking nz ~ 1 as the flat-deck test chases a
            # phantom on every Earth airfield (#1328 nearly did). What the column is FOR is the
            # surface's shape under the hull -- off a deck's edge n swings wide off site up (#1254).
            "nx": float(nx), "ny": float(ny), "nz": float(nz),
            # Force along the normal and in the ground plane. Summing Fn over DISTINCT uid per
            # substep gives what the ground carries, which on a parked hull must equal hull
            # mass * g -- #1247 pinned that the hull-vs-ground path quietly drops to 1/3 of it.
            "Fn": float(fn), "Ft": float(ft),
            # That contact's torque resolved on the hull's own axes, N m: roll about the NOSE,
            # pitch about the LATERAL axis, yaw about UP (logGroundContact prints
            # dot(tau,b[2]), dot(tau,b[0]), dot(tau,b[1]) off attitudeBasis()'s [port, up, nose]).
            # Sign, since it is not what the words suggest: a POSITIVE yaw= turns the heading
            # DOWN, not right -- "yaw right" is negative about up.
            "roll": float(roll), "pitch": float(pitch), "yaw": float(yaw),
            "comp": float(comp),
            # Depth, per substep (#1268). comp= is std::clamp'ed to 1.25 x travel inside the
            # force loop, so 0.500 on a 0.400-travel strut means "at least solid on the bump
            # stop", never "how far past it". gap= is the same ray unclamped, so it goes negative
            # exactly when the nominal contact face is under the surface; drawgap= is that face
            # minus the visual slide, i.e. what the player sees (drawgap < 0 clips into the runway).
            "gap": float(gap), "drawgap": float(drawgap),
            # Tangential speed at the patch, m/s: ~0 means the tires are not the yaw culprit.
            "slip": float(slip),
        })
    return rows


def parse_forcelog(out):
    rows = []
    for m in FORCELOG_RE.finditer(out):
        (t, hull, vecs, aero, other, fr, fu, fnose, taur, taup, tauu,
         df, dtau, silent) = m.groups()
        rows.append({
            "t": float(t), "hull": hull,
            # How many forces the frame applied, split into the eight the aero pass bills and
            # the rest (thrust, RCS, ground). The split is the point (#1328).
            "vecs": int(vecs), "aero": int(aero), "other": int(other),
            # The aero vectors summed and resolved on the hull's own axes -- the same
            # (right, up, nose) triple [drag]'s Fright/Fup/Fnose prints.
            "fr": float(fr), "fu": float(fu), "fn": float(fnose),
            # And their moments about the COM, on [grndlog]'s axes: roll about the nose,
            # pitch about the port axis, yaw about up.
            "taur": float(taur), "taup": float(taup), "tauu": float(tauu),
            # |sum - lastAeroForce| and |sum(r x F) - lastAeroTorque|: the closures. The list
            # printed above is the list the ship was pushed by, or it is not, and no arrow
            # overlay can answer that.
            "dF": float(df), "dTau": float(dtau),
            # How many parts got no row of their own this tick (#1353). Counted with the forces,
            # not against them: vecs + silent is how many parts the ledger has a word for.
            "silent": int(silent),
        })
    return rows


def parse_forcelogrow(out):
    rows = []
    for m in FSROW_RE.finditer(out):
        (t, kind, part, ax, ay, az, fx, fy, fz, mag, taur, taup, tauu,
         alpha) = m.groups()
        rows.append({
            "t": float(t), "kind": kind,
            # WHO billed this force (#1353): the catalogue def's name. Two gear_legs print the
            # same name, so this identifies the type, not the instance -- the arm separates them.
            "part": part,
            # Arm in metres from the COM, on (port, up, nose) -- [grndlog]'s arm=, so the
            # starboard main reads negative. Force components below are on (right, up, nose)
            # instead ([drag]'s vocabulary); the opposite signs are on purpose.
            "armx": float(ax), "army": float(ay), "armz": float(az),
            "fr": float(fx), "fu": float(fy), "fn": float(fz), "mag": float(mag),
            "taur": float(taur), "taup": float(taup), "tauu": float(tauu),
            # The angle the surface read, when the row carried one: a gear or a tank has no
            # angle of attack, so this is None rather than 0.
            "alpha": None if alpha is None else float(alpha),
        })
    return rows


def parse_forcesilent(out):
    rows = []
    for m in SILENT_RE.finditer(out):
        (t, part, ax, ay, az, cda, refused, why) = m.groups()
        rows.append({
            "t": float(t), "part": part,
            "armx": float(ax), "army": float(ay), "armz": float(az),
            "cdA": float(cda), "refused": float(refused), "why": why,
        })
    return rows


def parse_fuel(out):
    rows = []
    for m in FUEL_RE.finditer(out):
        t, ship, rest = m.groups()
        groups = {}
        for gm in FUEL_GROUP_RE.finditer(rest):
            res = {}
            for rm in FUEL_RES_RE.finditer(gm.group(2)):
                tanks = [float(x) for x in rm.group(4).split(",") if x]
                res[rm.group(1)] = (float(rm.group(2)), float(rm.group(3)), tanks)
            groups[int(gm.group(1))] = res
        links = []
        lm = FUEL_LINK_RE.search(rest)
        if lm:
            for pm in FUEL_LINK_PAIR_RE.finditer(lm.group(1)):
                links.append((int(pm.group(1)), int(pm.group(2))))
        rows.append({"t": float(t), "ship": ship,
                     "groups": groups, "links": links})
    return rows


def parse_drainlog(out):
    rows = []
    for m in DRAINLOG_RE.finditer(out):
        t, dt, ship, thrust, rest = m.groups()
        rates = {}
        for gm in DRAINLOG_RATE_RE.finditer(rest):
            rates[int(gm.group(1))] = float(gm.group(2))
        rows.append({
            "t": float(t), "dt": float(dt), "ship": ship,
            "thrust": float(thrust),
            "rates": rates,
        })
    return rows


def parse_power(out):
    rows = []
    for m in POWER_RE.finditer(out):
        (t, ship, powered, gen, solar, sunlit, const_draw, charge, capacity,
         active, prop, net) = m.groups()
        rows.append({
            "t": float(t), "ship": ship, "powered": int(powered),
            "gen": float(gen), "const_draw": float(const_draw),
            "charge": float(charge), "capacity": float(capacity),
            "active": float(active),
            # #1605: the disc's shaft watts, billed by the same powerTick that pays net=.
            "prop": float(prop),
            # #1050: solar is inside gen; sunlit is the hull's shadow record.
            "solar": float(solar), "sunlit": int(sunlit),
            # What powerTick balanced on (#659); None on a pre-#659 row.
            "net": num(net),
        })
    return rows


def parse_dv(out):
    rows = []
    for m in DV_RE.finditer(out):
        (t, ship, mass, hullmass, thrust, dv_del, dv_along, dv_rocket,
         prop, ve, dv_left, dv_staged) = m.groups()
        rows.append({
            "t": float(t), "ship": ship, "mass": float(mass),
            "hullmass": float(hullmass),
            "thrust": float(thrust), "dv_del": float(dv_del),
            "dv_along": float(dv_along), "dv_rocket": float(dv_rocket),
            "prop": float(prop), "ve": float(ve),
            "dv_left": float(dv_left), "dv_staged": float(dv_staged),
        })
    return rows


def parse_spin(out):
    rows = []
    for m in SPIN_RE.finditer(out):
        (t, ship, parts, mass, cx, cy, cz, railed, v,
         wx, wy, wz, wabs) = m.groups()
        row = {
            "t": float(t), "ship": ship, "parts": int(parts),
            "mass": float(mass),
            "com": (float(cx), float(cy), float(cz)),
            "railed": int(railed),
        }
        if v is not None:
            row["v"] = float(v)
        if wx is not None:
            row["w"] = (float(wx), float(wy), float(wz))
        if wabs is not None:
            row["wabs"] = float(wabs)
        rows.append(row)
    # The torque line is printed with every kinematics line, so the two lists pair by
    # order. A row whose pair is missing reads None rather than borrowing its
    # neighbour's number.
    taus = [float(x) for x in SPIN_TAU_RE.findall(out)]
    for i, row in enumerate(rows):
        row["tau"] = taus[i] if i < len(taus) else None
    return rows


def parse_gear(out):
    rows = []
    for m in GEAR_RE.finditer(out):
        (t, ship, stowed, wheels, legs, bearing, refused) = m.groups()
        rows.append({
            "t": float(t), "ship": ship, "stowed": int(stowed),
            "wheels": int(wheels), "legs": int(legs),
            "bearing": int(bearing), "refused": refused,
        })
    return rows


def parse_mass(out):
    rows = []
    for m in MASS_RE.finditer(out):
        (t, ship, parts, mass, hullmass, railed) = m.groups()
        rows.append({
            "t": float(t), "ship": ship, "parts": int(parts),
            "mass": float(mass),
            "hullmass": float(hullmass) if hullmass is not None else None,
            "railed": int(railed),
        })
    return rows


def parse_maprail(out):
    rows = []
    for m in MAPRAIL_RE.finditer(out):
        (t, rails, hulls, keys, pruned, total) = m.groups()
        rows.append({
            "t": float(t), "rails": int(rails), "hulls": int(hulls),
            "keys": int(keys), "pruned": int(pruned), "total": int(total),
        })
    return rows


def parse_fleet(out):
    rows = []
    for m in FLEET_RE.finditer(out):
        (t, ship, active, rails, frame, node, px, py, pz,
         vx, vy, vz, rx, ry, rz, d) = m.groups()
        rows.append({
            "t": float(t), "ship": ship, "active": int(active),
            "rails": int(rails), "frame": frame, "node": node,
            "pos": (float(px), float(py), float(pz)),
            "vel": (float(vx), float(vy), float(vz)),
            "rel": (float(rx), float(ry), float(rz)), "d": float(d),
        })
    return rows


def parse_shake(out):
    rows = []
    for m in SHAKE_RE.finditer(out):
        (t, a, amp, ox, oy, oz) = m.groups()
        rows.append({
            "t": float(t), "a": float(a), "amp": float(amp),
            "off": (float(ox), float(oy), float(oz)),
        })
    return rows


def parse_cam(out):
    rows = []
    for m in CAM_RE.finditer(out):
        (t, mode, focus, yaw, pitch, dist,
         fx, fy, fz, ux, uy, uz, lvx, lvy, lvz, roll, pole, spin, lon, ax1, gf,
         camh, hi, lo,
         pany, panp, aimx, aimy, pin, rmb, mmb, cap, fov) = m.groups()
        lv = None if lvx is None else (num(lvx), num(lvy), num(lvz))
        pan = None if pany is None else (float(pany), float(panp))
        aim = None if aimx is None else (float(aimx), float(aimy))
        rows.append({
            "t": float(t), "mode": mode, "focus": focus,
            "yaw": float(yaw), "pitch": float(pitch), "dist": float(dist),
            "fwd": (float(fx), float(fy), float(fz)),
            "up": (float(ux), float(uy), float(uz)),
            # Dashed fields go through num() rather than a plausible 0, so a case that selects on
            # them cannot be satisfied by a view that printed nothing (#876).
            "lv": lv,
            "roll": num(roll), "pole": num(pole), "ax1": num(ax1),
            # #1301: the body-focus pair. Dashes for a ship focus, so a case that selects on
            # spin must select body-focus rows and no other.
            "spin": num(spin), "lon": num(lon),
            "gf": num(gf),
            "camh": num(camh),
            # The live stops: pitch never leaves [lo, hi], so pin == "hi" means pitch == hi. A
            # backdrop body narrows both to its band (#1301).
            "hi": float(hi), "lo": float(lo),
            # #919: pan is the aim offset in rad, aim where that leaves the focus on screen in
            # deg (+x right, +y up). Dashed outside orbit.
            "pan": pan,
            "aim": aim,
            "pin": pin,
            "rmb": int(rmb), "mmb": int(mmb), "cap": int(cap),
            # #1069: the frustum angle the flight wheel now nudges.
            "fov": num(fov),
        })
    return rows


def parse_terrain(out):
    rows = []
    for m in TERRAIN_RE.finditer(out):
        (t, body, patches, deepest, max_depth, collider, collision,
         deep_off, cam_r, camcol, inflight, relief_over, relief_ratio) = m.groups()
        rows.append({
            "t": float(t), "body": body, "patches": int(patches),
            "deepest": int(deepest), "max_depth": int(max_depth),
            # Which level holds the hull: the number the 4x collision-vs-leaves
            # reading needs, and the one --terrain-collider-depth moves (#1576).
            "collider": int(collider),
            "collision": int(collision), "deep_off": float(deep_off),
            "cam_r": float(cam_r),
            # HERE, not somewhere: the depth of the column under the camera and how many
            # patches still owe a hand-back. camcol < collider means that point has no
            # Bullet hull under it (#1682).
            "camcol": int(camcol), "inflight": int(inflight),
            # The cull sphere's unproven premise, measured: how many live patches span
            # more than 0.65x their own width, and the worst such span/width (#1687).
            "relief_over": int(relief_over), "relief_ratio": float(relief_ratio),
        })
    return rows


def parse_terrainauth(out):
    rows = []
    for m in TERRAINAUTH_RE.finditer(out):
        body, note = m.groups()
        rows.append({"body": body, "note": note})
    return rows


def parse_groundseed(out):
    rows = []
    for m in GROUNDSEED_RE.finditer(out):
        (t, hull, body, depth, levels, reached) = m.groups()
        rows.append({
            "t": float(t), "hull": hull, "body": body, "depth": int(depth),
            "levels": int(levels), "reached": int(reached),
        })
    return rows


def parse_ground(out):
    rows = []
    for m in GROUND_RE.finditer(out):
        (t, ship, active, r, surface, depth, col, coll) = m.groups()
        rows.append({
            "t": float(t), "ship": ship, "active": int(active),
            "r": float(r), "surface": float(surface), "depth": float(depth),
            # The #1682 pair: how deep this hull's column goes, and whether it carries
            # a collider at all. coll=0 says the hull is on the analytic field.
            "col": int(col), "coll": int(coll),
        })
    return rows


def parse_groundhold(out):
    rows = []
    for m in GROUNDHOLD_RE.finditer(out):
        (t, ship, active, for_s, depth, col, coll) = m.groups()
        rows.append({
            "t": float(t), "ship": ship, "active": int(active),
            # Seconds held so far, and how far the belly got from the support it was
            # eased onto (+ under it, - above; #1682, #1691).
            "for": float(for_s), "depth": float(depth),
            "col": int(col), "coll": int(coll),
        })
    return rows


def parse_tmeshpose(out):
    rows = []
    for m in TMESHPOSE_RE.finditer(out):
        (t, body, r, md, cam_r, deep_off) = m.groups()
        rows.append({
            "t": float(t), "body": body, "r": float(r), "md": int(md),
            "cam_r": float(cam_r), "deep_off": float(deep_off),
        })
    return rows


def parse_tmesh(out):
    rows = []
    for m in TMESH_RE.finditer(out):
        (d, n, w_min, w_mean, w_max, nom, min_on, mean_on, spread,
         lat_min, lon_min, lat_max, lon_max) = m.groups()
        rows.append({
            "d": int(d), "n": int(n), "w_min": float(w_min),
            "w_mean": float(w_mean), "w_max": float(w_max), "nom": float(nom),
            "min_over_nom": float(min_on), "mean_over_nom": float(mean_on),
            "spread": float(spread),
            "lat_min": float(lat_min), "lon_min": float(lon_min),
            "lat_max": float(lat_max), "lon_max": float(lon_max),
        })
    return rows


def parse_surf(out):
    rows = []
    for m in SURF_RE.finditer(out):
        (t, agl, asl, vs, hs, lat, lon, pitch, roll, hdg, aprg, aoa, beta, cla, sm,
         tas, we, wn, wu, acc, body, bme, sit) = m.groups()
        rows.append({
            "t": float(t), "alt_agl": float(agl), "alt_asl": float(asl),
            "vs": float(vs), "hs": float(hs), "lat": float(lat),
            "lon": float(lon), "pitch": float(pitch), "roll": float(roll),
            "hdg": float(hdg),
            # #498: aprg is nose-to-AIR-relative-prograde, None when the ship had
            # no air (or no flow with a direction) to be pointed along.
            "aprg": float(aprg) if aprg is not None else None,
            # None when the ship had no air-relative flow to have an angle to.
            "aoa": float(aoa) if aoa is not None else None,
            # #450: the yaw-plane half of the same AeroFrame pair. Since #787 it goes None on a
            # STRICTER test than aoa -- the flow needs a yaw, not just a direction.
            "beta": float(beta) if beta is not None else None,
            # #717: hs above is speed over the GROUND; tas is |airRelativeVel|, the speed the
            # aero law bills. They differ by the wind projected onto the hull's heading -- how a
            # case pins that a wind moved the air rather than the hull. wind_east/north are the
            # body's authored table at this alt_asl; a body with no wind dashes, never 0.
            "tas": float(tas) if tas is not None else None,
            "wind_east": float(we) if we is not None else None,
            "wind_north": float(wn) if wn is not None else None,
            # #767: the rising component, along the local vertical. Every authored body answers
            # 0 -- the axis is the capability -- so None ("no such axis") differs from 0.
            "wind_up": float(wu) if wu is not None else None,
            # #499: cla is None with no air; sm is None with no air OR with the
            # lifting surfaces disagreeing, which is when the margin is dashed.
            "cla": float(cla) if cla is not None else None,
            "sm": float(sm) if sm is not None else None,
            "acc": float(acc),
            "body": body, "bme": bme, "sit": sit,
        })
    return rows


def parse_dockwin(out):
    rows = []
    for m in DOCKWIN_RE.finditer(out):
        (a, b, why, alA, alB, tnY, tnP, pR, pU, dR, dU, tw, rng, gap, cap, spd, alng, cls,
         atx, aty, szx, szy) = m.groups()
        rows.append({
            "a": a, "b": b, "why": why,
            # Every figure below is None on a row the gate could not measure: the panel printed
            # its sentence because there is no line to plot, not because the line is zero.
            "alignA": num(alA), "alignB": num(alB),
            "turnY": num(tnY), "turnP": num(tnP),
            "pushRight": num(pR), "pushUp": num(pU),
            "driftRight": num(dR), "driftUp": num(dU),
            # twist is the RELATIVE spin the dial points at: |w_a - w_b| in deg/s (#1041), not
            # the flight panel's "Angular rate", which is spin against the hull's own frame.
            # cap is the pair's capture distance (Vehicle::dockCaptureRange, #1152): 0.4 of the
            # shallower port's depth, floored at the collision standoff -- the gate the pilot is
            # asked to fly into.
            "twist": num(tw), "rng": num(rng), "gap": num(gap), "cap": num(cap),
            "speed": num(spd), "along": num(alng), "closing": num(cls),
            "at": (float(atx), float(aty)), "size": (float(szx), float(szy)),
        })
    return rows


def parse_bedpad(out):
    rows = []
    for m in BEDPAD_RE.finditer(out):
        (ship, body, site, deck, hsite, hasked, along, gasl, wet) = m.groups()
        # Dashed means no number, not a zero one: deck_m on an orbiting site (kerbin_dock) and
        # hdg_asked on a bed that took its site's azimuth (#1520). spawn_along dashes on a pad
        # with no deck to measure along (#1533); absent on a printer predating it. ground_asl/
        # wet dash on an orbiting site (#1685 P0): no ground there, so wet is None, not dry.
        rows.append({"ship": ship, "body": body, "site": site, "deck": num(deck),
                     "hdg_site": num(hsite), "hdg_asked": num(hasked),
                     "spawn_along": num(along) if along else None,
                     "ground_asl": num(gasl),
                     "wet": None if wet == "-" else wet == "1"})
    return rows


def parse_gline(out):
    rows = []
    for m in GLINE_RE.finditer(out):
        (d, ana, ray, over, wheel, tilt) = m.groups()
        # ray None = the collision world answered nothing here, not a zero-height hit.
        rows.append({"d": num(d), "ana": num(ana),
                     "ray": None if ray == "none" else num(ray),
                     "over": num(over) if over else None,
                     "wheel": num(wheel), "tilt": num(tilt) if tilt else None})
    return rows


def parse_sun(out):
    rows = []
    num = lambda x: None if x == "-" else float(x)
    for m in SUN_RE.finditer(out):
        (t, body, lon, lat, elev, subsolar) = m.groups()
        rows.append({"t": float(t), "body": body, "lon": float(lon),
                     "lat": float(lat), "elev": num(elev),
                     "subsolar": None if subsolar == "-"
                     else [float(x) for x in subsolar.split(",")]})
    return rows


def parse_skydim(out):
    rows = []
    for m in SKYDIM_RE.finditer(out):
        (t, sun_off, limb, in_view, lit, fade, gain) = m.groups()
        rows.append({"t": float(t), "sun_off": float(sun_off), "limb": float(limb),
                     "in_view": float(in_view), "lit": float(lit),
                     "fade": float(fade), "gain": float(gain)})
    return rows


def parse_hsi(out):
    """One row per instrument tick of the HSI window's heading-and-landing half
    (#1243) -- which is drawn only while the hull has a ground building picked as its
    nav target, so a run that never picks one has no rows rather than rows of zeros.
    Every figure comes from hsi::measure() (src/hsi.h), the one answer the panel draws
    and tests/test_hsi.cpp pins. `track` is None when the hull was too slow to have a
    ground heading: the panel had no needle to draw, so the line has no field.
    Since #1253 the panel is a compass card, and a card cannot be clicked, so the geometry
    it drew prints alongside the figures it measured: `viewhdg`/`roll` (the angles it is
    rotated by), `rollptr` (the bank pointer's bearing right of the index), `cdil`/`cdig`
    (the two needles as fractions of the deviation box's half-width), `ctr`/`rad` (where the
    card landed and how big it is, in window pixels) and `latx`/`glidy`/`rollx`/`crab` (the
    same four marks as drawn pixels, offset from that centre). None means the mark was not
    drawn: a refusal, no heading for the rose half, no ground track, or a site with no
    funnel. A case that wants the SCALE reads the fraction; one that wants the PICTURE reads
    the pixel -- they are logged separately because a mirrored draw call moves only the
    second.
    Since #1286 the card also carries a mark for the PLACE: `bear` is the bearing from the
    hull to the point `dist` measures to, and `place` the lozenge drawn at it on the rose
    ring. Neither is a spelling of `hdg`, which is the heading a landing at the approached
    end is flown; a cross-country leg puts the two ~90 deg apart, which is the confusion the
    mark exists to end. Both are None when the direction does not exist.
    Since #1341 the row also says what the vertical half is allowed to answer: `funnel` is
    "authored" (a RUNWAY's 3 deg path, and this hull inside its reach), "outofreach" (a funnel
    that exists and a tangent plane whose own error now exceeds one full scale of the bar) or
    "none" (the site authors no funnel at all). The two refusals draw the same struck-out axis,
    so the token is the only place they differ, and `glide`/`cdig`/`glidy`/`osgly`/`osgn` are
    None on either one.
    Since #1285 the range is spelled twice, because on a sphere the two differ by more than
    the instrument: `dist` is the straight line to the deck -- through the ground on a long leg
    -- and `arc` the distance over the surface, which is the figure the card's corner prints.
    `closing` is the line's rate and `gclo` the rate along the ground; `eta` is arc over gclo,
    so the distance and the time to travel it belong to one path."""
    rows = []
    for m in HSI_RE.finditer(out):
        (ship, pad, why, dist, arc, along, across, above, off, path, glide, hdg, rwy,
         clos, gclo, sink, track, trk, viewhdg, roll, rollptr, cdil, cdig,
         ctr, rad, latx, glidy, rollx, crab,
         atx, aty, szx, szy, oslax, osgly, osln, osgn, bear, place, funnel, end, disttxt,
         eta, eta_at, t) = m.groups()
        rows.append({
            "ship": ship, "pad": pad, "why": why,
            "dist": num(dist), "arc": num(arc), "along": num(along), "across": num(across),
            "above": num(above), "off": num(off), "path": num(path),
            "glide": num(glide), "hdg": num(hdg),
            "rwy": int(rwy) if rwy else None,
            "closing": num(clos), "gclo": num(gclo), "sink": num(sink), "track": num(track),
            "trk": num(trk), "viewhdg": num(viewhdg), "roll": num(roll),
            "rollptr": num(rollptr), "cdil": num(cdil), "cdig": num(cdig),
            "ctr": None if ctr == "-" else tuple(float(v) for v in ctr.split(",")),
            "rad": num(rad), "latx": num(latx), "glidy": num(glidy),
            "rollx": num(rollx),
            "crab": None if crab == "-" else tuple(float(v) for v in crab.split(",")),
            "at": (float(atx), float(aty)), "size": (float(szx), float(szy)),
            # None = no chevron. Otherwise the outermost apex's offset from the card's centre,
            # which checks the mark is OUTSIDE the deviation box (0.30 * rad) rather than on its
            # edge -- the distinction cdil=/cdig= cannot make, since they read +-1 at full scale
            # too (#1255). osln/osgn are the counts: how the mark's LENGTH is pinned.
            "oslax": num(oslax), "osgly": num(osgly),
            "osln": num(osln), "osgn": num(osgn),
            # The place mark (#1286). `bear` is the bearing FROM the hull TO the deck -- the way
            # to fly -- a different figure from `hdg`, the heading a landing is flown. None when
            # the direction does not exist (the deck's reference point within hsi::kBearFloorM,
            # in the hull's horizontal plane); `place` is the lozenge's offset from the card's
            # centre, None for that reason OR for there being no rose to draw it on.
            "bear": num(bear),
            "place": None if place in (None, "-")
                     else tuple(float(v) for v in place.split(",")),
            # What the vertical half is allowed to answer (#1341): "authored", "outofreach" or
            # "none". The latter two draw the SAME struck-out glidescope axis, so this is the
            # only field separating a site with no funnel from one that stopped being a ruler.
            "funnel": funnel,
            # Which end of the strip this row may claim (#1287): "chosen", or "abeam" when a hull
            # sits within hsi::kEndChoiceDeg of the deck's abeam line and picking a threshold is
            # finer than the card's own hair. The row is still `why=measured`, but rwy reads 0,
            # cdil/cdig dash and no gates are laid -- an instrument that declined to choose.
            "end": end,
            # The distance corner's painted text (#1285): what the card actually showed -- the
            # larger of dist and arc -- spelled as fmt_dist spells it. None on a refused card.
            "disttxt": None if disttxt in (None, "-") else disttxt,
            # The ETA corner (#1347). `eta` is the estimate in sim seconds -- the shown range
            # over the rate of that range (#1285), computed by hsi::etaSeconds -- None when the
            # shown range is not closing or closes under hsi::kTrackFloorMps. `eta_at` is the
            # STRING the corner painted ("07:21", "07:21+1"), the only way a case sees the
            # calendar half of the feature.
            "eta": num(eta),
            "eta_at": None if eta_at in (None, "-") else eta_at,
            # The sim instant of the tick, so a case can hold eta_at to the calendar at
            # t + eta rather than trusting the string on its own (#1347).
            "t": num(t),
        })
    return rows


def parse_gatehud(out):
    """One row per instrument tick (--orbit-interval) of the approach-gate ladder (#1345): the
    squares laid along a runway's 3 deg funnel, ten of them at a step that grows with the
    range. A drawn=0 row says the ladder refused -- and why= / funnel= carry the HSI card's own
    words for that refusal, because the two are the same instrument and refuse together
    (hsi::planeReaches)."""
    rows = []
    for m in GATEHUD_RE.finditer(out):
        (t, site, why, funnel, end, gates, along, step, wide, tall, bx, by, bz,
         dx, dy, dz, out_m, near, laid, drawn, pulse) = m.groups()
        rows.append({
            "t": float(t), "site": site, "why": why, "funnel": funnel, "end": end,
            "gates": int(gates),
            # The HSI card's distance along the deck, printed on both arms so a case can pin
            # WHERE the ladder switches on. None when dashed, rather than reading 0.
            "along": num(along),
            # None on a row that laid nothing: there is no placement to report.
            "step": num(step), "wide": num(wide), "tall": num(tall),
            "base": (float(bx), float(by), float(bz)) if bx is not None else None,
            "dir": (float(dx), float(dy), float(dz)) if dx is not None else None,
            # out is the hull's distance DOWN the funnel measured on the ladder -- not the
            # card's along= (measured along the deck) and not a camera range.
            "out": num(out_m), "near": int(near) if near is not None else None,
            # How many Draw calls the painter made. gates= is the law's answer; laid= is the
            # loop's, and holding them equal pins that the loop bound is the cut count.
            "laid": int(laid),
            "drawn": int(drawn),
            # #1603: where the frame that walks the ladder was painted, in rung units
            # (0..count+1). None on a refused row -- nothing painted has no phase.
            "pulse": num(pulse),
        })
    return rows


def parse_orbinfo(out):
    """One row per --info-log ORBITAL-window dump (#498). apo_* / lan / lpe / prg /
    rtg print "-" and become None; the peri_* pair and period print whatever the
    conic says, so those fields take ANY token -- the strict class would refuse an
    open conic's inf/nan and drop the whole row, taking the other 18 figures with
    it. num() then reads that non-finite token as None rather than as a float that
    makes every comparison quietly false (#901). Note the asymmetry with #408: a
    lenient arm means the row PARSES, so the dropped-row naming cannot fire and the
    loud answer is the failing CHECK itself."""
    rows = []
    for m in ORBINFO_RE.finditer(out):
        (t, body, vel, r, apo_r, apo_asl, apo_t, peri_r, peri_asl, peri_t,
         period, inc, ecc, sma, plane, lan, lpe, prg, rtg,
         energy) = m.groups()
        rows.append({
            "t": float(t), "body": body, "vel": float(vel), "r": float(r),
            "apo_r": num(apo_r), "apo_asl": num(apo_asl), "apo_t": num(apo_t),
            "peri_r": float(peri_r), "peri_asl": num(peri_asl),
            "peri_t": num(peri_t), "period": num(period),
            "inc": float(inc), "ecc": float(ecc), "sma": float(sma),
            "plane": plane, "lan": num(lan), "lpe": num(lpe),
            # nose to the CONIC's prograde / retrograde (marker_vel). The Game Debug window's
            # Prg (air) is the air-relative pair to these (#498). None when the conic has no
            # prograde to measure to at all (#870).
            "prg": num(prg), "rtg": num(rtg),
            "energy": float(energy),
        })
    return rows


def parse_sim_report(out):
    """The run-level accounting line a --timeout run prints (#402), or None when
    there is none -- a scripted run exits on its step budget and prints a different
    line, and a run the harness killed never printed one. `dropped` is 0.0 when the
    catch-up cap never bit, which is the normal case on a box with a render node;
    what it costs on one without (or with eight runs sharing it) is the point."""
    adv = SIM_ADVANCED_RE.search(out)
    if not adv:
        return None
    drop = SIM_DROPPED_RE.search(out)
    return {"advanced": float(adv.group(1)), "wall": float(adv.group(2)),
            "dropped": float(drop.group(1)) if drop else 0.0}


def parse_ctrl(out):
    """One row per surface per --drag-log sample (see CTRL_ITEM_RE). The [ctrl]
    line has no timestamp of its own, so each row carries the t= of the [drag]
    line it printed under; a row whose t is None would mean a [ctrl] with no
    readable [drag] line above it, which tick.cpp cannot produce."""
    rows = []
    t = None
    for line in out.splitlines():
        if line.startswith("[ctrl]"):
            for name, idx, axis, deg, rate in CTRL_ITEM_RE.findall(line):
                row = {"t": t, "name": name, "index": int(idx),
                       "axis": axis, "deg": float(deg)}
                # None means the row predates the hinge law (or printed without it),
                # NOT "the hinge held still" -- a held surface reads maxrate=0.
                row["maxrate"] = float(rate) if rate != "" else None
                rows.append(row)
        elif line.startswith("[drag]"):
            m = DRAG_RE.match(line)
            # A row this file refuses says nothing, so it lends no timestamp either: the
            # rows under it keep the PREVIOUS row's t, which is a plausible wrong number
            # rather than a missing one (#1404).
            t = float(m.group(1)) if m else None
    return rows


def parse_surface(out):
    """#485: one row per lifting or steering part per --drag-log sample. The
    [surface] line has no timestamp of its own either, so rows inherit the t= of
    the [drag] line above them -- and a [drag] line this file refuses lends none
    (see parse_ctrl). It only prints when a ship's surface readout is
    armed -- the flight model's SURFACE window, or --drag-log on the ship you are
    piloting -- so a case that reads it must pass --drag-log."""
    rows = []
    t = None
    for line in out.splitlines():
        if line.startswith("[surface]"):
            for name, a, q, mach, watts in SURFACE_ITEM_RE.findall(line):
                # findall hands back "" (not None) for a group that did not
                # participate, so the optional mach= and watts= test truthy.
                rows.append({"t": t, "name": name,
                             "a": None if a == "-" else float(a), "q": float(q),
                             "mach": float(mach) if mach else None,
                             "watts": float(watts) if watts else None})
        elif line.startswith("[drag]"):
            m = DRAG_RE.match(line)
            t = float(m.group(1)) if m else None
    return rows


UILIST_HEAD_RE = re.compile(r"^\[uilist\] loop=(\d+\.\d+)s items=(\d+)")
UILIST_ITEM_RE = re.compile(r'^\[uilist\] window="((?:[^"\\]|\\.)*)" '
                            r'label="((?:[^"\\]|\\.)*)"'
                            r' rect=(-?\d+),(-?\d+)-(-?\d+),(-?\d+)(.*)$')


def unescape_dump(s):
    """dumpField escapes backslash, quote and newline. Undo it, or a CHECK that names a
    label compares the escapes instead of the text the player reads."""
    return re.sub(r'\\(["\\n])', lambda m: {'n': '\n'}.get(m.group(1), m.group(1)), s)


def parse_uilist(out):
    """Every imgui item a --ui-list dump saw, tagged with its dump's time in seconds.
    Text rows are included -- the trailing ` text` marks them as not clickable, but
    they are what the player READS, and #601 made the dump carry their text so a case
    can pin a readout. #734's 2 Hz hold is only assertable because the part window's
    flow/watts rows are drawn through uiText."""
    rows = []
    t = None
    declared, seen, rowish = None, 0, 0

    def close_dump():
        # The header counts every registered item; the printer skips unlabelled entries, so
        # the counts cannot be compared. What CAN be said: row-shaped lines arrived and none
        # parsed -- a frame of only decorations is a scene, a dropped row is a format break.
        if declared and declared > 0 and seen == 0 and rowish:
            raise ValueError(
                f"uilist dump at t={t}s declared {declared} items, printed {rowish} row(s), "
                "and the parser read none -- the dump format changed")

    for line in out.splitlines():
        m = UILIST_HEAD_RE.match(line)
        if m:
            close_dump()
            t = float(m.group(1))
            declared, seen, rowish = int(m.group(2)), 0, 0
            continue
        m = UILIST_ITEM_RE.match(line)
        if t is not None and line.startswith("[uilist] window="):
            rowish += 1
        if m and t is not None:
            seen += 1
            # The rect, as numbers: where a row sits is itself a fact worth pinning -- #745's
            # chooser asks for two dropdowns ON THE SAME LINE as the buttons, i.e. same y.
            rows.append({"t": t, "window": unescape_dump(m.group(1)),
                         "label": unescape_dump(m.group(2)),
                         "rect": (int(m.group(3)), int(m.group(4)),
                                  int(m.group(5)), int(m.group(6))),
                         "clipped": " clipped" in m.group(7),
                         "cut": " cut" in m.group(7),
                         "disabled": " disabled" in m.group(7),
                         "text": " text" in m.group(7)})
    close_dump()
    return rows


# The game reports every scripted UI action on stdout: one line when it lands
# ("... window=\"W\" label=\"L\" at=x,y pressed"), one when it refuses ("... FAILED
# <why>"), plus the typed echo. A --ui-type prints a [uiclick] press too, because
# focusing a field is a click on it.
UIROW_RE = re.compile(r'^\[(uiclick|uitype|uiscroll)\] loop=(\d+\.\d+)s '
                      r'(?:path|target)="((?:[^"\\]|\\.)*)"(?: (.*))?$',
                      re.MULTILINE)
UIROW_LANDED_RE = re.compile(r'^(?:window="((?:[^"\\]|\\.)*)" '
                             r'label="((?:[^"\\]|\\.)*)" )?at=(-?\d+),(-?\d+) '
                             r'(pressed|aimed)$')


def parse_ui_actions(out):
    """(clicks, types, scrolls): every scripted UI action the game admitted to.
    `ok` is False on a refusal, whose text sits in `why` ("not found (...)",
    "disabled (...)", "MISMATCH ...", "clipped ...", "blocked ...", "off screen
    ..."). These are whole-run lists like toast/scene: a save/load case presses
    its way through the Title, and those rows are above the "Loaded game from"
    cut the world-scoped lists read from."""
    clicks, types, scrolls = [], [], []
    for m in UIROW_RE.finditer(out):
        tag, t, path, tail = m.group(1), float(m.group(2)), m.group(3), m.group(4)
        row = {"t": t, "path": path, "ok": True, "why": None,
               # The line as printed, so a guard can weigh it the way EXPECT does.
               "line": m.group(0), "tag": tag}
        if tail:
            if tail.startswith("FAILED "):
                row["ok"] = False
                row["why"] = tail[len("FAILED "):]
            else:
                lm = UIROW_LANDED_RE.match(tail)
                if lm:
                    if lm.group(1) is not None:
                        row["window"] = lm.group(1)
                        row["label"] = lm.group(2)
                    row["at"] = (int(lm.group(3)), int(lm.group(4)))
        {"uiclick": clicks, "uitype": types, "uiscroll": scrolls}[tag].append(row)
    return clicks, types, scrolls


# The aim's own report (events.cpp). There is no widget path here: the game projects the
# named PART to a pixel, so the row's "path" is the part the case asked for.
UIFOCUS_ROW_RE = re.compile(r"^\[uifocus\] '([^']*)' "
                            r"(?:re-aim )?(-> -?\d+,-?\d+|FAILED .*)$", re.MULTILINE)


def parse_ui_focus(out):
    """Every [uifocus] row, in the row shape ui_action_gaps reads. A re-aim row
    counts as that part's aim too: the case scheduled one aim and the game answered
    it again on the CUR frame, which only ever adds rows, never hides one."""
    rows = []
    for m in UIFOCUS_ROW_RE.finditer(out):
        part, tail = m.group(1), m.group(2)
        refused = tail.startswith("FAILED ")
        rows.append({"path": part, "ok": not refused,
                     "why": tail[len("FAILED "):] if refused else None,
                     "line": m.group(0), "tag": "uifocus"})
    return rows


def ui_actions(args):
    """The UI actions a case schedules, as [(flag, tag, path)] in schedule order.
    Read off the tokenized ARGS, which is what the game receives: the value is
    MS,"PATH"[,extra]. Split the way cli.cpp splits it, per flag -- a click's path
    runs to the end of the value because a label can hold a comma ("Capsule (2m,
    cylinder)", #1170), a scroll's TARGET ends at the LAST comma (NOTCHES is the
    trailing int), and --ui-type is the one flag whose path cannot hold a comma
    (TEXT follows the next one)."""
    out = []
    for i, tok in enumerate(args):
        tag = UI_ACTION_FLAGS.get(tok)
        if tag is None or i + 1 >= len(args):
            continue
        _ms, _, rest = args[i + 1].partition(",")
        if tag == "uiclick":
            path = rest
        elif tag == "uiscroll":
            path = rest.rpartition(",")[0]
        else:
            path = rest.partition(",")[0]
        out.append((tok, tag, path))
    return out


def ui_action_gaps(specs, rows, expect):
    """(#860) Two ways a scripted UI action goes silently unreal.

    missed -- the case scheduled the action and the game never reported it. The
    schedule runs on wall time and the UI advances on sim time, so on a loaded
    box the timeout can arrive before the menu is drawn; every CHECK about what
    the click was supposed to do then weighs a run where it never happened.

    refused -- the game printed FAILED and the case never said that refusal is
    the point. 148 of the 188 click-using cases held `FORBID FAILED`, and the
    rest were green over missed clicks: the red depended on a substring the case
    happened to carry. The opt-in is the case's own vocabulary -- an EXPECT that
    is a substring of the line, which is exactly how EXPECT already tests stdout.
    A case that pins its refusal is unaffected; one that relied on not having one
    now says so out loud.
    """
    got = {}
    for r in rows:
        key = (r["tag"], r["path"])
        got[key] = got.get(key, 0) + 1
    missed = []
    for flag, tag, path in specs:
        if got.get((tag, path), 0) <= 0:
            missed.append((flag, tag, path))
        else:
            got[(tag, path)] -= 1     # two clicks on one widget: two lines
    refused = [r for r in rows
               if not r["ok"] and not any(e in r["line"] for e in expect)]
    return missed, refused


def parse_scene(out):
    rows = []
    for m in SCENE_RE.finditer(out):
        frm, to, verb, t = m.groups()
        rows.append({"from": frm, "to": to, "verb": verb, "t": float(t)})
    return rows


def parse_drag(out):
    rows = []
    for m in DRAG_RE.finditer(out):
        (t, alt, rho, v, F, L, lup, up, tau, cd, a, aoa, chute, ind,
         beta, cpl, cla, sm, profile, formcp, airT, airP, airA, mach, ld,
         sidecda, sidecp, bodycda, bodycp, jeta, tas, flowl, flowd,
         tuar, taup, tauy, frig, fup, fnose, q, qpeak, siarm, boarm,
         cplarm, formarm) = m.groups()
        row = {
            # alt_asl: metres above the body's sea-level DATUM, which is NOT the ground and goes
            # negative exactly where rho peaks (#245). ([dbg] and [evalog] still print a bare
            # alt= that means ABOVE TERRAIN, which is the confusion #626 is about.)
            "t": float(t), "alt_asl": float(alt), "rho": float(rho),
            "v": float(v), "F": float(F), "cd": float(cd),
        }
        if L is not None:
            row["L"] = float(L)
        if lup is not None:
            row["L_up"] = float(lup)
        if up is not None:
            row["up"] = float(up)
        if tau is not None:
            row["tau"] = float(tau)
        if a is not None:
            row["a"] = float(a)
        if aoa is not None:
            row["aoa"] = float(aoa)
        if chute is not None:
            row["chute"] = float(chute)
        # #560: Induced= now dashes with the flow fields, because its CdA is q-NORMALISED
        # (applyInducedDrag): a parked hull's jitter flow cancels its own q out of the
        # coefficient. So None means "no flow to bill", NOT 0.000 = "the wings unloaded".
        if ind is not None:
            row["induced"] = float(ind)
        if beta is not None:
            row["beta"] = float(beta)
        if cpl is not None:
            row["cpl"] = float(cpl)
        # #454: CLa is the whole airframe's lift slope (CL·A per radian), collapsing as the
        # surfaces droop past the stall. SM is the static margin in metres, so SM > 0 is the
        # restoring one; it dashes when the ship had no lifting slope, CLa prints 0.00 there.
        if cla is not None:
            row["cla"] = float(cla)
        if sm is not None:
            row["sm"] = float(sm)
        # #455: the surfaces' own form-drag CdA -- 0.00 for a hull with no lifting or steering
        # parts, DASHED when AeroFrame had no usable flow direction (#559).
        if profile is not None:
            row["profile"] = float(profile)
        # The combined form-drag lever (#455): metres along the nose from the COM, + = ahead.
        # None when the line dashed it for want of a flow.
        if formcp is not None:
            row["formcp"] = float(formcp)
        # #552 A3: the air this row stood in. airT [K] / airP [Pa] / airA [m/s] are what the
        # body's profile says at alt_asl, and mach is the air-relative speed over airA, NOT
        # row["v"] over airA: on a spinning body the air moves (#97). All four are absent when
        # the line dashed them -- how a case tells "no air" from "air this thin".
        if airT is not None:
            row["airT"] = float(airT)
            row["airP"] = float(airP)
            row["airA"] = float(airA)
            row["mach"] = float(mach)
        # #694: the lift over the drag the air applies ALONG the flow -- the ratio a glide ratio
        # is meant to match. Absent when the line dashed it: no usable flow, or the air pushing
        # the hull instead of holding it back. A CHECK must skip None rows (#653).
        if ld is not None:
            row["ld"] = float(ld)
        # #947: the crossflow normal bill (sidecda, m2) and its lever (sidecp, m along the nose
        # from the COM, sign as cpl/formcp). The force is a flank normal -- along the flow's
        # component PERPENDICULAR TO THE PART'S AXIS -- which is why it is its own pair instead
        # of a share of Cd/A or FormCp. q x sidecda is that force's size. Absent on no-usable-flow.
        if sidecda is not None:
            row["sidecda"] = float(sidecda)
            row["sidecp"] = float(sidecp)
        # #1097: the body-lift bill (bodycda, signed m2) and its lever (bodycp, m along the nose).
        # q x bodycda is the summed body-lift force's SIZE (the column folds in the sin of the
        # angle between the part's axis and its own local flow), perpendicular to that FLOW.
        if bodycda is not None:
            row["bodycda"] = float(bodycda)
            row["bodycp"] = float(bodycp)
        # #1207: m2 of air-breathing intake the flow actually reaches -- each engine's authored
        # jet_intake_area times how much of its own shadow the silhouette union let through. The
        # THRUST still comes from the authored mouth, so jetA 0.000 on a 40 kN hull is the bill.
        if jeta is not None:
            row["jetA"] = float(jeta)
        # #1221/#1222: the air-relative speed and the flow-frame force pair. All three are absent
        # together when the row dashed them, so row["tas"] being None means "this row billed
        # nothing", not "the hull sat still" -- for that, read aoa.
        if tas is not None:
            row["tas"] = float(tas)
            row["flow_lift"] = float(flowl)
            row["flow_drag"] = float(flowd)
        # #1258: the torque's three axes. "tau" above is |lastAeroTorque| and says nothing about
        # WHICH axis the airframe is being turned on. Axes are the hull's own, in [grndlog]'s
        # vocabulary: roll about the nose, pitch about the lateral (port) axis, yaw about up.
        if tuar is not None:
            row["tau_roll"] = float(tuar)
            row["tau_pitch"] = float(taup)
            row["tau_yaw"] = float(tauy)
        # #1290: the FORCE on those same axes, so a ground roll can set the air's across-hull
        # push against a wheel's tangential force. "right" is the PILOT's right (tick.cpp negates
        # attitudeBasis()[0]). Closes on |F|: sqrt(right^2 + up^2 + nose^2) == |F|.
        if frig is not None:
            row["force_right"] = float(frig)
            row["force_up"] = float(fup)
            row["force_nose"] = float(fnose)
        # q= / qpeak=: the dynamic pressure this row's forces were billed in, and the worst this
        # hull has ever stood in. "q" is never dashed by the game, so a missing "q" means the row
        # predates the column, NOT that the air was absent. "qpeak" being None is the opposite:
        # the row's own #726 dash, "this hull has never met air" -- not the 0 a parked hull prints.
        if q is not None:
            row["q"] = float(q)
        if qpeak is not None:
            row["qpeak"] = float(qpeak)
        # #1373: "sidearm"/"bodyarm" -- the length each family's torque was bought with. Not a
        # second Cp: see DRAG_RE. Absent on the row's own dash or before the column existed.
        if siarm is not None:
            row["sidearm"] = float(siarm)
        if boarm is not None:
            row["bodyarm"] = float(boarm)
        # #1387: "cplarm"/"formarm" -- the same quotient for the axial family, whose Cp columns
        # are stations along the NOSE. A force that points along the flow turns the hull by the
        # part of its offset ACROSS the flow, so these are not a rounding of CpL=/FormCp=.
        if cplarm is not None:
            row["cplarm"] = float(cplarm)
        if formarm is not None:
            row["formarm"] = float(formarm)
        rows.append(row)
    return rows


def parse_rec_file(path):
    """--record (#662): the flight recorder's trace, read from the FILE it writes
    under the case's scratch data dir rather than from stdout. Rows are `key=value`
    pairs named by the file's own `#rec v<n> channels=<list>` header, so this parser
    is deliberately generic: a new channel needs no parser change, which is the whole
    reason the trace carries its channel list. A dashed column ('-') reads as None,
    exactly as an absent optional --drag-log field does."""
    rows = []
    with open(path, "r", errors="replace") as f:
        for line in f:
            if not line.startswith("[rec] "):
                continue          # the #rec / #ship header lines, and anything else
            row = {}
            for tok in line[len("[rec] "):].split():
                key, sep, val = tok.partition("=")
                if not sep:
                    continue
                row[key] = None if val == "-" else float(val)
            if "t" in row:
                rows.append(row)
    return rows


def parse_sweep_csv(path):
    """--aero-sweep's polar (--sweep-out NAME, #1366): read from the FILE it writes
    under the case's scratch data dir, like the recorder's trace. Columns come from
    the file's own header line (the first that is not a '#'), so adding a column to
    the polar needs no change here -- the same reason #662's trace carries its channel
    list. A '-' column reads as None: the file keeps the #726 absence spelling exactly
    as stdout does, and a CHECK that wants to treat it as a number should say so. A
    printed inf/nan reads as None through num() too (#1389): a float NaN is false in
    every direction, so the CHECK that should fail would merely not apply."""
    rows = []
    header = None
    with open(path, "r", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            if header is None:
                header = [c.strip() for c in line.split(",")]
                continue
            vals = line.split(",")
            if len(vals) != len(header):
                continue          # a torn line: skip it, and let the count say so
            row = {}
            for k, val in zip(header, vals):
                row[k] = num(val)
            rows.append(row)
    return rows


def rec_header(path):
    """The trace's header line: the channel list it promises, or '' when the file
    has none (a recorder without a header is unreadable after it is gone)."""
    try:
        with open(path, "r", errors="replace") as f:
            for line in f:
                if line.startswith("#rec "):
                    return line.split("channels=", 1)[1].strip() if "channels=" in line else ""
    except OSError:
        pass
    return ""


def first(seq):
    return seq[0]


def last(seq):
    return seq[-1]


def wine_for(game):
    """Wine binary for .exe artifacts, or None."""
    if not game.endswith(".exe"):
        return None
    return shutil.which("wine64") or shutil.which("wine")


def have_render_node():
    """True if a DRM render node is openable (SDL offscreen/EGL path)."""
    for path in sorted(glob.glob("/dev/dri/renderD*")):
        try:
            fd = os.open(path, os.O_RDWR)
        except OSError:
            continue
        os.close(fd)
        return True
    return False


def build_cmd(game, args):
    wine = wine_for(game)
    if wine:
        xvfb = shutil.which("xvfb-run")
        if xvfb:
            return [xvfb, "-a", wine] + [game] + args
        return [wine] + [game] + args

    if VISIBLE:
        # Watch mode: a real window, so borderless makes it the size it is.
        return [game] + args + ["--borderless"]

    # SDL offscreen (EGL) when a render node is usable; else Xvfb/GLX.
    if have_render_node():
        return [game] + args

    if os.environ.get("DISPLAY") and shutil.which("xvfb-run") is None:
        return [game] + args
    xvfb = shutil.which("xvfb-run")
    if xvfb:
        return [xvfb, "-a"] + [game] + args
    # Bare (will fail to open a window -- the case reports it).
    return [game] + args


def launch_env(game):
    """Environment overrides for the game process, or None to inherit."""
    wine = wine_for(game)
    if wine:
        # WINEDEBUG=-all: Wine's own "GL_" chatter would trip FORBID GL_.
        prefix = os.path.join(REPO_ROOT, "tmp", "wine")
        os.makedirs(prefix, exist_ok=True)
        env = dict(os.environ)
        env["WINEPREFIX"] = prefix
        env["WINEDEBUG"] = "-all"
        return env
    if VISIBLE:
        # Inherit everything: SDL finds the desktop through DISPLAY itself.
        return None
    if have_render_node():
        env = dict(os.environ)
        # offscreen driver + no DISPLAY so SDL cannot fall through to X11.
        env["SDL_VIDEODRIVER"] = "offscreen"
        env.pop("DISPLAY", None)
        return env
    return None


# A CHECK whose all()/any() walked an EMPTY input asserts nothing: a filter that keeps no rows
# stays true, so a renamed log column or a typo in a row key silently deletes the assertion
# (#653). The harness cannot know whether an empty filter WAS the point, so this records the
# fact instead of reddening: the line lands in summary.json's diag with NOTE_PREFIX.
NOTE_PREFIX = "#note "
_builtin_all, _builtin_any = all, any


def recording_aggregates(vacuous):
    """all/any for the CHECK namespace, counting how often they saw no rows.

    Only the FIRST element is pulled out and tested by hand, so the builtin's
    short-circuit survives: forcing the iterable to a list would evaluate rows a
    passing CHECK never needed to reach, and a row that raises on element 7 would
    turn a pass into "CHECK raised"."""
    def rec_all(ip):
        it = iter(ip)
        try:
            head = next(it)
        except StopIteration:
            vacuous.append("all()")
            return True
        if not head:
            return False
        return _builtin_all(it)

    def rec_any(ip):
        it = iter(ip)
        try:
            head = next(it)
        except StopIteration:
            vacuous.append("any()")
            return False
        if head:
            return True
        return _builtin_any(it)
    return rec_all, rec_any


def vacuous_note(what, expr):
    """The note line for one vacuous aggregate (#653)."""
    verdict = "true" if what == "all()" else "false"
    return ("%sCHECK's %s walked an empty input, so it is vacuously %s and pins "
            "nothing (#653): %s" % (NOTE_PREFIX, what, verdict, expr))


# Two kinds of empty selection: a semantic filter can mean the world was quiet, a TIME
# window cannot -- the bed's own gesture scheduled rows into that span (#1643). Only a
# filter that is nothing but `row["t"]` between numbers counts; see window_conjunct.
TW_NAMES = {"all": "__tw_all", "any": "__tw_any"}
WINDOW_FAIL_MARK = " (#1643)"
_tw_cache = {}


def loop_vars(comp):
    """Names a comprehension binds, so a `t` read can be told as sitting on a row of its
    own sequence rather than on some other list's row."""
    out = set()
    for g in comp.generators:
        elts = ([g.target] if isinstance(g.target, ast.Name)
                else list(g.target.elts)
                if isinstance(g.target, (ast.Tuple, ast.List)) else [])
        out.update(n.id for n in elts if isinstance(n, ast.Name))
    return out


def row_t_read(node, bound):
    """`r["t"]` where r is one of this comprehension's own loop variables."""
    return (isinstance(node, ast.Subscript) and isinstance(node.slice, ast.Constant)
            and node.slice.value == "t" and isinstance(node.value, ast.Name)
            and node.value.id in bound)


def number_literal(node):
    return isinstance(node, ast.Constant) and isinstance(node.value, (int, float))


def window_conjunct(node, bound):
    """A filter conjunct that says only "this row's t sits between numbers".

    `r["t"] == f["t"]` and `abs(g["t"] - l["t"]) < 0.006` pair two lists, so an empty
    selection there can be a fact about the other list; `t < 25.0 and abs(beta) < 4.0` can
    go empty on its meaning half. Those keep #653's note, whose line about them is already
    the honest one. A relative window (`e["t"] > gt`, gt computed from another row) is not
    a span the harness can name either.
    """
    if isinstance(node, ast.BoolOp) and isinstance(node.op, ast.And):
        return all(window_conjunct(v, bound) for v in node.values)
    if not isinstance(node, ast.Compare):
        return False
    sides = [node.left] + list(node.comparators)
    return (any(row_t_read(s, bound) for s in sides)
            and all(row_t_read(s, bound) or number_literal(s) for s in sides))


def mark_window_aggregates(tree):
    """Rewrite all()/any() whose filter is purely a time window to the window-aware names,
    handing them the filter text so the failure can name the window that came up empty."""
    hit = False
    for node in ast.walk(tree):
        if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                and node.func.id in TW_NAMES and len(node.args) == 1
                and not node.keywords
                and isinstance(node.args[0], (ast.GeneratorExp, ast.ListComp))):
            continue
        ifs = [c for g in node.args[0].generators for c in g.ifs]
        bound = loop_vars(node.args[0])
        if not ifs or not all(window_conjunct(c, bound) for c in ifs):
            continue
        node.func = ast.Name(id=TW_NAMES[node.func.id], ctx=ast.Load())
        node.args.append(ast.Constant(" and ".join(ast.unparse(c) for c in ifs)))
        hit = True
    return hit


def window_code(expr):
    """The eval-able form of a CHECK: the string itself when it has no time window."""
    code = _tw_cache.get(expr)
    if code is None:
        try:
            tree = ast.parse(expr, mode="eval")
        except SyntaxError:
            code = expr          # check_check_shapes refused this one already
        else:
            code = (compile(ast.fix_missing_locations(tree), "<check>", "eval")
                    if mark_window_aggregates(tree) else expr)
        _tw_cache[expr] = code
    return code


def window_aggregates(empty):
    """all/any for a CHECK whose filter is a time window. Same one-element peek as
    recording_aggregates, so the builtin's short-circuit survives; an empty input is
    recorded for the caller to redden rather than noted."""
    def missed(window):
        if window not in empty:    # one CHECK can ask the same window fifteen times
            empty.append(window)

    def tw_all(ip, window):
        it = iter(ip)
        try:
            head = next(it)
        except StopIteration:
            missed(window)
            return True
        if not head:
            return False
        return _builtin_all(it)

    def tw_any(ip, window):
        it = iter(ip)
        try:
            head = next(it)
        except StopIteration:
            missed(window)
            return False
        if head:
            return True
        return _builtin_any(it)
    return tw_all, tw_any


def empty_window_fail(expr, windows):
    """The failure line for a CHECK whose time window caught no row. Prefixed like a
    CHECK failure so the runner reports it as one; carries WINDOW_FAIL_MARK so a KNOWN-RED
    bed (#1330) cannot read a sampling miss as the bug it witnesses."""
    return ("%s%s -- no row landed in its window (%s), so the aggregate walked nothing "
            "and pinned nothing%s" % (CHECK_FAIL_PREFIXES[0], expr, "; ".join(windows),
                                      WINDOW_FAIL_MARK))


def notes_only(diag):
    """Is every diagnostic line a note? One expression, so nothing that counts
    diagnostics gets to re-decide what a failure is."""
    return all(line.startswith(NOTE_PREFIX) for line in diag)


KNOWN_RED_PREFIX = NOTE_PREFIX + "KNOWN-RED "


def known_red_verdict(known, diag, n_checks):
    """#1330: the verdict for a `KNOWN-RED #NNN` case, where the RED is the
    assertion.

    A witness case is the end of a curve the fix has not reached: 1216-b holds a
    20.8 m/s arrival against the strut law and has failed since the day it was
    written, on purpose. Reporting that as a plain FAIL costs every triage a
    page of header prose -- #1201's pass was five reds, one of which was exactly
    this -- so an expected red moves to its own column. Every failure line
    becomes a note carrying the issue it witnesses, which keeps notes_only() --
    the one expression that decides what a failure is -- telling the truth.

    A witness that no longer witnesses asserts nothing, which is the same dead
    assertion #653 files a note for, only here it is loud: the case reddens with
    KNOWN-RED STALE until the keyword goes or the ticket closes.

    A red with no CHECK verdict in it is NOT the witnessed bug -- a crash, a
    missing EXPECT, a log tag renamed out from under the parser (the #408 shape)
    -- so it stays a failure. The keyword witnesses its own assertions. #1643's
    empty-window line is the same kind of not: the bed stopped sampling, so it
    stays red and does not count as a witness.
    """
    fails = [ln for ln in diag if not ln.startswith(NOTE_PREFIX)]
    witnessed = [ln for ln in fails if WINDOW_FAIL_MARK not in ln]
    nchk = sum(1 for ln in witnessed if ln.startswith(CHECK_FAIL_PREFIXES))
    if not nchk:
        if not fails:
            return False, diag + [
                "KNOWN-RED STALE: %s now passes -- remove the keyword or close "
                "the ticket (#1330)" % known]
        return False, diag + [
            "%s%s: the case is red, but not one CHECK among its %d failed, so "
            "the keyword is not what this red answers for (#1330)"
            % (KNOWN_RED_PREFIX, known, n_checks)]
    marked = [ln if (ln.startswith(NOTE_PREFIX) or WINDOW_FAIL_MARK in ln)
              else KNOWN_RED_PREFIX + known + " expected while it is open | " + ln
              for ln in diag]
    return True, (["%s%s (%d/%d checks): the case fails while %s is open, which "
                   "is what it is for (#1330)"
                   % (KNOWN_RED_PREFIX, known, nchk, n_checks, known)] + marked)


def verdict_word(passed, known, err=False):
    """The column a case prints in.

    `passed` is what run_case returned, which for a KNOWN-RED case is the
    FLIPPED verdict: known_red_verdict() turns an expected red into notes so
    notes_only() stays the one expression that decides what a failure is, and a
    witness that goes green is reddened instead. True therefore means "red as
    designed" and False means "stale, or red for a reason the keyword does not
    witness" (#1330). verdict_state() is the readable spelling of the same two
    values -- prefer it anywhere the word is more than decoration."""
    state = verdict_state(passed, known, err)
    return {"pass": "PASS", "fail": "FAIL",
            "known-red": "KNOWN-RED %s" % known,
            "known-red-stale": "KNOWN-RED STALE",
            "runner-error": "RUNNER ERROR"}[state]


# The runner could not grade this case: the file did not parse, or run_case raised --
# usually before the game booted, which is why those rows read 0.0s (#1539).
RUNNER_ERROR = "runner error: "


def runner_error(diag):
    """Whether a result's own diag says the harness failed rather than the game.
    run_one() is the only writer of the tag, at its two give-up sites."""
    return bool(diag) and diag[0].startswith(RUNNER_ERROR)


def verdict_state(passed, known, err=False):
    """pass | fail | known-red | known-red-stale | runner-error, from the same
    values verdict_word() reads. One spelling, so the table, the counts and
    summary.json cannot disagree about which bucket a witness sits in (#1330),
    and a sweep's red count can mean "the game said no" (#1539)."""
    if err:
        return "runner-error"
    if not known:
        return "pass" if passed else "fail"
    return "known-red" if passed else "known-red-stale"


def verdict_counts(results):
    """(green, red_as_designed, failed, runner_errors) for a batch. A stale witness
    counts as failed, an expected red as neither, and every case lands in exactly
    one of the four (#1330, #1539)."""
    states = [verdict_state(r[2], r[6], runner_error(r[3])) for r in results]
    designed = states.count("known-red")
    broken = states.count("runner-error")
    failed = states.count("fail") + states.count("known-red-stale")
    return len(results) - failed - designed - broken, designed, failed, broken


def check_verdict(expr, check_globals, empty_windows=None):
    """One CHECK: None when it passes, else the failure line to report. The
    tuple test is the #650 backstop for a tuple the case file does not spell
    out -- a helper that hands back a row, `CHECK first(pairs)`: a non-empty
    tuple is always true, and a dead assertion is worse than a failing one. An
    EMPTY tuple is left to truthiness: it is always false, and "CHECK failed"
    is the honest line for it. Everything else keeps today's truthiness,
    because `re.search(...)` -- a Match, not a bool -- is the shipped idiom in
    58 CHECK lines. The truthiness test stays inside the try: a value whose
    __bool__ raises was reported as `CHECK raised` before, and still is.

    `empty_windows` is the sink the window-aware aggregates (#1643) fill: a CHECK whose
    time window caught no row reports that as its failure, whether the aggregate's own
    value said true (all) or false (any) -- the honest line is "you sampled nothing"."""
    if "__tw_all" not in check_globals:
        # A caller without the sink (the self-test, mostly) still gets a CHECK that runs;
        # only the window diagnosis is missing, not the verdict.
        check_globals["__tw_all"] = lambda ip, w: _builtin_all(ip)
        check_globals["__tw_any"] = lambda ip, w: _builtin_any(ip)
    try:
        val = eval(window_code(expr), check_globals)  # noqa: S307 - trusted case files
        if isinstance(val, tuple) and val:
            return ("CHECK evaluated to a tuple, which is always true -- a "
                    "trailing comma, or a helper that returns one (#650): %s"
                    % expr)
        if callable(val):
            return ("CHECK evaluated to a callable, which is always true -- "
                    "the lambda was written but never passed anything: %s" % expr)
        if empty_windows:
            return empty_window_fail(expr, empty_windows)
        if not val:
            return CHECK_FAIL_PREFIXES[0] + expr
    except Exception as e:
        return "%s%r (%s)" % (CHECK_FAIL_PREFIXES[1], expr, e)
    return None


def compare_runs(out1, out2):
    """(#1326) Compare two runs of one command: (lines compared, [(index, line1,
    line2), ...]). Everything is compared, in order, except the run's own timing
    (RUNS_SKIP_RE) -- --perf's per-frame costs and the --timeout accounting line
    say how the PROCESS ran, not what the world did, so two honest runs may differ
    there and no case should have to argue about it.

    A missing or extra tail is reported as a difference against "" so it lands in
    the same list: a run that died early is exactly the kind of disagreement this
    asks about, and it usually differs in its last rows rather than its first."""
    keep = lambda ln: not RUNS_SKIP_RE.search(ln)
    a = [ln for ln in out1.splitlines() if keep(ln)]
    b = [ln for ln in out2.splitlines() if keep(ln)]
    # Compared with the cost fields blanked, echoed as printed (#1450): a diff a case has to
    # read should show the numbers the game really printed, not the runner's placeholders.
    diffs = [(i, x, y) for i, (x, y) in enumerate(zip(a, b))
             if RUNS_COST_RE.sub(r"\1=-", x) != RUNS_COST_RE.sub(r"\1=-", y)]
    if len(a) != len(b):
        # A run that died early is exactly the disagreement this asks about, so the shortfall
        # is a difference like any other, with the missing line spelled out.
        n = min(len(a), len(b))
        diffs.append((n,
                      a[n] if n < len(a) else "<run 1 has no line %d>" % (n + 1),
                      b[n] if n < len(b) else "<run 2 has no line %d>" % (n + 1)))
    return max(len(a), len(b)), diffs


def exit_code_note(code):
    """A negative exit code is a signal, and `exit code -11` on its own reads like a crash the
    game chose rather than one done to it (#1475). Under a busy sweep the difference could be
    the OOM killer, a driver, or a real teardown race -- so name the signal the OS used."""
    if code >= 0:
        return "%d" % code
    try:
        return "%d (%s)" % (code, signal.Signals(-code).name)
    except ValueError:
        return "%d (no signal %d on this platform)" % (code, -code)


def arg_value(args, flag):
    """The value following `flag` in a case's ARGS, or None. Case args are already
    shlex-split, so a flag and its value are always separate elements."""
    for i, a in enumerate(args):
        if a == flag and i + 1 < len(args):
            return args[i + 1]
    return None


SCRIPTED_INPUT_FLAGS = ("--sim-press", "--sim-mouse", "--ui-click", "--ui-scroll",
                        "--ui-type", "--ui-focus")
PIN_STEP_CAP = 120000   # 33 min of sim at 60 Hz: past that a pinned run is a chore


def expect_hit(needle, out, pinned):
    """One EXPECT line against this run's stdout. A pinned run stops at its step budget,
    so the "Timeout reached" line a case writes as its ran-to-the-end witness can never
    print; "Sim steps reached" is that witness on the pinned clock (#1483)."""
    if needle in out:
        return True
    return pinned and needle.startswith("Timeout reached") and "Sim steps reached" in out


def pin_steps(args, hz=60.0):
    """How many `--sim-steps` would pin this case to its own --timeout budget (#1475).

    Under --sim-steps the game drives scripted input from a clock that is a pure function
    of the step index, so a press lands on the same sim tick whatever the machine is
    doing; live, it lands on wall-clock ms and a loaded box slides it across the timeline.
    That is why cases like tvc-slew-prograde can redden in a wide sweep while the game
    itself reports a full-speed run (12.1 s of sim in 12.0 s of wall).

    Returns (steps, why) or (None, why) when pinning would change what the case asks for:
    already pinned, no scripted input, no --timeout to size the budget from, a case that
    caps its own frame rate, or a paused / absurdly warped run where timeout x accel x hz
    is not the run the case wants."""
    if "--sim-steps" in args:
        return None, "already pins --sim-steps"
    if not any(a in SCRIPTED_INPUT_FLAGS for a in args):
        return None, "no scripted input to pin"
    # A capped frame rate cannot spend timeout x 60 frames before its own --timeout stops
    # the wall clock -- the game prints "N of M scripted frames never ran". 30 of the 80
    # pinned movers were this arithmetic, not a moved world (#1483).
    try:
        cap = float(arg_value(args, "--frame-cap") or 0)
    except ValueError:
        return None, "unparseable --frame-cap"
    if cap > 0.0:
        return None, "caps its own frame rate (--frame-cap %g)" % cap
    raw_to = arg_value(args, "--timeout")
    if raw_to is None:
        return None, "no --timeout to size the budget from"
    try:
        timeout = float(raw_to)
        accel = float(arg_value(args, "--time-accel") or "1")
    except ValueError:
        return None, "unparseable --timeout/--time-accel"
    if timeout <= 0.0:
        return None, "no --timeout budget"
    if accel <= 0.0:
        return None, "--time-accel %g never advances the sim" % accel
    steps = int(round(timeout * accel * hz))
    if steps > PIN_STEP_CAP:
        return None, "would need %d steps (> %d)" % (steps, PIN_STEP_CAP)
    return steps, "pinned"


def run_case(case):
    """Run one case. Returns (passed, diagnostics-lines, out, duration_s)."""
    game = GAME or os.path.join(REPO_ROOT, "osp")
    if not os.path.exists(game):
        return False, ["%s not found; run `make` first"
                       % os.path.relpath(game, REPO_ROOT)], "", 0.0
    # Nothing to clean for ImGui layout: main.cpp sets io.IniFilename = nullptr, so
    # the game neither reads nor writes imgui.ini (#45). If that is ever re-enabled
    # it lands in the process cwd -- the shared repo root -- and needs a per-case path.

    # Scratch --data-dir per case so settings/saves cannot leak between runs. saves/ is
    # wiped, not just settings.json: a case that saves leaves the slot on disk, and a
    # later case asking "does the player have a save?" would answer for the previous
    # run. ships/ likewise -- the VAB writes there.
    data_dir = os.path.join(REPO_ROOT, "tmp", "e2e", "data", case["name"])

    def prep():
        """Sweep the scratch dir and stage this case's WRITE/SEED fixtures.
        A RUNS case calls this before every spawn, so run 2 starts in the world
        the case asked for rather than in the world run 1 left behind (#1326)."""
        os.makedirs(data_dir, exist_ok=True)
        try:
            os.remove(os.path.join(data_dir, "settings.json"))
        except FileNotFoundError:
            pass
        shutil.rmtree(os.path.join(data_dir, "saves"), ignore_errors=True)
        shutil.rmtree(os.path.join(data_dir, "ships"), ignore_errors=True)
        # The flight recorder writes traces here (#662) and --aero-sweep its polars (#1366),
        # so the same rule as the save slots: a run that stops writing the CSV would
        # otherwise stay green off the previous case's file, every row and CHECK of it.
        shutil.rmtree(os.path.join(data_dir, "flights"), ignore_errors=True)
        shutil.rmtree(os.path.join(data_dir, "sweeps"), ignore_errors=True)

        # WRITE staging (after cleanup so a fixture is live for exactly this
        # case). settings.json goes in the scratch data dir (datadir.h).
        for wpath, wcontent in case.get("writes", []):
            target = (os.path.join(data_dir, "settings.json")
                      if wpath == "settings.json"
                      else os.path.join(REPO_ROOT, wpath))
            with open(target, "w") as wf:
                wf.write(wcontent)

        # SEED staging: an existing save tree under the scratch data dir, so a
        # case can boot straight into "there is a save to resume".
        for src, dst, age_days in case.get("seeds", []):
            shutil.copytree(os.path.join(REPO_ROOT, src),
                            os.path.join(data_dir, dst))
            if age_days is not None:
                # copytree preserves the fixture's mtime, and every fixture shares
                # one (the checkout time), so an age has to be stamped explicitly.
                meta = os.path.join(data_dir, dst, "save.json")
                t = time.time() - age_days * 86400.0
                os.utime(meta, (t, t))

    prep()

    # GL_ is the suite's GL-error tripwire: the game prints "GL_<ENUM> - file:line" from
    # its glGetError drains, and those drains are off by default (the call can flush the
    # command buffer, ~100 sites). Every case gets them unless NOGLCHECK says its timing
    # is the subject; --gl-debug's driver chatter trips the same FORBID.
    args = list(case["args"])
    if not case.get("noglcheck"):
        args.append("--gl-error-checks")
    # The e2e world (#1542): every case flies the content snapshot, uniformly.
    # Injected here, not in 700 case files, so a case's res/... paths stay as
    # written. Content correctness is make test's job (generators + loader tests).
    if not any(a == "--res-overlay" or a.startswith("--res-overlay=")
               for a in args):
        args += ["--res-overlay", E2E_WORLD]

    # --pin-steps (#1475): move a wall-clock case onto the game's deterministic step
    # clock. Applied before the command is built; the note travels with the verdict.
    pin_note = None
    pinned = False
    if PIN_STEPS:
        steps, why = pin_steps(args)
        if steps:
            pinned = True
            args += ["--sim-steps", str(steps)]
            # A pinned run spends 8 s of sim in ~2 s of wall, which is not enough wall
            # for a worker bake: ask for those jobs inline so their rows exist (#1538).
            inline = ("--jobs-sync" not in args
                      and any(f in args for f in JOB_LOG_FLAGS))
            if inline:
                args += ["--jobs-sync"]
            pin_note = NOTE_PREFIX + ("pin-steps: %d steps (%s x %s x 60 Hz) instead of "
                                      "the wall clock%s (#1475)"
                                      % (steps, arg_value(case["args"], "--timeout"),
                                         arg_value(case["args"], "--time-accel") or "1",
                                         " + jobs inline" if inline else ""))
        else:
            pin_note = NOTE_PREFIX + "pin-steps: left on the wall clock -- %s (#1475)" % why

    cmd = build_cmd(game, args + ["--data-dir", data_dir])
    env = launch_env(game)
    if SHOW_CMD:
        # Quoted so the line pastes straight into a shell (the --ui-click paths carry spaces).
        print("cmd  %s: %s" % (case["name"],
                               " ".join(shlex.quote(a) for a in cmd)),
              flush=True)
        if env:
            extra = {k: v for k, v in env.items() if os.environ.get(k) != v}
            if extra:
                print("env  %s: %s" % (case["name"],
                                       " ".join("%s=%s" % kv
                                                for kv in sorted(extra.items()))),
                      flush=True)
    diag = []
    if pin_note:
        diag.append(pin_note)
    limit = LIMIT if LIMIT is not None else case["limit"]

    def spawn():
        """One boot of the game with this case's ARGS: (out, exit_code,
        timed_out, duration_s)."""
        # Own process group so a timeout can kill wine + the game PE + Xvfb.
        t0 = time.monotonic()
        timed_out = False
        exit_code = None
        out = ""
        proc = subprocess.Popen(
            cmd, cwd=REPO_ROOT, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, env=env, start_new_session=True,
        )
        try:
            out_bytes, _ = proc.communicate(timeout=limit)
            out = out_bytes.decode("utf-8", "replace")
            exit_code = proc.returncode
        except subprocess.TimeoutExpired as e:
            timed_out = True
            out = (e.output or b"").decode("utf-8", "replace")
        finally:
            if proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    pass
        return out, exit_code, timed_out, time.monotonic() - t0

    # RUNS (#1326): the same command again, from a swept scratch dir. The CHECKs below read
    # run 1, and that is the right thing -- if the world answers the same way twice, run 1's
    # verdict IS the case's verdict. What the extra runs add is the comparison a case file
    # cannot make for itself: every line of run 2 against run 1 except its own timing.
    out, exit_code, timed_out, duration = spawn()
    # Counts ACROSS the comparisons a RUNS case makes: RUNS 2 compares once, RUNS 4 three
    # times against run 1. `run_diffs` is what turns the comparison into a CHECK -- without
    # it a KNOWN-RED witness (#1330) would have no CHECK verdict to witness.
    compared = 0
    diff_lines = 0
    differed = False
    for run_no in range(2, case["runs"] + 1):
        prep()
        out2, exit2, timed2, dur2 = spawn()
        duration += dur2
        if timed2 or exit2 != exit_code:
            diag.append("run %d of %d did not finish like run 1 (exit %s, timed out %s; "
                        "run 1 exited %s, timed out %s)"
                        % (run_no, case["runs"], exit_code_note(exit2), timed2,
                           exit_code_note(exit_code), timed_out))
            differed = True
            continue
        run_compared, diffs = compare_runs(out, out2)
        compared += run_compared
        diff_lines += len(diffs)
        for i, l1, l2 in diffs[:RUNS_DIFF_MAX]:
            diag.append("run %d of %d differs from run 1 at line %d: %r vs %r"
                        % (run_no, case["runs"], i + 1,
                           l1[:RUNS_ECHO_CHARS], l2[:RUNS_ECHO_CHARS]))
        # The count always travels with the pairs: one differing line out of 157 and
        # 43 out of 157 are different bugs.
        if diffs:
            diag.append("run %d of %d differs from run 1 in %d of %d compared line(s)%s"
                        % (run_no, case["runs"], len(diffs), run_compared,
                           " (first %d shown)" % RUNS_DIFF_MAX
                           if len(diffs) > RUNS_DIFF_MAX else ""))
            differed = True
    if case["runs"] > 1 and not differed:
        # A pin nobody can see is a pin nobody trusts: say what the comparison
        # actually covered, on the green path too.
        diag.append(NOTE_PREFIX + "RUNS %d: %d line(s) compared against run 1, "
                                  "identical (#1326)" % (case["runs"], compared))

    # 1) exit code
    if timed_out:
        diag.append("runner timeout after %.0fs (%s)"
                    % (limit, "--limit" if LIMIT is not None else "LIMIT"))
    elif exit_code != case["exit"]:
        diag.append("exit code %s (expected %s)"
                    % (exit_code_note(exit_code), case["exit"]))

    # 2) EXPECT / FORBID
    missing = [s for s in case["expect"] if not expect_hit(s, out, pinned)]
    for s in missing:
        diag.append("EXPECT not found: %r" % s)
    hit = [s for s in case["forbid"] + DEFAULT_FORBID if s in out]
    for s in dict.fromkeys(hit):
        diag.append("FORBID found: %r" % s)

    # 3) CHECK
    # Telemetry belongs to the world that printed it. A successful load starts a new one,
    # so rows before the LAST load line describe a world the case is no longer testing --
    # a sheet load from the Title would otherwise leave the Title's rows at the head of
    # every list. `scene` and `toast` deliberately stay whole-run: they describe the run.
    cut = out.rfind("Loaded game from ")
    world = out[cut:] if cut >= 0 else out
    # The lists fed from `world` describe the vessel that was ACTIVE when the line
    # printed, so parse_scoped stamps row["ship"] from the game's markers (#447);
    # perf/toast/scene read the whole run and stay unattributed, as they already are.
    orbit = parse_scoped(world, parse_orbit)
    dbg = parse_scoped(world, parse_dbg)
    bldg = parse_scoped(world, parse_bldg)
    padshadow = parse_scoped(world, parse_padshadow)
    lookhist = parse_scoped(world, parse_lookhist)
    xfer = parse_scoped(world, parse_xfer)
    porkchop = parse_scoped(world, parse_porkchop)
    surfmap = parse_scoped(world, parse_surfmap)
    surfmark = parse_scoped(world, parse_surfmark)
    surfv = parse_scoped(world, parse_surfv)
    solar = parse_scoped(world, parse_solar)
    att = parse_scoped(world, parse_att)
    ascent = parse_scoped(world, parse_ascent)
    eva = parse_scoped(world, parse_eva)
    water = parse_scoped(world, parse_water)
    waterpart = parse_scoped(world, parse_waterpart)
    flash = parse_scoped(world, parse_flash)
    damage = parse_scoped(world, parse_damage)
    lost = parse_scoped(world, parse_lost)
    # Fed the WHOLE run, not the post-load world: a quicksave/quickload case's bed row is
    # printed at boot, before the load line that cuts world (1073-f), and the save it loads
    # stands on that same pad.
    bedpad = parse_scoped(out, parse_bedpad)
    skydim = parse_scoped(out, parse_skydim)
    sun = parse_scoped(out, parse_sun)
    gline = parse_scoped(out, parse_gline)
    leglog = parse_scoped(world, parse_leglog)
    grndlog = parse_scoped(world, parse_grndlog)
    proplog = parse_scoped(world, parse_proplog)
    forcelog = parse_scoped(world, parse_forcelog)
    forcelogrow = parse_scoped(world, parse_forcelogrow)
    forcelogsilent = parse_scoped(world, parse_forcesilent)
    fuel = parse_scoped(world, parse_fuel)
    drainlog = parse_scoped(world, parse_drainlog)
    power = parse_scoped(world, parse_power)
    dv = parse_scoped(world, parse_dv)
    mass = parse_scoped(world, parse_mass)
    fleet = parse_scoped(world, parse_fleet)
    maprail = parse_scoped(world, parse_maprail)
    gear = parse_scoped(world, parse_gear)
    spin = parse_scoped(world, parse_spin)
    drag = parse_scoped(world, parse_drag)
    ctrl = parse_ctrl(world)
    surface = parse_surface(world)
    uilist = parse_uilist(world)
    shake = parse_scoped(world, parse_shake)
    cam = parse_scoped(world, parse_cam)
    terrain = parse_scoped(world, parse_terrain)
    terrainauth = parse_scoped(out, parse_terrainauth)
    groundseed = parse_scoped(world, parse_groundseed)
    ground = parse_scoped(world, parse_ground)
    groundhold = parse_scoped(world, parse_groundhold)
    tmesh = parse_scoped(world, parse_tmesh)
    tmeshpose = parse_scoped(world, parse_tmeshpose)
    surf = parse_scoped(world, parse_surf)
    orbinfo = parse_scoped(world, parse_orbinfo)
    dockwin = parse_scoped(world, parse_dockwin)
    hsi = parse_scoped(world, parse_hsi)
    gatehud = parse_scoped(world, parse_gatehud)
    scene = parse_scene(out)
    mapb = parse_scoped(world, parse_mapb)
    mapbldg = parse_scoped(world, parse_mapbldg)
    relvel = parse_scoped(world, parse_relvel)
    tgtmark = parse_scoped(world, parse_tgtmark)
    plane = parse_scoped(world, parse_plane)
    slew = parse_scoped(world, parse_slew)
    slewrefuse = parse_scoped(world, parse_slewrefuse)
    shipswitch = parse_shipswitch(world)
    uiclick, uitype, uiscroll = parse_ui_actions(out)
    uifocus = parse_ui_focus(out)
    perf = parse_perf(out)
    toast = parse_toast(out)
    simreport = parse_sim_report(out)
    # The recorder's trace is a FILE, not stdout (#662), and a CHECK cannot open files
    # (empty __builtins__, below) -- so the harness reads the traces this run wrote into
    # its scratch data dir. One run writes one trace, so the glob is enough.
    rec = []
    for trace in sorted(glob.glob(os.path.join(data_dir, "flights", "*.log"))):
        rec.extend(parse_rec_file(trace))
    # --aero-sweep's polar is a FILE as well (#1366), read the same way. A FILE line can
    # only ask whether a substring is in it, and a polar is worth arithmetic, not substrings.
    asweep = []
    for polar in sorted(glob.glob(os.path.join(data_dir, "sweeps", "*.csv"))):
        asweep.extend(parse_sweep_csv(polar))
    # #653: the CHECK namespace's all/any count the times they saw no rows.
    vacuous = []
    rec_all, rec_any = recording_aggregates(vacuous)
    # #1643: and which of those empties came from a time window, which reddens.
    empty_win = []
    tw_all, tw_any = window_aggregates(empty_win)
    ns = {
        "out": out, "orbit": orbit, "dbg": dbg, "bldg": bldg, "xfer": xfer,
        "pad": padshadow,
        "look": lookhist,
        "porkchop": porkchop, "surfmap": surfmap, "surfmark": surfmark, "surfv": surfv, "solar": solar, "att": att, "ascent": ascent, "eva": eva, "bedpad": bedpad, "skydim": skydim, "sun": sun, "gline": gline, "leglog": leglog, "grndlog": grndlog,
        "fuel": fuel, "drainlog": drainlog, "power": power, "dv": dv, "mass": mass,
        "proplog": proplog,
        "water": water, "waterpart": waterpart, "flash": flash, "damage": damage, "lost": lost,
        "fleet": fleet,
        "maprail": maprail,
        "gear": gear,
        "spin": spin,
        "drag": drag, "shake": shake,
        "forcelog": forcelog,
        "forcelogrow": forcelogrow,
        "forcelogsilent": forcelogsilent,
        "rec": rec,
        "asweep": asweep,
        "ctrl": ctrl,
        "surface": surface,
        "uilist": uilist,
        "cam": cam,
        "terrain": terrain, "terrainauth": terrainauth,
        "groundseed": groundseed, "ground": ground,
        "groundhold": groundhold,
        "tmesh": tmesh, "tmeshpose": tmeshpose,
        "surf": surf, "orbinfo": orbinfo, "dockwin": dockwin, "hsi": hsi,
        "gatehud": gatehud,
        "mapb": mapb, "mapbldg": mapbldg,
        "plane": plane, "slew": slew, "slewrefuse": slewrefuse,
        "relvel": relvel, "tgtmark": tgtmark,
        # The handoffs themselves: [{"verb": switch/removed/unchanged/none, "name": ...}].
        "shipswitch": shipswitch,
        # Every scripted UI action the game admitted to, whole-run like toast/scene.
        "uiclick": uiclick, "uitype": uitype, "uiscroll": uiscroll,
        "uifocus": uifocus,
        "perf": perf,
        "scene": scene,
        "toast": toast,
        # None unless the run printed its --timeout accounting (#402).
        "simreport": simreport,
        # RUNS (#1326): spawns asked for, lines of run 2..N compared against run 1, and how
        # many of those differed. Both counts are needed because the comparison is the
        # harness's verdict rather than a CHECK: a comparison that silently compared nothing
        # would be a green pin nobody can see, and `run_diffs` lets a case make the
        # disagreement its own assertion (a KNOWN-RED witness needs a CHECK verdict).
        "runs": case["runs"],
        "run_lines": compared,
        "run_diffs": diff_lines,
        "first": first, "last": last, "any": rec_any, "all": rec_all,
        "__tw_all": tw_all, "__tw_any": tw_any,
        **CHECK_BUILTINS,
    }
    # 3b) A row list that came back EMPTY while the game clearly printed its tag is a
    # disagreement between this file's regex and the game's printer, not a world with no rows.
    # Every CHECK below walks such a list, so `all(...)` on it passes; the failure mode is a
    # green case that asserts nothing. Only a case that names the list is held to it -- a run
    # prints tags it was never asked about -- except for an all-or-nothing tag, which is held
    # to unnamed (row_list_watched, #1525). The loop's second half is the same disagreement
    # when only SOME rows vanish; see #408 below.
    for name, rx, fed in ROW_PARSERS:
        tag = line_tag(rx)
        if tag is None:
            continue
        if not row_list_watched(name, tag, case["check"]):
            continue
        printed = [ln for ln in (out if fed == "out" else world).splitlines()
                   if ln.startswith(tag) and not NOTE_WORDS.search(ln)]
        if not ns[name]:
            # A tag can have several parsers for several shapes ([slew] four, [force] three),
            # and this one reading none of them is only a disagreement when NO sibling reads
            # them either -- otherwise the world printed refusals (#1474), which is not a bug.
            sibs = tag_sibling_patterns(rx, tag)
            if printed and any(p.match(ln) for ln in printed for p in sibs):
                continue
            if printed:
                if named_in_checks(name, case["check"]):
                    diag.append("%s: %s printed %d line(s) and the %s parser read 0 -- this "
                                "file's regex and the game's printer disagree, so every "
                                "CHECK on %s is walking an empty list"
                                % (name, tag, len(printed), name, name))
                else:
                    diag.append("%s: %s printed %d line(s) and the %s parser read 0 -- no "
                                "CHECK names the list, but %s is read all-or-nothing, so a "
                                "printer this regex cannot read is named anyway (#1525)"
                                % (name, tag, len(printed), name, tag))
            continue
        # The list came back non-empty, so the guard above is silent -- but rows can still be
        # missing, and the shape that hides best is a number that blew up: the game prints
        # "inf"/"-nan", this file's number fields stop at those letters, and the row is
        # dropped rather than reported (#408).
        blown = dropped_nonfinite_rows(rx, printed)
        for ln in blown[:2]:
            diag.append("%s: the %s parser read %d of the %d %s lines the game printed -- "
                        "the one below carries inf/nan, which this file's number fields do "
                        "not match, so the row is gone and no CHECK ever sees the blow-up: "
                        "%s" % (name, name, len(ns[name]), len(printed), tag, ln))
        if len(blown) > 2:
            diag.append("%s: ... %d more %s line(s) dropped for inf/nan (%d of %d printed)"
                        % (name, len(blown) - 2, tag, len(blown), len(printed)))
        # The same disagreement when it does not spell inf or nan. Only asked of parsers
        # that refuse a row rather than parsing it with a hole in it (#1387).
        diag.extend(strict_refusal_diag(name, tag, rx, printed, len(ns[name]), blown))
        # A refusal the tail guard caused, for every guarded parser at once (#1449) -- the
        # strict set above stays for parsers that read every row of their tag by choice.
        diag.extend(guarded_unread_diag(name, tag, rx, printed, len(ns[name]), blown))
    # 3d) #860: the UI actions the case scheduled versus the ones the game admitted to. A
    # click that never happened was invisible; only cases carrying `FORBID FAILED` turned
    # a missed click red, and then for the wrong reason (the substring, not the story).
    missed, refused = ui_action_gaps(ui_actions(case["args"]),
                                     uiclick + uitype + uiscroll + uifocus,
                                     case["expect"])
    for flag, tag, path in missed:
        diag.append("%s: the case asked for %s ...,%r and the game never reported it -- "
                    "no [%s] line for that path, so whatever the CHECKs weigh, this run "
                    "never ran that action (a schedule runs on wall time while the UI "
                    "advances on sim time) (#860)" % (tag, flag, path, tag))
    for r in refused[:3]:
        diag.append("%s: the game refused a scripted UI action the case did not ask for "
                    "-- pin it with an EXPECT if the refusal is the point: %s"
                    % (r["tag"], r["line"]))
    if len(refused) > 3:
        diag.append("%s: ... %d more refused UI actions (%d in total)"
                    % ("ui", len(refused) - 3, len(refused)))
    # `ns` must be globals: free vars in a CHECK generator/comprehension
    # resolve against globals, not locals. Empty __builtins__ blocks open/exec.
    check_globals = dict(ns)
    check_globals["__builtins__"] = {}
    for expr in case["check"]:
        del vacuous[:]
        del empty_win[:]
        line = check_verdict(expr, check_globals, empty_win)
        if line is not None:
            diag.append(line)
        # A vacuous aggregate is not a failure -- an empty filter may be exactly what the
        # case means -- but a green case that asserts nothing is worth seeing (#653).
        for what in vacuous:
            diag.append(vacuous_note(what, expr))

    # 4) FILE / NOFILE: what the game wrote under its scratch --data-dir. stdout cannot show
    # a torn file, an orphan the sweep missed, or a saved field nobody prints (#271, #268).
    # A path may glob; FILE needs at least one match, and each substring is checked against
    # the matched contents JOINED -- so "saves/*/slot*/ships/*.json" asks "is it in some
    # ship file", which is what a slug-keyed save makes a name lookup become.
    for pattern, subs in case.get("files", []):
        hits = sorted(glob.glob(os.path.join(data_dir, pattern)))
        if not hits:
            diag.append("FILE missing: %s" % pattern)
            continue
        blob = ""
        for hp in hits:
            try:
                with open(hp, errors="replace") as fh:
                    # Joined WITH a separator: without one, a substring could straddle the
                    # end of one file and the start of the next and pass on neither's text.
                    blob += fh.read() + "\n"
            except OSError as e:
                diag.append("FILE unreadable: %s (%s)" % (hp, e))
        for s in subs:
            if s not in blob:
                diag.append("FILE %s lacks %r" % (pattern, s))
    for pattern in case.get("nofiles", []):
        hits = sorted(glob.glob(os.path.join(data_dir, pattern)))
        if hits:
            diag.append("NOFILE found: %s (%s)"
                        % (pattern, ", ".join(os.path.relpath(h, data_dir)
                                              for h in hits[:4])))

    passed = notes_only(diag)
    # A KNOWN-RED case asserts by failing, so its verdict flips here and nowhere
    # else (#1330); the reporting below only ever reads the flipped verdict.
    if case["known_red"]:
        passed, diag = known_red_verdict(case["known_red"], diag,
                                         len(case["check"]))
    return passed, diag, out, duration


def select_cases(case_files, selectors):
    """Filter to cases whose NAME, filename or subject path contains any
    selector (case-insensitive). A path selector like `save/` or
    `save/270` scopes a run to one group.

    Also returns the selectors that matched NO case (#1061). A selector is an
    intent: `run.py A B C` asks for three runs, and an OR filter that simply
    ignores the dead one reports the number that RAN -- `4/4 passed`, exit 0 --
    rather than the number that was ASKED. main() refuses the run on a non-empty
    list here, the same way it already refuses when nothing at all matches."""
    if not selectors:
        return case_files, []
    sel = [s.lower() for s in selectors]
    hit = [False] * len(sel)
    out = []
    for path in case_files:
        base = os.path.splitext(os.path.basename(path))[0].lower()
        rel = os.path.splitext(os.path.relpath(path, CASES_DIR))[0].lower()
        try:
            name = parse_cases(path)["name"].lower()
        except ValueError as e:
            # Like case_kind(): a case that does not parse must not vanish from a name
            # selection as if it never existed.
            warn("warning: %s" % e)
            name = ""
        matched = [s in name or s in base or s in rel for s in sel]
        hit = [h or m for h, m in zip(hit, matched)]
        if any(matched):
            out.append(path)
    return out, [selectors[i] for i in range(len(sel)) if not hit[i]]


def case_kind(path):
    """The case's KIND, or "" if the file does not parse. A broken case must not
    take down the whole invocation: run_one() turns the same ValueError into one
    per-case FAIL, so filtering on a raw parse_cases() here would raise out of
    main() and every other selected case would never run. Name the file anyway:
    a silent "" drops it from a --kind selection as if it never existed."""
    try:
        return parse_cases(path)["kind"]
    except ValueError as e:
        warn("warning: %s" % e)
        return ""


def available_names(case_files):
    names = []
    for path in case_files:
        try:
            names.append(parse_cases(path)["name"])
        except ValueError:
            names.append(os.path.basename(path))
    return names


def print_no_match(asked, all_files):
    """One shape for "you asked for cases that are not here", whichever filter
    went unmatched."""
    print("no case matches %s" % " ".join(asked))
    names = available_names(all_files)
    print("available: %s" % ", ".join(names[:40]))
    if len(names) > 40:
        print("... %d more; e2e/INDEX.md lists every case with its claim."
              % (len(names) - 40))


def run_one(path):
    """Parse and run one case. Never raises.
    Returns (filebase, name, passed, diag, out, duration_s, known_red).

    The last field is "" for a case that could not parse or could not run even
    if the file carries KNOWN-RED: a run that never happened has no designed
    red, and reporting one would hide the failure (#1330)."""
    filebase = os.path.splitext(os.path.basename(path))[0]
    try:
        case = parse_cases(path)
    except ValueError as e:
        return filebase, filebase, False, \
            [RUNNER_ERROR + "bad case file: %s" % e], "", 0.0, ""
    try:
        passed, diag, out, duration = run_case(case)
    except Exception as e:
        # A run that never happened has no verdict, and the diag line is all the
        # summary keeps -- name the frame that raised or a harness bug reads as a
        # game regression across a whole sweep (#1539).
        tb = sys.exc_info()[2]
        while(tb.tb_next):
            tb = tb.tb_next
        where = " at %s:%d" % (tb.tb_frame.f_code.co_filename, tb.tb_lineno)
        if(isinstance(e, OSError) and getattr(e, "filename", None)):
            where += " on %s" % e.filename
        return filebase, case["name"], False, \
            [RUNNER_ERROR + "%r%s" % (e, where)], "", 0.0, ""
    return filebase, case["name"], passed, diag, out, duration, case["known_red"]


def git_state():
    """(short commit, dirty flag) best-effort; dirty is None if git is unavailable."""
    def git(*args):
        p = subprocess.run(["git", *args], cwd=REPO_ROOT, capture_output=True,
                           text=True, timeout=10)
        return p.stdout if p.returncode == 0 else ""
    try:
        commit = git("rev-parse", "--short", "HEAD").strip() or "none"
        dirty = bool(git("status", "--porcelain").strip())
        return commit, dirty
    except (OSError, subprocess.SubprocessError):
        return "none", None


def world_fixture_drift():
    """How far behind res/systems the frozen e2e world (#1542) has fallen, as one
    count. The freeze is the design; the silence about it was the bug (#1625)."""
    try:
        p = subprocess.run([sys.executable,
                            os.path.join(REPO_ROOT, "utils", "fixture_drift.py")],
                           cwd=REPO_ROOT, capture_output=True, text=True, timeout=60)
    except (OSError, subprocess.SubprocessError) as e:
        return None, "drift check could not run: %s" % e
    count = next((l.split(";")[0].strip() for l in p.stdout.splitlines()
                  if "disagreeing path" in l), None)
    notes = [l for l in p.stdout.splitlines() if l.startswith("PROBLEM")]
    if count is None and not notes:
        # No report at all -- the util broke or the fixture directory is gone, and
        # the second means every case is about to fly the live world quietly.
        notes.append("no drift report (rc %d) %s"
                     % (p.returncode, " ".join((p.stderr or "").split())[:200]))
    return count, ("; ".join(notes) if notes else None)


def new_run_dir():
    """tmp/e2e/runs/<UTCstamp>/ (suffixed on collision). mkdir is atomic."""
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    base = os.path.join(REPO_ROOT, "tmp", "e2e", "runs")
    os.makedirs(base, exist_ok=True)
    n = 1
    while True:
        path = os.path.join(base, stamp if n == 1 else "%s-%d" % (stamp, n))
        try:
            os.mkdir(path)
            return path
        except FileExistsError:
            n += 1


def warn(msg):
    """Diagnostic line. stderr, so it cannot land inside a parsed run summary."""
    print(msg, file=sys.stderr, flush=True)


def index_row_lines(text):
    """INDEX.md body rows keyed by case path (#1386). A case can appear twice -- the
    known-red table and its subject table -- so the value is the list of its lines.
    The `.txt` test keeps the kind/meaning legend (whose rows also start "| `") out of
    the map: when its counts move, the drift is a total, not a case.
    Pure, and split from the file read, so --self-test can plant each stale shape."""
    rows = {}
    for line in text.splitlines():
        if not line.startswith("| `"):
            continue
        end = line.find("`", 3)
        if end < 0:
            continue
        path = line[3:end]
        if not path.endswith(".txt"):
            continue
        rows.setdefault(path, []).append(line)
    return rows


def index_staleness(have, want):
    """"stale" in words: what the committed index says that the cases do not, and
    the other way round (#1386). Returns None when they agree."""
    if have == want:
        return None
    a, b = index_row_lines(have), index_row_lines(want)
    added = [p for p in sorted(b) if p not in a]
    gone = [p for p in sorted(a) if p not in b]
    changed = [p for p in sorted(b) if p in a and a[p] != b[p]]
    parts = []
    for what, paths in (("case not indexed", added), ("index row for a case that is gone", gone),
                        ("claim/kind moved", changed)):
        if paths:
            parts.append("%s: %s%s" % (what, ", ".join(paths[:4]),
                                       "" if len(paths) <= 4 else " (+%d more)" % (len(paths) - 4)))
    # A row-for-row match with a different text means the counts or a heading moved.
    detail = "; ".join(parts) if parts else "totals or headings moved"
    return "e2e/INDEX.md is stale; run: python3 e2e/index.py -- %s" % detail


def index_staleness_note():
    """#1386: `make e2e`, `make e2e-all` and `make test` all run `index.py --check`,
    but the habit in QWEN.md is the bare `python3 e2e/run.py '<name>'`, which runs
    none of them. So a new case looks fine locally and reddens the push hours later,
    several steps from the thing that caused it (that is exactly what happened to
    5bb9a071: run 72's `no-compiler gates` job died on the stale index). The runner
    already knows both sides, so it says so -- as a note, not a verdict: which cases
    deserve a run stays the caller's business, and CI keeps the hard gate."""
    try:
        import index as e2e_index    # lazy: index.py imports run, so top level is circular
        want = e2e_index.render(e2e_index.collect())
    except Exception as exc:         # a missing note is never worth breaking a run
        return "note: e2e/INDEX.md not checked (%s: %s)" % (type(exc).__name__, exc)
    try:
        have = open(os.path.join(REPO_ROOT, "e2e", "INDEX.md"), encoding="utf-8").read()
    except OSError:
        have = ""
    stale = index_staleness(have, want)
    return None if stale is None else "note: " + stale


HISTORY_FIELDS = ["datetime_utc", "commit", "dirty", "renderer", "game",
                  "jobs", "cases", "n", "passed", "failed", "run_duration_s",
                  "run_dir"]
# No known-red column: n - passed - failed is the count (#1330), and a 13th
# field would misalign every row written before it -- history.csv is appended to
# across runs, not rewritten.


def print_progress(idx, total, res):
    """One line per case as it finishes. Flush: piped output is block-buffered."""
    _, name, passed, diag, _, dur, known = res
    global PEAK_LOAD
    try:
        PEAK_LOAD = max(PEAK_LOAD, os.getloadavg()[0])
    except (AttributeError, OSError):
        pass
    sample_foreign_cpu()
    print("[%d/%d] %s %s (%.1fs)" % (idx, total, name,
                                     verdict_word(passed, known,
                                                  runner_error(diag)), dur),
          flush=True)
    for line in diag:
        print("        %s" % line, flush=True)


PEAK_LOAD = 0.0
FOREIGN_PREV = {}
FOREIGN_WALL = 0.0
PEAK_FOREIGN = ("", 0.0)   # busiest process that is not ours, [% of one core]
RERUN_DONE = False         # this sweep already re-ran its reds alone (#1475)


def sample_foreign_cpu():
    """Name the busiest thing on this box that is not the sweep (#1475).

    loadavg alone cannot tell an over-wide --jobs from a neighbour that owns half the
    machine, and the two want opposite responses. CPU is read from /proc as a delta of
    utime+stime between two calls, so the first call only starts the clock. Our own
    games ('osp') and this process are excluded: the question is who ELSE is busy.

    Returns {pid: (comm, pct_of_one_core)} for the window just closed, so a test can
    prove the sampler sees a process instead of trusting the sentence it feeds."""
    global FOREIGN_PREV, FOREIGN_WALL, PEAK_FOREIGN
    if not os.path.isdir("/proc"):
        return {}
    try:
        hz = os.sysconf("SC_CLK_TCK")
    except (ValueError, OSError):
        return {}
    now = time.monotonic()
    cur = {}
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        try:
            with open("/proc/%s/comm" % pid) as fh:
                comm = fh.read().strip()
            if comm == "osp":
                continue
            with open("/proc/%s/stat" % pid) as fh:
                # comm may hold spaces and ')', so the numeric fields start after the last.
                fields = fh.read().rsplit(")", 1)[1].split()
            cur[pid] = (int(fields[11]) + int(fields[12]), comm)
        except (OSError, IndexError, ValueError):
            continue
    span = now - FOREIGN_WALL
    pcts = {}
    if span > 0.5:
        for pid, (ticks, comm) in cur.items():
            prev = FOREIGN_PREV.get(pid)
            if prev is None or prev[0] > ticks:
                continue
            pct = 100.0 * (ticks - prev[0]) / (hz * span)
            pcts[pid] = (comm, pct)
            if pct > PEAK_FOREIGN[1]:
                PEAK_FOREIGN = (comm, pct)
    FOREIGN_PREV = cur
    FOREIGN_WALL = now
    return pcts


def usable_cores():
    """What this process may actually run on. Under taskset or a cgroup os.cpu_count()
    is a lie, and a note about oversubscription is worthless with the wrong ceiling."""
    try:
        return len(os.sched_getaffinity(0))
    except (AttributeError, OSError):
        return os.cpu_count() or 1


def load_note(jobs, failed):
    """Say what a batch of reds has in common (#1475), or None when nothing evidences it.

    Careful with the arithmetic: loadavg counts runnable THREADS and one osp runs 19 of
    them, so 6 workers can put 26 on a 16-core box without any outside help, and a game
    at 12.1 s of sim in 12.0 s of wall is not starved. So this note claims a mechanism it
    can see (the box was loaded) and gives the one action that sorts the two kinds of red
    (re-run serially); it does not promise the reds were caused by the load.

    A foreign process above a core is named as a suspect, nothing more."""
    cores = usable_cores()
    if PEAK_LOAD <= cores and jobs <= cores:
        return None
    who = ""
    if PEAK_FOREIGN[1] >= 100.0:
        # "peak sample", not "was using": PEAK_FOREIGN is the largest of a handful of
        # windows, and a process can spike for one of them and idle through the rest.
        who = (" (peak sample outside e2e: %s at ~%.0f%% of a core)"
               % PEAK_FOREIGN)
    advice = ("wall-clock-scheduled cases can redden on a loaded box for reasons the tree "
              "does not have, so re-run a name at --jobs 1 before chasing it (#1475)")
    if RERUN_DONE:
        advice = ("wall-clock-scheduled cases can redden on a loaded box for reasons the tree "
                  "does not have; every red has already been re-run alone, below (#1475)")
    return ("%d failure(s) with %d worker(s) on %d core(s), load avg peaked at %.1f%s: %s"
            % (failed, jobs, cores, PEAK_LOAD, who, advice))


SERIAL_RERUN_CAP = 12


def should_rerun_reds(jobs, peak_load, failed):
    """Whether a parallel sweep re-runs its reds alone (#1475). Not gated on load: the
    re-run is an experiment rather than a claim, and its only cost is the cap below. The
    load figure drives the note's WORDING, which is where a claim actually lives."""
    return failed > 0 and jobs > 1


def rerun_reds_serially(results, case_files, cap=SERIAL_RERUN_CAP):
    """Run each red alone and report which ones the tree actually has (#1475). Reports only:
    green alone is a case measuring its machine (#1483), not a pass. Capped so a broken tree
    does not pay for a second serial sweep. A case the runner dropped joins the same queue:
    alone is the only place a harness bug like #1539 has ever shown, and a re-run that drops
    again costs nothing, so it does not eat the cap that a real red would pay."""
    paths = {}
    for p in case_files:
        paths.setdefault(os.path.splitext(os.path.basename(p))[0], p)
    green, red, unchecked, broken = [], [], [], []
    paid = 0
    for r in results:
        state = verdict_state(r[2], r[6], runner_error(r[3]))
        if state not in ("fail", "runner-error"):
            continue
        path = paths.get(r[0])
        if path is None or paid >= cap:
            unchecked.append(r[1])
            continue
        again = run_one(path)
        # The cap is about game boots, so pay in wall time: a re-run that raised before the
        # game started is free, one that ran and only THEN raised is not (#1539).
        if again[5] > 0.0:
            paid += 1
        if runner_error(again[3]):
            broken.append(r[1])
        elif verdict_state(again[2], again[6]) != "fail":
            green.append(r[1])
        else:
            red.append(r[1])
    return green, red, unchecked, broken


def rerun_note(green, red, unchecked, broken=None, cap=SERIAL_RERUN_CAP):
    """Which reds survive being run alone, and which the cap left unexamined -- an unchecked
    red must not read as a passing one (#1475). `broken` names the cases that still could not
    run: that one is the harness's, and it now has a traceback to point at (#1539)."""
    if not (green or red or unchecked or broken):
        return None
    out = ["#1475: reds re-run at --jobs 1 -- %d green, %d still red%s"
           % (len(green), len(red), ", %d never ran twice" % len(broken) if broken else "")]
    if green:
        out.append("  green alone (box-shaped; the case still presses on wall clock, #1483): "
                   + ", ".join(green))
    if red:
        out.append("  red alone (tree-shaped; chase these): " + ", ".join(red))
    if broken:
        out.append("  runner error alone too (harness-shaped; the diag names the frame): "
                   + ", ".join(broken))
    if unchecked:
        out.append("  NOT re-checked, over the %d cap: " % cap
                   + ", ".join(unchecked))
    return "\n".join(out)


def record_alone_split(run_dir, rerun):
    """Write the re-run split back into the sweep's own artifacts. The re-runs happen AFTER
    the artifacts are first persisted (the box is quietest right after the sweep, and a long
    re-run must not delay the log the console is already pointing at), so the split is written
    back rather than the order changed. history.csv keeps its 12 fields (#1330): a red that
    only this box has is per-run knowledge, not a column every older row must grow."""
    note = rerun_note(*rerun)
    if note is None:
        return
    js = os.path.join(run_dir, "summary.json")
    try:
        with open(js, encoding="utf-8") as f:
            summary = json.load(f)
    except (OSError, ValueError):
        return          # the artifacts already failed to save; nothing to amend
    summary["alone"] = {"green": rerun[0], "red": rerun[1], "unchecked": rerun[2],
                        "broken": rerun[3]}
    try:
        with open(js, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)
            f.write("\n")
        with open(os.path.join(run_dir, "summary.txt"), "a", encoding="utf-8") as f:
            f.write("\n" + note + "\n")
    except OSError:
        pass


def format_summary(results, jobs=None):
    """Human pass/fail table (console + summary.txt)."""
    if not results:
        return "0/0 passed"
    width = max(len(r[1]) for r in results)
    vwidth = max(len(verdict_word(r[2], r[6], runner_error(r[3]))) for r in results)
    lines = []
    for filebase, name, passed, diag, out, dur, known in results:
        lines.append("%-*s  %6.1fs  %*s" % (width, name, dur, vwidth,
                                            verdict_word(passed, known,
                                                         runner_error(diag))))
        for line in diag:
            lines.append("        %s" % line)
    green, designed, failed, broken = verdict_counts(results)
    lines.append("-" * (width + 14 + max(0, vwidth - 6)))
    # Four buckets, so a witness never shares a word with a regression, a case the runner
    # dropped never counts as one either, and none of them disappears from the count
    # (#1330, #1539).
    lines.append("%d/%d passed%s%s"
                 % (green, len(results),
                    ", %d known-red" % designed if designed else "",
                    ", %d runner error%s" % (broken, "s" if broken > 1 else "")
                    if broken else ""))
    if failed and jobs and jobs > 1:
        # Only when the box was actually pushed past its ceiling (#1475): a note telling
        # the reader to distrust the red has to bring evidence, or it is noise on 2 workers.
        note = load_note(jobs, failed)
        if note:
            lines.append(note)
    return "\n".join(lines)


def write_run_artifacts(results, meta):
    """Persist per-case .log + summary.json/txt in a fresh run dir, and append
    one history.csv row. Returns (run_dir, history_path)."""
    run_dir = new_run_dir()
    total = len(results)
    green, designed, fails, broken = verdict_counts(results)
    cases = []
    for filebase, name, passed, diag, out, dur, known in results:
        with open(os.path.join(run_dir, filebase + ".log"), "w",
                  encoding="utf-8") as f:
            f.write(out)
        entry = {
            "file": filebase + ".txt",
            "name": name,
            "verdict": verdict_state(passed, known, runner_error(diag)),
            "passed": passed,
            "duration_s": round(dur, 3),
            "diag": diag,
        }
        if known:
            # `passed` here is already the flipped verdict, so summary.json also spells the
            # state out: "passed: true" beside a witness is how a red gets misread (#1330).
            entry["known_red"] = known
        cases.append(entry)

    summary = {
        "started": meta["started"].strftime("%Y-%m-%dT%H:%M:%SZ"),
        "finished": meta["finished"].strftime("%Y-%m-%dT%H:%M:%SZ"),
        "duration_s": round((meta["finished"] - meta["started"]).total_seconds(), 3),
        "commit": meta["commit"],
        "dirty": meta["dirty"],
        "renderer": meta["renderer"],
        "game": meta["game"],
        "jobs": meta["jobs"],
        "selectors": meta["selectors"],
        "passed": green,
        "failed": fails,
        "red_as_designed": designed,
        "runner_errors": broken,
        "cases": cases,
    }
    with open(os.path.join(run_dir, "summary.json"), "w",
              encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
        f.write("\n")

    header = "\n".join([
        "e2e run   %s" % summary["started"],
        "commit    %s%s" % (summary["commit"], " (dirty)" if summary["dirty"] else ""),
        "renderer  %s" % summary["renderer"],
        "game      %s" % summary["game"],
        "jobs      %d" % summary["jobs"],
        "cases     %s" % ("all" if not summary["selectors"]
                         else ";".join(summary["selectors"])),
        "",
    ])
    with open(os.path.join(run_dir, "summary.txt"), "w",
              encoding="utf-8") as f:
        f.write(header + format_summary(results, jobs=meta["jobs"]) + "\n")

    history_path = os.path.join(REPO_ROOT, "tmp", "e2e", "history.csv")
    # O_EXCL: exactly one concurrent runner creates the header.
    fresh = False
    try:
        fd = os.open(history_path, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
        os.close(fd)
        fresh = True
    except FileExistsError:
        if os.path.getsize(history_path) == 0:
            fresh = True
    with open(history_path, "w" if fresh else "a",
              newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if fresh:
            w.writerow(HISTORY_FIELDS)
        w.writerow([
            summary["started"],
            summary["commit"],
            "" if summary["dirty"] is None else ("yes" if summary["dirty"] else "no"),
            summary["renderer"],
            summary["game"],
            summary["jobs"],
            "all" if not summary["selectors"] else ";".join(summary["selectors"]),
            total,
            green,
            # A case the runner dropped is not a game red, but it is a failed run: folded
            # in here so the 12-field invariant below keeps meaning n-passed-failed.
            fails + broken,
            "%.1f" % summary["duration_s"],
            os.path.relpath(run_dir, REPO_ROOT),
        ])
    return run_dir, history_path


def self_test():
    """The runner's own pins, run by `make test` (test-gen). No e2e case can
    pin these: a case file asserts about the GAME, not about run.py. Uses the
    real parser on a temp file rather than a copy of its rules."""
    import tempfile

    base = ["NAME selftest", "CLAIM pins the runner's own assertion rules",
            "KIND harness", "ARGS --timeout 1"]

    def parse_with(check_lines):
        # The real parser, so a CHECK text here that LOOKS like a fixture path
        # (an `e2e/...` or `res/...` token) is fixture-checked like any case's.
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "1-selftest.txt")
            with open(p, "w", encoding="utf-8") as f:
                f.write("\n".join(base + check_lines) + "\n")
            return parse_cases(p)

    fails = []
    # The #650 trap and its siblings: a trailing comma makes a tuple, and a
    # bare container is truthy whatever it holds, so the case passes without
    # testing anything.
    traps = ['CHECK 1 == 2, "and the note says why"',
             'CHECK (1 == 2), "parenthesised the same way"',
             'CHECK [1 == 2, 3 == 4]',
             'CHECK {1 == 2}',
             'CHECK (1 == 2, 3 == 4) and "a note"',
             'CHECK (lambda e: e == 2)',
             'CHECK (lambda e: e == 2) and "a note"']
    for bad in traps:
        try:
            parse_with([bad])
            fails.append("accepted a dead-shape CHECK: %s" % bad)
        except ValueError as e:
            if "ALWAYS true" not in str(e):
                fails.append("dead-shape CHECK refused wrongly: %s" % e)
    try:
        parse_with(["CHECK 1 == ="])
        fails.append("accepted a CHECK that does not parse")
    except ValueError as e:
        if "does not parse" not in str(e):
            fails.append("bad CHECK refused for the wrong reason: %s" % e)
    # The shipped idioms must stay parseable: re.search() answers with a Match, not a bool,
    # so "a CHECK must evaluate to a bool" would have failed 58 existing cases. A bare
    # `{...}`/`[...]` comprehension stays legal too -- it means "some rows matched".
    try:
        parse_with(['CHECK re.search("x", out)',
                    "CHECK (band := [1, 2]) and len(band) >= 2",
                    'CHECK all(r["t"] > 0 for r in power)',
                    'CHECK {r["t"] for r in power if r["t"] > 0}'])
    except ValueError as e:
        fails.append("refused a legitimate CHECK: %s" % e)

    ns = {"re": re, "len": len, "all": all, "__builtins__": {}}
    for expr, want in (("1 == 1", None),
                       ("1 == 2", "CHECK failed"),
                       ("1/0", "CHECK raised"),
                       ('re.search("x", "bxb")', None),
                       ('re.search("q", "bab")', "CHECK failed"),
                       ("(1, 2)", "tuple"),
                       ("(1,)", "tuple"),
                       ("()", "CHECK failed"),
                       ("[1, 2]", None),
                       ("[]", "CHECK failed"),
                       ("lambda e: e == 2", "callable")):
        got = check_verdict(expr, dict(ns))
        if want is None and got is not None:
            fails.append("CHECK %r reported %r" % (expr, got))
        if want is not None and (got is None or want not in got):
            fails.append("CHECK %r reported %r, wanted %r" % (expr, got, want))

    # #653: an aggregate over a filter that kept nothing. `all([])` is True, so a renamed log
    # column silently deletes the assertion. Both halves need pinning: the recording, and
    # that a note is not a failure.
    vac = []
    rec_all, rec_any = recording_aggregates(vac)
    ns_rec = {"all": rec_all, "any": rec_any, "rows": [], "__builtins__": {}}
    if check_verdict('all(r > 0 for r in rows if r > 5)', dict(ns_rec)) is not None:
        fails.append("a vacuous all() CHECK reported a failure line")
    if vac != ["all()"]:
        fails.append("a vacuous all() recorded %r, wanted ['all()']" % (vac,))
    del vac[:]
    if check_verdict('any(r > 0 for r in rows)', dict(ns_rec)) is None:
        fails.append("a vacuous any() CHECK passed")
    if vac != ["any()"]:
        fails.append("a vacuous any() recorded %r, wanted ['any()']" % (vac,))
    note = vacuous_note("all()", 'all(r > 0 for r in rows)')
    if not note.startswith(NOTE_PREFIX):
        fails.append("the vacuous note is not marked, so it would fail the case")
    if not notes_only([note]):
        fails.append("notes_only() reddened a note-only diag")
    if notes_only([note, "CHECK failed: 1 == 2"]):
        fails.append("notes_only() let a real failure through")
    if notes_only([]) is not True:
        fails.append("notes_only([]) must pass -- a case with nothing to say is green")
    # #1643: an empty TIME window is a different animal. The case's own scripted gesture put
    # rows in that span, so a window that caught none means the CHECK sampled nothing --
    # red, naming the window, for both all() and any().
    win = []
    tw_all, tw_any = window_aggregates(win)
    ns_win = {"all": rec_all, "any": rec_any, "__tw_all": tw_all, "__tw_any": tw_any,
              "cam": [{"t": 1.0, "q": 7}, {"t": 5.0, "q": 7}], "__builtins__": {}}
    got = check_verdict('all(r["q"] == 0 for r in cam if 2.0 < r["t"] < 3.0)',
                        dict(ns_win), win)
    if got is None or "no row landed" not in got or "r['t']" not in got:
        fails.append("an empty time window did not redden with its window named: %r" % got)
    del win[:]
    if check_verdict('all(r["q"] == 7 for r in cam if 0.5 < r["t"] < 1.5)',
                     dict(ns_win), win) is not None:
        fails.append("a time window that caught a row reddened")
    del win[:]
    got = check_verdict('any(r["q"] == 7 for r in cam if 2.0 < r["t"] < 3.0)',
                        dict(ns_win), win)
    if got is None or "no row landed" not in got:
        fails.append("an empty time-window any() reported %r, wanted the window line" % got)
    del win[:]
    if check_verdict('all(r["q"] == 0 for r in cam if r["q"] < 0)', dict(ns_win), win) is not None:
        fails.append("a non-window empty filter reddened instead of staying a #653 note")
    if win:
        fails.append("a non-window filter was recorded as a time window: %r" % (win,))
    # The boundary of "is a window": pairing two lists, or qualifying a span with a
    # meaning, leaves the empty selection able to be a fact about the world. Those keep
    # #653's note, and the sink must stay empty so the CHECK cannot get the window line.
    pairns = dict(ns_win, o={"t": 1.0, "q": 3})
    for pairing in ('all(r["q"] == 7 for r in cam if r["t"] == o["t"])',
                    'all(r["q"] == 7 for r in cam if abs(r["t"] - 3.0) < 0.05)',
                    'all(r["q"] == 7 for r in cam if r["t"] > 9.0 and r["q"] < 0)',
                    'all(r["q"] == 7 for r in cam if r["t"] > o["q"])'):
        del win[:]
        got = check_verdict(pairing, dict(pairns), win)
        if win or (got and "no row landed" in got):
            fails.append("a pairing or qualifying filter was treated as a time window: "
                         "%s -> %r / sink %r" % (pairing, got, win))
    # A KNOWN-RED bed must not read a sampling miss as the bug it witnesses (#1330, #1643).
    if known_red_verdict("#1216", [empty_window_fail('CHECK all(...)', ["r['t'] > 5.0"])],
                         3)[0]:
        fails.append("an empty-window line counted as a KNOWN-RED witness")
    # #1330: KNOWN-RED, the keyword for a case that asserts by FAILING. Pinned here rather
    # than in a case because the only witness that would exercise it is a red run, which is
    # the thing the keyword exists to keep out of a battery.
    for bad, why in ((["KNOWN-RED", "CHECK 1 == 1"], "with no issue named"),
                     (["KNOWN-RED 1216", "CHECK 1 == 1"], "without the #"),
                     (["KNOWN-RED #1216 #1217", "CHECK 1 == 1"], "two issues"),
                     (["KNOWN-RED #1216", "KNOWN-RED #1217"], "given twice"),
                     (["KNOWN-RED #1216"], "with no CHECK at all")):
        try:
            parse_with(bad)
            fails.append("accepted KNOWN-RED %s: %r" % (why, bad))
        except ValueError as e:
            if "KNOWN-RED" not in str(e):
                fails.append("KNOWN-RED %s refused for the wrong reason: %s"
                             % (why, e))
    try:
        if parse_with(["KNOWN-RED #1216", "CHECK 1 == 2"])["known_red"] != "#1216":
            fails.append("KNOWN-RED did not reach the parsed case")
    except ValueError as e:
        fails.append("refused a well-formed KNOWN-RED: %s" % e)
    # #1326: RUNS N. Pinned here because the one case that exercises the red path is green
    # by design and cannot show what it would have caught.
    for bad, why in ((["RUNS 1", "CHECK 1 == 1"], "one run, which is the default"),
                     (["RUNS 0", "CHECK 1 == 1"], "no runs"),
                     (["RUNS 5", "CHECK 1 == 1"], "over the cap"),
                     (["RUNS x", "CHECK 1 == 1"], "not a number"),
                     (["RUNS 2", "RUNS 3", "CHECK 1 == 1"], "given twice")):
        try:
            parse_with(bad)
            fails.append("accepted RUNS %s: %r" % (why, bad))
        except ValueError as e:
            if "RUNS" not in str(e):
                fails.append("RUNS %s refused for the wrong reason: %s" % (why, e))
    try:
        if parse_with(["RUNS 2", "CHECK 1 == 1"])["runs"] != 2:
            fails.append("RUNS 2 did not reach the parsed case")
        if parse_with(["CHECK 1 == 1"])["runs"] != 1:
            fails.append("an ordinary case does not default to one run")
    except ValueError as e:
        fails.append("refused a well-formed RUNS: %s" % e)
    # What compare_runs() calls a disagreement. The skipped shapes are the process's own
    # timing -- measured as the ONLY lines that differ between two honest boots of a
    # deterministic rig -- and the world's rows must never be skipped.
    # Re-seeded from a 1570-a boot at #1682: the old pair predated deep_off=/cam_r=.
    real1 = ('[terrain] t=1.0s body="Kerbin" patches=30 deepest=4 max_depth=14 '
             'collider=12 collision=0 deep_off=412 m cam_r=6.012e+06 m camcol=11 inflight=3 '
             'relief_over=0 relief_ratio=0.12\n'
             '[drag] t=1.0s |F|=130.70 N')
    real2 = ('[terrain] t=1.0s body="Kerbin" patches=34 deepest=4 max_depth=14 '
             'collider=12 collision=0 deep_off=412 m cam_r=6.012e+06 m camcol=11 inflight=3 '
             'relief_over=0 relief_ratio=0.12\n'
             '[drag] t=1.0s |F|=130.73 N')
    timing = ("Clouds (Kerbin): 2048x1024 bake_ms=172.6\n"
              "Main loop starting: startup took 0.197 s\n"
              "[perf] t=1.0s frame=17.0 ms\n"
              "Sim: advanced 25.0 s in 5.0 s of wall\n")
    n, diffs = compare_runs(timing + real1, timing.replace("172.6", "999.9")
                            .replace("0.197", "0.301") + real1)
    if n != 2 or diffs:
        fails.append("two runs that agree on the world were reported different: "
                     "%d lines, %r" % (n, diffs))
    n, diffs = compare_runs(real1.splitlines()[0], real2.splitlines()[0])
    if n != 1 or diffs != [(0, real1.splitlines()[0], real2.splitlines()[0])]:
        fails.append("a [terrain] patches= disagreement was not named: %r" % (diffs,))
    n, diffs = compare_runs(real1, real1.splitlines()[0])
    if n != 2 or len(diffs) != 1 or "<run 2 has no line 2>" not in diffs[0][1] + diffs[0][2]:
        fails.append("a run that came back short is not a difference: %r" % (diffs,))
    # #1450: a cost column inside a world row is the machine's day, not the world's. The
    # value is blanked for the comparison and the row stays in it -- two honest runs print
    # different sweep_ms=/sweep= while agreeing on every figure the case asked about.
    surf_a = ('[surfmap] t=308.3s body="AltoFrio" 256x128 map=temperature level=ground '
              'elev_cache=miss relief=[-528 2201 0.00 -14.31] temp_mean4=238.51 '
              'sweep_ms=29.6')
    surf_b = surf_a.replace("sweep_ms=29.6", "sweep_ms=61.2")
    n, diffs = compare_runs(surf_a, surf_b)
    if n != 1 or diffs:
        fails.append("a [surfmap] run pair differing only in sweep_ms was reported "
                     "different: %r" % (diffs,))
    pork_a = ('[porkchop] t=3.1s target="Mun" 40x40 dv_min=1144.16 m/s '
              'tof_min=85576.3 s sweep=74.7 ms')
    n, diffs = compare_runs(pork_a, pork_a.replace("sweep=74.7", "sweep=188.4"))
    if n != 1 or diffs:
        fails.append("a [porkchop] run pair differing only in sweep= was reported "
                     "different: %r" % (diffs,))
    # And the row is not being skipped: a real column on the same line still has to be
    # named, with the numbers the game printed rather than the blanked ones.
    n, diffs = compare_runs(surf_a, surf_a.replace("temp_mean4=238.51", "temp_mean4=240.00"))
    if n != 1 or len(diffs) != 1 or "238.51" not in diffs[0][1] or "240.00" not in diffs[0][2]:
        fails.append("a [surfmap] temp_mean4 disagreement hidden behind the cost blank: "
                     "%r" % (diffs,))
    # An expected red: the case's own failure lines stay visible, marked with the issue, and
    # the diag becomes note-only so notes_only() keeps telling the truth.
    ok, marked = known_red_verdict("#1216", ["EXPECT missing: [x] hull settled",
                                            "CHECK failed: 1 == 2"], 3)
    if ok is not True or not notes_only(marked):
        fails.append("an expected red did not become a note-only diag")
    if not any(ln.startswith(KNOWN_RED_PREFIX) and "(1/3 checks)" in ln
               for ln in marked):
        fails.append("the expected-red tally line is missing: %r" % (marked[:1],))
    if not any("1 == 2" in ln for ln in marked):
        fails.append("the expected-red report hid which CHECK failed")
    # A witness that passes is dead code and reddens the run.
    ok, stale = known_red_verdict("#1216", ["#note a vacuous all()"], 1)
    if ok is not False or notes_only(stale):
        fails.append("a stale witness did not redden the run: %r" % (stale,))
    if not any("STALE" in ln and not ln.startswith(NOTE_PREFIX) for ln in stale):
        fails.append("the stale-witness line is missing: %r" % (stale[-1:],))
    # And the red the keyword does NOT witness: no CHECK verdict among the failures means a
    # crash, a missing EXPECT or a renamed log tag (#408), which is news whoever the case was
    # written for.
    ok, keep = known_red_verdict("#1216", ["EXPECT missing: [x] hull settled"], 2)
    if ok is not False or notes_only(keep):
        fails.append("a red with no CHECK verdict was excused as designed: %r"
                     % (keep,))
    # The columns and the count, so the table, summary.json and the exit code all
    # agree about which bucket a witness sits in.
    def _row(passed, known, diag=()):
        return ("f", "n", passed, list(diag), "", 0.0, known)
    if verdict_state(True, "#1216") != "known-red":
        fails.append("an expected red is not its own state")
    if verdict_state(False, "#1216") != "known-red-stale":
        fails.append("a stale witness is not its own state")
    if verdict_word(True, "#1216") != "KNOWN-RED #1216":
        fails.append("an expected red does not print in its own column")
    if verdict_word(False, "#1216") != "KNOWN-RED STALE":
        fails.append("a stale witness does not print as stale")
    if verdict_word(True, "") != "PASS" or verdict_word(False, "") != "FAIL":
        fails.append("KNOWN-RED changed what an ordinary case prints")
    if verdict_counts([_row(True, ""), _row(False, ""), _row(True, "#1216"),
                       _row(False, "#1216")]) != (1, 1, 2, 0):
        fails.append("verdict_counts() miscounted the buckets")
    # #1539: one sweep reported 28 game reds that were the runner raising. A case it could
    # not grade gets its own bucket, so "54 failed" means the game said no 54 times.
    dropped = _row(False, "", [RUNNER_ERROR + "PermissionError(13, 'nope') at x:1"])
    if verdict_state(False, "", runner_error(dropped[3])) != "runner-error":
        fails.append("a case the runner dropped counts as a game red")
    if verdict_word(False, "", True) != "RUNNER ERROR":
        fails.append("a dropped case shares the FAIL column")
    if verdict_counts([dropped, _row(True, ""), _row(False, ""),
                       _row(True, "#1216")]) != (1, 1, 1, 1):
        fails.append("the buckets no longer add up to the case count")
    etab = format_summary([dropped, _row(True, "")])
    if "1/2 passed, 1 runner error" not in etab or "RUNNER ERROR" not in etab:
        fails.append("the summary line hides a dropped case among the reds: %r"
                     % (etab.splitlines()[-1],))
    table = format_summary([_row(True, ""), _row(False, ""),
                            _row(True, "#1216")])
    if not re.search(r"^1/3 passed, 1 known-red$", table, re.M):
        fails.append("the summary line does not separate a witness from a "
                     "regression: %r" % (table.splitlines()[-1],))
    if "KNOWN-RED #1216" not in table or "  FAIL" not in table:
        fails.append("the summary table does not name the witness column")
    # #1475: failures from a pushed box have to say they were produced under load, and a
    # sweep with no evidence of pressure must not send the reader chasing a real red.
    # Peak load needs a print_progress call to exist, so this pins the wording and the
    # worker/core counts, not the number.
    global PEAK_LOAD
    cores = usable_cores()
    PEAK_LOAD = max(cores + 7.5, 23.5)
    loady = format_summary([_row(True, ""), _row(False, "")], jobs=cores + 8)
    if "worker(s)" not in loady or "loaded box" not in loady or "--jobs 1" not in loady:
        fails.append("a busy sweep stopped saying it was busy: %r"
                     % (loady.splitlines()[-1],))
    if "loaded box" in format_summary([_row(True, ""), _row(False, "")], jobs=1):
        fails.append("a serial sweep got a starvation note it cannot support")
    PEAK_LOAD = 0.0
    if "loaded box" in format_summary([_row(True, ""), _row(False, "")], jobs=cores):
        fails.append("a note claimed starvation on a box showing no pressure (#1475)")
    # A heavy process that is not ours gets named, and only when it is heavy: loadavg
    # counts threads and osp runs 19 of them, so the load figure alone cannot say whose
    # it is, and naming a 30% process would be decoration (#1475).
    global PEAK_FOREIGN
    PEAK_LOAD = max(cores + 7.5, 23.5)
    PEAK_FOREIGN = ("strata-host", 842.0)
    named = format_summary([_row(True, ""), _row(False, "")], jobs=6)
    if "strata-host" not in named or "outside e2e" not in named:
        fails.append("a loaded sweep did not name the heavy thing outside it: %r"
                     % (named.splitlines()[-1],))
    PEAK_FOREIGN = ("idle-citizen", 40.0)
    if "outside e2e" in format_summary([_row(True, ""), _row(False, "")], jobs=6):
        fails.append("a load note blamed a neighbour too small to matter (#1475)")
    PEAK_FOREIGN = ("", 0.0)
    if "outside e2e" in format_summary([_row(True, ""), _row(False, "")], jobs=6):
        fails.append("a load note named a neighbour the sampler never saw (#1475)")
    PEAK_LOAD = 0.0
    PEAK_FOREIGN = ("", 0.0)
    # #1475: a parallel sweep re-runs its own reds now. Pins the gate and the report, keeping
    # green / still-red / never-checked distinct; the re-run itself needs real games, so it
    # stays out of this self-test.
    if should_rerun_reds(1, 99.0, 3) or should_rerun_reds(6, 99.0, 0):
        fails.append("the serial re-run gate fired where a red needs no second opinion")
    if not should_rerun_reds(6, 2.0, 3) or not should_rerun_reds(6, usable_cores() + 8.0, 3):
        fails.append("the serial re-run gate stopped being the experiment it is: a parallel "
                     "sweep owes its reds a serial try busy box or not (#1475)")
    blk = rerun_note(["green-one"], ["red-one"], ["skipped-one"])
    if ("1 green" not in blk or "1 still red" not in blk or "NOT re-checked" not in blk
            or "skipped-one" not in blk):
        fails.append("the serial re-run block lost a bucket or a name: %r" % (blk,))
    if rerun_note([], [], []) is not None:
        fails.append("the serial re-run block printed for a sweep with nothing to re-run")
    # A case the harness dropped twice, alone and quiet, is a reproducible harness bug --
    # the one thing the #1539 sweep could not say about its 28.
    bblk = rerun_note([], [], ["skipped-one"], ["dropped-one"])
    if ("1 never ran twice" not in bblk or "dropped-one" not in bblk
            or "harness-shaped" not in bblk):
        fails.append("the serial re-run block hides a case the harness dropped again: %r"
                     % (bblk,))
    # The split has to outlive the console: an overnight reader asks which reds this box
    # invented, and the answer has to be in the run's artifacts, not just its stdout.
    with tempfile.TemporaryDirectory() as d:
        with open(os.path.join(d, "summary.json"), "w", encoding="utf-8") as f:
            json.dump({"passed": 5, "failed": 3}, f)
        record_alone_split(d, (["box-one"], ["tree-one"], ["capped-one"],
                               ["dropped-one"]))
        with open(os.path.join(d, "summary.json"), encoding="utf-8") as f:
            alone = json.load(f).get("alone")
        with open(os.path.join(d, "summary.txt"), encoding="utf-8") as f:
            alone_txt = f.read()
        if alone != {"green": ["box-one"], "red": ["tree-one"],
                     "unchecked": ["capped-one"], "broken": ["dropped-one"]} \
                or "tree-one" not in alone_txt or "NOT re-checked" not in alone_txt \
                or "dropped-one" not in alone_txt:
            fails.append("a sweep's alone split did not reach its summary artifacts (#1475)")
    PEAK_LOAD = max(cores + 7.5, 23.5)
    global RERUN_DONE
    RERUN_DONE = True
    if "already been re-run" not in format_summary([_row(True, ""), _row(False, "")],
                                                   jobs=cores + 8):
        fails.append("the load note told the reader to re-run a sweep that just did (#1475)")
    RERUN_DONE = False
    PEAK_LOAD = 0.0
    # --pin-steps (#1475): the arithmetic that puts a wall-clock case on the game's
    # deterministic tick clock, and the cases it must refuse rather than resize.
    if pin_steps(["--timeout", "12", "--time-accel", "5",
                  "--sim-press", "1000", "0", "i"]) != (3600, "pinned"):
        fails.append("--pin-steps sized a warped case wrongly")
    if pin_steps(["--timeout", "12", "--ui-click", "900", "Pad"]) != (720, "pinned"):
        fails.append("--pin-steps missed the accel-1 default")
    for args_, want in (
            (["--timeout", "12", "--sim-steps", "400", "--sim-press", "1", "2", "i"],
             "already pins"),
            (["--timeout", "12"], "no scripted input"),
            (["--sim-press", "1000", "0", "i"], "no --timeout"),
            (["--timeout", "12", "--time-accel", "0", "--sim-press", "1", "2", "i"],
             "never advances"),
            (["--timeout", "19", "--frame-cap", "30", "--sim-press", "1", "2", "i"],
             "frame rate"),
            (["--timeout", "19", "--frame-cap", "abc", "--sim-press", "1", "2", "i"],
             "unparseable"),
            (["--timeout", "12", "--time-accel", "10000", "--sim-press", "1", "2", "i"],
             "would need"),
            (["--timeout", "twelve", "--sim-press", "1", "2", "i"], "unparseable")):
        steps, why = pin_steps(args_)
        if steps is not None or want not in why:
            fails.append("--pin-steps should have refused %r with %r, said %r"
                         % (args_, want, why))
    # A pinned run prints its own ran-to-the-end line, so it is not red for the wall-clock
    # one it still EXPECTS; unpinned, that EXPECT keeps its teeth (#1483).
    if not expect_hit("Timeout reached (10.", "Sim steps reached (600 frames)", True):
        fails.append("--pin-steps reddened a case for its own end line")
    if expect_hit("Timeout reached (10.", "the run ended early", True):
        fails.append("--pin-steps accepted an end line that never printed")
    if expect_hit("Timeout reached (10.", "other output", False):
        fails.append("an unpinned run accepted Sim steps reached for a timeout EXPECT")
    # And the sampler has to see a real process, or the sentence above is decoration. The old
    # 60%-of-a-core floor was a bet on the scheduler and went red under -j load (#1600), so the
    # window must be right (near one core, not 10x that) and shaped (clearly above an idler).
    if os.path.isdir("/proc"):
        kid = subprocess.Popen([sys.executable, "-c", "while True: pass"])
        lazy = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
        try:
            time.sleep(0.4)
            sample_foreign_cpu()          # first call only starts the clock
            time.sleep(1.0)
            seen = sample_foreign_cpu()
        finally:
            for k in (kid, lazy):
                k.kill()
                k.wait()
        spin = seen.get(str(kid.pid))
        if spin is None:
            fails.append("sample_foreign_cpu() never saw a spinning child process")
        else:
            idle = seen.get(str(lazy.pid), ("", 0.0))[1]
            if not (5.0 <= spin[1] <= 250.0) or spin[1] < idle + 10.0:
                fails.append("sample_foreign_cpu() read a spinner at %.0f%% against an idling "
                             "sibling at %.0f%%" % (spin[1], idle))
        if str(os.getpid()) in seen:
            fails.append("the sampler counted the sweep itself as the neighbour")
    # A batch of nothing but witnesses is green, and says so (#1201).
    if verdict_counts([_row(True, "#1216")]) != (0, 1, 0, 0):
        fails.append("a witness-only batch is not counted green")
    if "known-red" in format_summary([_row(True, ""), _row(False, "")]):
        fails.append("an ordinary batch grew a known-red column it has none of")
    # Builtin semantics survive: a falsy head answers False and the rest of the generator is
    # never pulled. Forcing the iterable to a list would evaluate rows a pass never needed.
    def _boom_after_false():
        yield False
        raise RuntimeError("pulled past the short-circuit")
    def _boom_after_true():
        yield True
        raise RuntimeError("pulled past the short-circuit")
    if rec_all(_boom_after_false()) is not False:
        fails.append("recording all() lost the short-circuit")
    if rec_any(_boom_after_true()) is not True:
        fails.append("recording any() lost the short-circuit")
    del vac[:]
    if check_verdict('all(r > 0 for r in [1, 2])', dict(ns_rec)) is not None or vac:
        fails.append("a non-empty aggregate was recorded as vacuous: %r" % (vac,))

    # #408: a number that blew up prints "inf" or "-nan". This file reads numbers as
    # [-\d.e+]+, which stops at the letters, so the field never closes and the WHOLE row is
    # dropped. Both halves are pinned with the real parsers: the row that vanishes gets
    # named, and the field that spells nan ON PURPOSE does not.
    good_orb = ('[orbinfo] t=3.9s body="Kerbin" vel=255.271 m/s r=608430 m '
                'apo_r=608496 m apo_asl=8495.52 m apo_t=562.014 s peri_r=3368.87 m '
                'peri_asl=-596631 m peri_t=279.145 s period=565.737 s inc=1.64213 deg '
                'ecc=0.988988 sma=305932 m plane=equ lan=192.273 deg lpe=12.2813 deg '
                'prg=8.48935 deg rtg=171.511 deg energy=-5.77233e+06 J/kg')
    bad_orb = good_orb.replace("prg=8.48935", "prg=-nan").replace("rtg=171.511", "rtg=nan")
    if ORBINFO_RE.match(good_orb) is None:
        fails.append("the #408 pin's clean [orbinfo] line stopped matching ORBINFO_RE")
    if dropped_nonfinite_rows(ORBINFO_RE, [good_orb, bad_orb]) != [bad_orb]:
        fails.append("an [orbinfo] row carrying prg=-nan was not named as dropped")
    # #894 moved [ascent]'s missing numbers onto the dash, which flips this row's half of the
    # #408 question: a nan there is now a row nobody can read, so it must be NAMED. Both rows
    # pin all four arms -- a typo in one alternative is invisible in a single-shape sample.
    prof_tail = (' alt_asl=129.8 m v_orb=35.50 m/s q=0.0 Pa gamma=87.50 deg'
                 ' dv=1128.5 m/s grav=188.6 m/s drag=0.0 m/s steer=12.4 m/s burns=1')
    asc_num = ('[ascent] t=32.3s phase=pad lever=1.00 pitch=87.5 deg peri_asl=-250000 m '
               'apo_asl=129.753 m inc_eq=0.286474 deg node_r=1.2e+05 m accel=18.08 m/s2 '
               'g=2.69 m/s2 why=""' + prof_tail)
    asc_dash = ('[ascent] t=32.3s phase=pad lever=1.00 pitch=87.5 deg peri_asl=- '
                'apo_asl=- inc_eq=- node_r=- accel=18.08 m/s2 g=2.69 m/s2 why=""' + prof_tail)
    for tag, ln, want in (("all-numeric", asc_num,
                           (-250000.0, 129.753, 0.286474, 120000.0)),
                          ("all-dashed", asc_dash, (None, None, None, None))):
        got = [r[k] for r in parse_ascent(ln)
               for k in ("peri_asl", "apo_asl", "inc_eq", "node_r")]
        if got != list(want):
            fails.append("the %s [ascent] line parsed as %r, expected %r"
                         % (tag, got, want))
    # #675 appended the ascent profile after why=, and every flight CHECK walks it: a full
    # row, a dashed gamma, and a row missing the whole profile -- now a refusal rather
    # than "fields are None", since tick.cpp emits nine columns in one printf.
    asc_prof = asc_num
    got = parse_ascent(asc_prof)
    want = (129.8, 35.5, 0.0, 87.5, 1128.5, 188.6, 0.0, 12.4, 1)
    if len(got) != 1 or tuple(got[0][k] for k in ("alt_asl", "v_orb", "q", "gamma",
                                                  "dv_exp", "grav", "drag", "steer",
                                                  "burns")) != want:
        fails.append("the #675 [ascent] tail parsed as %r, expected %r" % (got, want))
    got = parse_ascent(asc_prof.replace("gamma=87.50 deg", "gamma=-"))
    if len(got) != 1 or got[0]["gamma"] is not None or got[0]["alt_asl"] != 129.8:
        fails.append("a [ascent] row carrying gamma=- parsed as %r" % (got,))
    for tailless in (asc_num.replace(prof_tail, ""), asc_dash.replace(prof_tail, "")):
        got = parse_ascent(tailless)
        if got:
            fails.append("an [ascent] row missing #675's whole profile parsed as %r" % got)
        if dropped_unreadable_rows(ASCENT_RE, [tailless]) != [tailless]:
            fails.append("an [ascent] row missing the profile was not named as unread")
    for was, now in (("peri_asl=-250000 m", "peri_asl=nan m"),
                     ("apo_asl=129.753 m", "apo_asl=nan m"),
                     ("inc_eq=0.286474 deg", "inc_eq=nan deg"),
                     ("node_r=1.2e+05 m", "node_r=nan m")):
        bad = asc_num.replace(was, now)
        if ASCENT_RE.match(bad) is not None:
            fails.append("ASCENT_RE still parses a [ascent] line carrying %s" % now)
        if dropped_nonfinite_rows(ASCENT_RE, [bad]) != [bad]:
            fails.append("an [ascent] row carrying %s was not named as dropped" % now)
    # #1390 overturns the choice this block used to pin: a blow-up inside the tail degraded
    # the row to "no profile", which is how a row with no profile at all read too. Refused
    # now, and #408's dropped-row report has to say so.
    for was, now in (("q=0.0 Pa", "q=nan Pa"), ("grav=188.6 m/s", "grav=-inf m/s"),
                     ("burns=1", "burns=nan")):
        bad = asc_prof.replace(was, now)
        got = parse_ascent(bad)
        if got:
            fails.append("a [ascent] row carrying %s parsed as %r; a row whose profile "
                         "is unreadable has to be refused, not read as no-profile"
                         % (now, got))
        if dropped_nonfinite_rows(ASCENT_RE, [bad]) != [bad]:
            fails.append("an [ascent] row carrying %s was refused but not named as "
                         "dropped" % now)
    # A word that merely starts with these letters is not a blow-up, and the two
    # spellings glibc prints have to be caught however they sit in the line.
    for word in ("--info-log", "information", "inflight", "nano.png", "format inf_"):
        if NONFINITE_RE.search(word):
            fails.append("NONFINITE_RE matched the word %r" % word)
    for word in ("inf", "-nan", "INF", "prg=+nan deg", "eta=inf s", "hdg=nan,"):
        if not NONFINITE_RE.search(word):
            fails.append("NONFINITE_RE missed %r" % word)
    # #1389: the --aero-sweep CSV reader was the LAST row reader that carried a non-finite
    # token home as a float. It goes through num() like the rest, so a CHECK against that
    # cell fails or raises instead of quietly applying to nothing.
    with tempfile.TemporaryDirectory() as td:
        polar = os.path.join(td, "polar.csv")
        with open(polar, "w") as f:
            f.write("# polar\nalpha,Cd,CpLArm\n0.5,0.02,-nan\n1.0,0.03,-\n")
        swept = parse_sweep_csv(polar)
    if (len(swept) != 2 or swept[0]["Cd"] != 0.02
            or swept[0]["CpLArm"] is not None):
        fails.append("a --aero-sweep cell carrying -nan parsed as %r; a non-finite cell "
                     "must read as None, not a float" % (swept,))
    if len(swept) != 2 or swept[1]["CpLArm"] is not None:
        fails.append("the dashed --aero-sweep column stopped reading as absence: %r"
                     % (swept,))
    # #732 put a dash in the [surface] ANGLE ("a=-") for a part whose law has no lift frame.
    # It must parse as an absence rather than vanish: flight/485 and flight/730 walk these
    # items BY POSITION, so one unparseable token misaligns every pairing after it.
    surf_num = ('[surface] wing_l a=+11.8 q=1234 mach=0.200 watts=50'
                ' wing_r a=-3.4 q=1200 mach=0.190 watts=40')
    surf_dash = ('[surface] wing_l a=- q=1234 mach=0.200 watts=50'
                 ' wing_r a=+3.4 q=1200 mach=0.190 watts=40')
    if [r["a"] for r in parse_surface(surf_num)] != [11.8, -3.4]:
        fails.append("a numeric [surface] pair parsed as %r" % (parse_surface(surf_num),))
    dashed = parse_surface(surf_dash)
    if len(dashed) != 2 or dashed[0]["a"] is not None or dashed[1]["a"] != 3.4:
        fails.append("a [surface] row carrying a=- parsed as %r; the dashed angle must "
                     "read as an absence and keep its neighbour" % (dashed,))
    if any(dashed[0][k] is None for k in ("q", "mach", "watts")):
        fails.append("the dashed-angle [surface] item lost its own figures: %r" % (dashed[0],))

    # #1056: [attlog] grew a railed= column saying WHICH model produced the row (2 is a
    # frozen park, whose row prints a rate nothing is spending). Mandatory since #1390: the
    # printer writes it on every row, so a row without it is a lost column, not a shape.
    att_row = ('[attlog] t=85.000s nose=[+1.0000 -0.0000 +0.0000] '
               'right=[+0.0000 +1.0000 -0.0000] up=[-0.0000 +0.0000 +1.0000] '
               'w=[-0.0001 +0.0003 +0.0001] |w|=0.0003 rad/s railed=1')
    marked = parse_att(att_row)
    if len(marked) != 1 or marked[0]["railed"] != 1:
        fails.append("an [attlog] row carrying railed=1 parsed as %r" % (marked,))
    frozen = parse_att(att_row.replace("railed=1", "railed=2"))
    if len(frozen) != 1 or frozen[0]["railed"] != 2:
        fails.append("an [attlog] row carrying railed=2 parsed as %r" % (frozen,))
    unmarked = att_row.replace(" railed=1", "")
    if parse_att(unmarked):
        fails.append("an [attlog] row WITHOUT railed= parsed as %r; the column is on every "
                     "row the game prints, so losing it is a refusal, not a None"
                     % parse_att(unmarked))
    if dropped_unreadable_rows(ATT_RE, [unmarked]) != [unmarked]:
        fails.append("an [attlog] row missing railed= was not named as unread")
    # rowRE() compiles [ \t] separators rather than \s: \s eats a newline, so a row whose tail
    # landed on the next line would read as one row and the guard would police that other line.
    split_att = att_row.replace(" railed=1", "\n railed=1")
    if ATT_RE.match(split_att) is not None:
        fails.append("ATT_RE read a [attlog] row across a newline")
    # ...and through the parse path, where the damage actually landed: the wrapped pair used to
    # read as one whole row, with nothing left to name the truncated head.
    if parse_att(split_att):
        fails.append("parse_att() read a [attlog] row wrapped across two lines as a row")

    # #870: a hull resting on a world that does not turn has no conic prograde and no plane
    # normal, so both files print "-". The parse must answer None -- so a case can pin
    # `p["prg"] is None` -- rather than drop the row or raise inside float().
    good_plane_row = ('[planelog] t=3.5s frame=rot plane=equ inc=51.6000 deg '
                      'n_orb=(0.000000,1.000000,0.000000) '
                      'n_ref=(0.000000,1.000000,0.000000) '
                      'node=(0.000000,0.000000,1.000000) ticks=drawn '
                      'prg=(-0.500000,0.866025,0.000000) nrm=(0.000000,1.000000,0.000000) '
                      'rdl=(0.866025,0.000000,0.500000)')
    dashed_plane_row = good_plane_row.replace(
        'prg=(-0.500000,0.866025,0.000000) nrm=(0.000000,1.000000,0.000000)', 'prg=- nrm=-')
    if PLANE_RE.match(good_plane_row) is None:
        fails.append("the #870 pin's clean [planelog] line stopped matching PLANE_RE")
    prow = parse_plane(good_plane_row)
    if len(prow) != 1 or prow[0]["prg"] != (-0.5, 0.866025, 0.0) \
            or prow[0]["nrm"] != (0.0, 1.0, 0.0):
        fails.append("parse_plane lost a numeric prg=/nrm= (%r)" % (prow,))
    # #892: the radial pair rides at the end of the row, so a line printed without it (or
    # with a non-number in it) must not parse into a row with a silent hole.
    if prow[0]["rdl"] != (0.866025, 0.0, 0.5):
        fails.append("parse_plane lost the rdl= triplet (%r)" % (prow,))
    if PLANE_RE.match(good_plane_row.replace(" rdl=(0.866025,0.000000,0.500000)", "")) is not None:
        fails.append("PLANE_RE matched a [planelog] row with no rdl= field")
    if PLANE_RE.match(good_plane_row.replace("rdl=(0.866025", "rdl=(-nan")) is not None:
        fails.append("PLANE_RE matched a [planelog] row carrying rdl=-nan")
    drow = parse_plane(dashed_plane_row)
    if len(drow) != 1 or drow[0]["prg"] is not None or drow[0]["nrm"] is not None:
        fails.append("parse_plane did not read a dashed prg=/nrm= as None (%r)" % (drow,))
    # The dash arm must not become an excuse to swallow a blow-up: a row that PRINTS
    # nan is still a broken instrument, and #408's note is what names it.
    if PLANE_RE.match(good_plane_row.replace("prg=(-0.500000", "prg=(-nan")) is not None:
        fails.append("PLANE_RE matched a [planelog] row carrying prg=-nan")
    # #1387 found the hole on the [drag] row's Arm tail, and the hole was not the Arm tail's.
    # Every group in this row is optional, so a value that is neither "number <unit>" nor a
    # bare dash fails its group and the match ends early: "SideArm=-nan m" read as "no line
    # of action" AND took three columns down with it. DRAG_RE must consume the whole row.
    good_drag_row = ("[drag] t=1.00s alt_asl=70000.0 m rho=1.2 kg/m3 |v|=241.0 m/s "
                     "|F|=1169932.0 N |tau|=100.0 Nm Cd=0.88 A=19.0 m2 AoA=2.0 deg "
                     "Chute=0.00 m2 Induced=0.10 m2 Beta=1.0 deg CpL=4.40 m "
                     "CLa=+0.05 m2/rad SM=+0.68 m Profile=0.30 m2 FormCp=+3.40 m "
                     "T=220.0 p=1000.0 a=300.0 Mach=0.80 Ld=7.5 SideCdA=1.20 m2 "
                     "SideCp=-0.80 m BodyCdA=0.10 m2 BodyCp=+0.02 m JetA=0.5 m2 "
                     "tas=250.0 m/s FlowL=1000.0 N FlowD=900.0 N tauR=-1.0 tauP=+120.0 "
                     "tauY=-2.0 Nm Fright=+10.0 Fup=+1000.0 Fnose=-1100.0 N "
                     "q=4945.38 Pa qpeak=10110.04 Pa SideArm=0.86 m BodyArm=- "
                     "CpLArm=0.09 m FormArm=0.05 m")
    if DRAG_RE.match(good_drag_row) is None:
        fails.append("the #1387 pin's clean [drag] line stopped matching DRAG_RE")
    drow = parse_drag(good_drag_row)
    if len(drow) != 1 or drow[0].get("sidearm") != 0.86 or drow[0].get("cplarm") != 0.09 \
            or drow[0].get("formarm") != 0.05 or drow[0].get("bodyarm") is not None \
            or drow[0].get("tas") != 250.0 or drow[0].get("formcp") != 3.40:
        fails.append("parse_drag lost a column of the full [drag] row (%r)" % (drow,))
    # A bad token anywhere: in the metre columns, in the m2/Pa/(m/s) columns behind them, and
    # in the LAST column, where nothing follows to be swallowed.
    for was, miss in (("SideArm=0.86 m", "SideArm=-nan m"), ("BodyArm=-", "BodyArm=-inf"),
                      ("CpLArm=0.09 m", "CpLArm=+0.05 m"),
                      ("FormArm=0.05 m", "FormArm=-nan m"),
                      ("CpL=4.40 m", "CpL=near m"), ("JetA=0.5 m2", "JetA=-nan m2"),
                      ("tas=250.0 m/s", "tas=-nan m/s"), ("q=4945.38 Pa", "q=nan Pa"),
                      ("Induced=0.10 m2", "Induced=-inf m2"), ("Profile=0.30 m2", "Profile=abc m2")):
        if DRAG_RE.match(good_drag_row.replace(was, miss, 1)) is not None:
            fails.append("DRAG_RE matched a [drag] row carrying %s" % miss)
    # The other half: a field this file has not been extended for must not parse into a row
    # that quietly lacks it. Appending one is what every new [drag] column eventually does.
    if DRAG_RE.match(good_drag_row + " NewestColumn=1.0") is not None:
        fails.append("DRAG_RE read a [drag] row carrying a column it does not know")
    # And the shape the append law exists to prevent: the unknown column dropped BETWEEN two
    # groups this regex already reads. Inserted there in tick.cpp it drops every row, which
    # is what makes a missed mirror a named red rather than a CHECK over a shorter list.
    probe_drag_row = good_drag_row.replace("A=19.0 m2", "Probe=1.0 m A=19.0 m2", 1)
    if DRAG_RE.match(probe_drag_row) is not None:
        fails.append("DRAG_RE read a [drag] row with an unknown column inserted mid-chain")
    # A row that refuses says nothing, so it also lends no t= to the [ctrl]/[surface] rows
    # stacked under it. The alternative was the PREVIOUS row's timestamp: a plausible number
    # on rows whose own line the parser never read (#1404).
    lend = parse_ctrl(good_drag_row + "\n[ctrl] elev[0](pitch)=+0.00deg\n"
                      + probe_drag_row + "\n[ctrl] elev[0](pitch)=+1.00deg\n")
    lend_sfc = parse_surface(good_drag_row + "\n[surface] wing a=+2.0 q=100.0\n"
                             + probe_drag_row + "\n[surface] wing a=-1.0 q=90.0\n")
    if len(lend) != 2 or lend[0]["t"] != 1.0 or lend[1]["t"] is not None \
            or len(lend_sfc) != 2 or lend_sfc[0]["t"] != 1.0 or lend_sfc[1]["t"] is not None:
        fails.append("a refused [drag] row still lent its t= to the rows below it (%r %r)"
                     % (lend, lend_sfc))
    # "Consume the row" rather than "leave no Key= behind", pinned on the two shapes where
    # those rules differ: prose after the last field, and a unit drift on the LAST field --
    # the plausible printer bug in this neighbourhood.
    if DRAG_RE.match(good_drag_row + " (wind)") is not None:
        fails.append("DRAG_RE read a [drag] row carrying trailing prose")
    if DRAG_RE.match(good_drag_row.replace("FormArm=0.05 m", "FormArm=0.05 m2", 1)) is not None:
        fails.append("DRAG_RE read a [drag] row whose last column drifted its unit")
    # The relaxed FormArm dash arm still has to read a bare dash, with nothing after it.
    bare = good_drag_row.replace("FormArm=0.05 m", "FormArm=-", 1)
    if DRAG_RE.match(bare) is None:
        fails.append("the bare-dashed FormArm row stopped parsing")
    # And the day a new column lands has to look like this: this file gains a group for it,
    # and a row whose FormArm dashes still parses WITH CpLArm intact. Asking only whether the
    # row matched cannot see that -- dropping an optional tail still matches -- so the pin
    # asks for the captured CpLArm.
    cpl_at = DRAG_RE.pattern.index("CpLArm=(")
    cpl_group = 1 + DRAG_RE.pattern[:cpl_at].count("(") - DRAG_RE.pattern[:cpl_at].count("(?")
    extended = re.compile(DRAG_RE.pattern.replace(
        r"(?![^\n]*\S)", r"(?:[ \t]+Newest=([-\d.]+) m)?(?![^\n]*\S)"))
    if extended.match(bare + " Newest=1.0 m") is None \
            or extended.match(bare + " Newest=1.0 m").group(cpl_group) != "0.09":
        fails.append("a dashed FormArm stopped parsing (or took CpLArm down with it) once "
                     "a column followed it")
    if extended.match(good_drag_row + " Newest=1.0 m") is None:
        fails.append("a numbered FormArm stopped parsing once a column followed it")
    # And the refusal must not be silent. #408's naming only speaks for inf/nan rows, so
    # the finite garbage above -- "Profile=abc m2" -- used to vanish without a word.
    if dropped_nonfinite_rows(DRAG_RE, [good_drag_row,
                                        good_drag_row.replace("Profile=0.30 m2",
                                                              "Profile=abc m2", 1)]) != []:
        fails.append("dropped_nonfinite_rows() claimed a finite malformed [drag] row")
    if dropped_unreadable_rows(DRAG_RE, [good_drag_row,
                                         good_drag_row.replace("Profile=0.30 m2",
                                                               "Profile=abc m2", 1)]) \
            != [good_drag_row.replace("Profile=0.30 m2", "Profile=abc m2", 1)]:
        fails.append("dropped_unreadable_rows() missed a finite malformed [drag] row")
    # #1390: the tail guard [drag] carried since #1387 now covers every row reader the probe
    # found the hole in. Plants sit in the columns that shape really prints -- malformed value
    # or deleted outright; the real rows in tmp/e2e/runs are what say the guard refuses none of
    # THEM, only the planted ones.
    good_orbit_row = ('[orbitlog] t=0.9s frame="Kerbin (inertial)" r=727500 m '
                      'v=2203.37 m/s sma=727500 m ecc=2.16585e-08 peri_r=727500 m '
                      'peri_asl=127500 m apo_r=727500 m apo_asl=127500 m inc=6.0000 deg '
                      'T=2074.56 s ttAp=1035.2 s ttPe=2072.48 s |h|=1602948309.210253 m2/s '
                      'E=-2427409.484536 J/kg plane=tgt lan=- lpe=-')
    good_surfmap_row = ('[surfmap] t=308.3s body="AltoFrio" 256x128 '
                        'map=temperature level=ground albedo=- shaded=- shade=on ocean=off '
                        'sites=0 seed=1.000000 built=7 '
                        'temp=[99.19 215.85 316.53] temp_ends=[113.49 336.18] '
                        'temp_ramp=[99.19 316.53] lag_tau=1.0000 peak_deg=+42.64 '
                        'sun_lon=12.20 relief=[-528 2201 0.00 -14.31] relief_terms=[-14.31 0.00] '
                        'temp_mean4=238.51 datum_mean4=240.00 anchor=240.00 anchor_src='
                        '"INVENTED: the fixture\'s stated ground again, so the anchor stays off '
                        'the rail even with an air on the body" elev_cache=miss sweep_ms=29.6')
    for name, rx, clean, plants in (
        ("ORBIT_RE", ORBIT_RE, good_orbit_row,
         [("plane=tgt", "plane=-nan"), ("lpe=-", "lpe=abc"),
          ("lan=-", "lan=-nan"), (" plane=tgt lan=- lpe=-", "")]),
        ("ASCENT_RE", ASCENT_RE, '[ascent] t=49.8s phase=ascent lever=1.00 pitch=26.2 deg '
         'peri_asl=-223156 m apo_asl=87320 m inc_eq=0.286473 deg node_r=- accel=16.62 m/s2 '
         'g=2.43 m/s2 why="" alt_asl=13575.7 m v_orb=594.46 m/s q=0.0 Pa gamma=54.2396 deg '
         'dv=758.8 m/s grav=122.9 m/s drag=0.0 m/s steer=42.6 m/s burns=1',
         [("q=0.0 Pa", "q=-nan Pa"), ("burns=1", "burns=nan"),
          (" accel=16.62 m/s2 g=2.43 m/s2", "")]),
        ("XFER_RE", XFER_RE, '[xferlog] t=0.9s target="Minmus" ship="racer" '
         'dv_dep=908.331 m/s dv_cap=241.82 m/s total=1150.15 m/s tof=802606 s '
         'v_inf=313.448 m/s r_cap=160000 m r_cap_asl=100000 m '
         'burn=[891.8394 -50.8890 164.6124] retrograde=0 rev=1',
         [("rev=1", "rev=-nan"), ("rev=1", "rev=abc")]),
        ("SURFMARK_RE", SURFMARK_RE, '[surfmark] t=3.2s body="Earth" marks=36 id="baikonur" '
         'kind="pad" label="hidden" side="-" twin=0 lon=63.3052 deg lat=45.9646 deg',
         [("twin=0", "twin=-nan"), ("lon=63.3052 deg", "lon=abc deg")]),
        ("ATT_RE", ATT_RE, '[attlog] t=3.083s nose=[+0.0050 +0.0050 +1.0000] '
         'right=[-0.0015 +1.0000 -0.0050] up=[-1.0000 -0.0014 +0.0050] '
         'w=[+0.0000 +0.0000 -0.0000] |w|=0.0000 rad/s railed=0',
         [("railed=0", "railed=-nan"), ("railed=0", "railed=abc"), ("railed=0", "")]),
        ("EVA_RE", EVA_RE, '[evalog] t=0.0s mode=space grounded=0 pos=[3001.2 3001.2 600245.5] '
         'vel=[0.00 -0.00 -0.16] face=[-1.000 -0.005 0.005] alt=5.41 m sink=-0.062 m viewyaw=0.000 '
         'rcs=0 mass=97.050kg ladder=0',
         [("ladder=0", "ladder=-nan"), ("ladder=0", "ladder=abc"),
          (" sink=-0.062 m", ""), ("sink=-0.062", "sink=abc"),
          (" ladder=0", "")]),
        ("WATER_RE", WATER_RE, '[water] t=1.5s depth=-1.40 m vol=2.380 m3 frac=0.872 '
         'Fb=23229.9 N Fd=125284.3 N vrel=9.30 m/s wet=1',
         [("vrel=9.30", "vrel=-nan"), ("vrel=9.30", "vrel=abc"),
          (" Fd=125284.3 N", ""), (" wet=1", "")]),
        ("FLASH_RE", FLASH_RE, '[flash] t=1.383 ship="splash" active=1 kind=splash '
         'part=capsule_1 uid=9 speed=14.34 impulse=- other=terrain '
         'point=[-104181.62 -1780.23 590883.36] n=[-0.174 -0.003 0.985]',
         [("speed=14.34", "speed=-nan"), ("speed=14.34", "speed=abc"),
          (" n=[-0.174 -0.003 0.985]", ""), (" kind=splash", "")]),
        ("DAMAGE_RE", DAMAGE_RE, '[damage] t=1.383 ship="splash" part=ve-1a uid=12 '
         'health=0 speed=27.94 kind=splash',
         [("speed=27.94", "speed=nan"), ("health=0", "health=abc"),
          (" kind=splash", "")]),
        ("LOST_RE", LOST_RE,
         "[lost] t=112.5 vessel='splash' speed=41.47 experiments_lost=2 crew_home=0 active=1",
         [("speed=41.47", "speed=-inf"), ("experiments_lost=2", "experiments_ost=2"),
          ("crew_home=0 active=1", "crew_home=0")]),
        ("LOST_ROSTER_RE", LOST_ROSTER_RE,
         "[lost] 3 crew returned to the roster from 'splash' carrying 2 finding(s)",
         [("carrying 2 finding(s)", "carrying 2 finding"), (" to the roster", "")]),
        ("WATERPART_RE", WATERPART_RE,
         "[waterpart] t=24.5s part=leg_1 uid=13 vol=0.462 m3 frac=0.655",
         [("t=24.5s", "t=24.5"), ("vol=0.462 m3", "vol=0.462"), (" frac=0.655", "")]),
        ("BEDPAD_RE", BEDPAD_RE, '[bedpad] ship="racer" body=Kerbin site=main_space_port '
         'deck_m=8.62 hdg_site=+140.0 hdg_asked=- ground_asl=+19.5 wet=0',
         [("hdg_site=+140.0", "hdg_site=+abc"), (" deck_m=8.62", ""),
          (" hdg_asked=-", ""), (" ground_asl=+19.5", ""), ("wet=0", "wet=x")]),
        ("SKYDIM_RE", SKYDIM_RE, '[skydim] t=5.0s sun_off=12.4 limb=-2.1 in_view=1.00 '
         'lit=1.00 fade=0.87 gain=0.335',
         [("fade=0.87", "fade=nan"), (" gain=0.335", ""), ("in_view=1.00 ", "")]),
        ("SUN_RE", SUN_RE, '[sun] t=39600.0s body="Earth" place=+250.00000,+25.00000 '
         'elev=-40.86 deg subsolar=+15.88,-23.03',
         [("elev=-40.86", "elev=nan"), (" subsolar=+15.88,-23.03", ""),
          ("place=+250.00000,+25.00000 ", "")]),
        ("GLINE_RE", GLINE_RE, '[gline] d=  +34.00 ana=+161.000 ray=+161.103'
         ' over_ground= +0.103 wheel=+161.103 tilt= 30.0',
         [("ray=+161.103", "ray=abc"), (" wheel=+161.103", ""),
          ("ana=+161.000", "ana=nan")]),
        # The same row at a site whose ground stands in TWO digits, which pads every
        # width-gated field with a leading space. The first fixture alone let GLINE_RE
        # parse only ray=none rows for six weeks (#1655 moved ksc_runway down to 13 m).
        ("GLINE_RE", GLINE_RE, '[gline] d=  +40.00 ana= +13.252 ray=  +9.302'
         ' over_ground=  -3.950 wheel= +13.252 tilt= 30.0',
         [("ray=  +9.302", "ray=abc"), ("wheel= +13.252", "wheel= +13.25x"),
          ("ana= +13.252", "ana=nan")]),
        ("GEAR_RE", GEAR_RE, '[gear] t=1.0s ship="gearroot" stowed=0 wheels=1 legs=0 '
         'bearing=0 refused=no_host',
         [("refused=no_host", "refused=-nan")]),
        ("CAM_RE", CAM_RE, '[camlog] t=0.117s mode=orbit focus="ship" yaw=+0.00000 rad '
         'pitch=+0.00000 rad dist=10.000 m fwd=[-1.0000 +0.0000 +0.0050] '
         'up=[+0.0050 +0.0050 +1.0000] lv=[+0.0050 +0.0050 +1.0000] roll=+0.0 deg '
         'pole=+0.0 deg spin=- lon=- ax1=+90.0 deg gf=+1.000 camh=-0.0 m hi=+0.80608 rad '
         'lo=-1.52000 rad pan=[+0.00000 +0.00000] aim=[-0.0 +0.0] pin=- rmb=0 mmb=0 cap=0 '
         'fov=60.0',
         [("fov=60.0", "fov=-nan"), ("fov=60.0", "fov=abc"), ("fov=60.0", "")]),
        ("PORKCHOP_RE", PORKCHOP_RE, '[porkchop] t=3.1s target="Mun" 40x40 dep=[0,138984]s '
         'tof=[60,416952]s dv_min=1144.16 m/s dv_hi=4203.06 m/s t_dep_min=32073.2 s '
         'tof_min=85576.3 s sweep=74.7 ms',
         [("tof_min=85576.3 s", "tof_min=nan s"), ("dv_min=1144.16 m/s", "dv_min=abc m/s")]),
        ("SURFMAP_RE", SURFMAP_RE, good_surfmap_row,
         [("lag_tau=1.0000", "lag_tau=nan"), ("peak_deg=+42.64", "peak_deg=x42.64"),
          ("seed=1.000000", "seed=x"), (" built=7", "")]),
        # Both of these read `(.*)` until #1459 spelled their variable tail, which is what
        # made the tail guard able to refuse anything for them at all. A whole gN= term can
        # still go missing -- the list length is the printer's, not this regex's.
        ("DRAINLOG_RE", DRAINLOG_RE, '[drainlog] t=1.683s dt=1.667s ship="heavy_asp" '
         'thrust=927872.0N g0=0.000 g3=105.440 kg/s',
         [("g3=105.440", "g3=abc"), (" kg/s", ""), ("thrust=927872.0N", "thrust=927872.0")]),
        ("FUEL_RE", FUEL_RE, '[fuel] t=0.500s ship="xr2" g0=EC:4000.0/4000.0[4000.0] '
         'N2H4:78.0/78.0[78.0] links=g1->g0',
         [("N2H4:78.0/78.0[78.0]", "N2H4:78.0/78.0"), (" links=g1->g0", " links="),
          (" g0=EC:4000.0/4000.0[4000.0]", "")]),
        # The terrain cluster's three row shapes, planted at once: #1682 added camcol=/
        # inflight= to [terrain] and col=/coll= to [ground], and a printer that drops a
        # column on the floor would otherwise hand a CHECK an empty list.
        ("TERRAIN_RE", TERRAIN_RE, '[terrain] t=1.0s body="Kerbin" patches=30 deepest=4 '
         'max_depth=14 collider=12 collision=0 deep_off=1234 m cam_r=6.371e+06 m '
         'camcol=11 inflight=27 relief_over=3 relief_ratio=1.20',
         [("inflight=27", "inflight=x"), (" camcol=11", ""), ("deep_off=1234 m ", ""),
          (" relief_over=3", ""), ("relief_ratio=1.20", "relief_ratio=x"),
          ("relief_over=3 ", "")]),
        ("GROUND_RE", GROUND_RE, '[ground] t=62.433 ship="racer" active=1 r=6370990 '
         'surface=6371000 depth=10 col=11 coll=0 -- the authored surface is here and '
         'Bullet found nothing',
         [("coll=0", "coll=x"), ("col=11 ", ""), ("depth=10 ", ""),
          ("Bullet found nothing", "found nothing at all")]),
        ("GROUNDHOLD_RE", GROUNDHOLD_RE,
         '[groundhold] t=24.117 ship="crashy" active=1 for=0.01 s depth=5.2 m col=9 '
         'coll=0 -- eased onto the surface while its column has no collider',
         [(" depth=5.2 m", ""), ("for=0.01 s", "for=0.01"), ("coll=0 ", ""),
          ("while its column has no", "while the column has no")]),
        ("GROUNDSEED_RE", GROUNDSEED_RE,
         '[groundseed] t=21.533s hull="racer" body="Earth" depth=12 levels=2 reached=0',
         [("reached=0", "reached=x"), ("levels=2 ", ""), (" depth=12", "")]),
    ):
        if rx.match(clean) is None:
            fails.append("%s refused its own clean row -- the tail guard or a regex edit "
                         "broke a row the game really prints" % name)
            continue
        for was, miss in plants:
            if rx.match(clean.replace(was, miss, 1)) is not None:
                fails.append("%s still parsed a row %s"
                             % (name, "with %r deleted" % was if not miss
                                else "carrying %r" % miss))
        if rx.match(clean + " NewestColumn=1.0") is not None:
            fails.append("%s swallowed a column it does not read" % name)
    # The guard list, read as a table instead of by opening 44 patterns (#1459). Every row
    # parser but these refuses a row it cannot read whole; each exception states why, and a
    # parser that joins or leaves the list has to change the sentence too.
    exceptions = {"toast": "the row body is free text",
                  "forcelogsilent": "the row ends in free text (why=)"}
    unguarded = {n for n, rx, _ in ROW_PARSERS if rx not in GUARD_PLAIN}
    if unguarded != set(exceptions):
        fails.append("a parser took or dropped the tail guard without its reason moving: %s"
                     % (sorted(unguarded ^ set(exceptions)),))
    # #1451: rowSrc()'s rewrite is only a claim until something checks the whole table -- 30
    # parsers were compiled straight from re.compile, and a truncated [powerlog] row below
    # finished itself on the NEXT line. rowPat() is the fix; this is what keeps it.
    for name, rx, fed in ROW_PARSERS:
        if re.search(r"(?<!\\)\\s", rx.pattern):
            fails.append("row parser %s still has a newline-capable separator (#1451)"
                         % name)
    # The straddle shape: one [powerlog] row whose write split mid-line, so no single line
    # holds a whole row. '\s+' eats the newline and hands back a row anyway.
    split_row = ('[powerlog] t=16.7s ship="ctlprobe" powered=1 \n'
                 'gen=1200.0W solar=1200.0W sunlit=1 const_draw=25.9W charge=294.1Wh '
                 'capacity=300.0Wh active=0.0W prop=0.0W net=1174.1W')
    if parse_power(split_row):
        fails.append("parse_power read a row that no line contains: %r -- its columns came "
                     "from either side of a newline (#1451)" % (parse_power(split_row),))
    if len(parse_power(split_row.replace("\n", " "))) != 1:
        fails.append("parse_power refused the same row once it was on one line -- the "
                     "#1451 rewrite changed what a real row looks like")
    # A cost column printed as a dash -- the printers never do it today, which is why the arm is
    # loose -- must read as no cost, not as float("-") raising in the middle of the parse.
    dashed = parse_surfmap(good_surfmap_row.replace("sweep_ms=29.6", "sweep_ms=-"))
    if len(dashed) != 1 or dashed[0]["sweep_ms"] is not None:
        fails.append("a dashed [surfmap] sweep_ms read as %r" % (dashed,))
    # #1571: a bare "biome=-" matched no arm of the regex, so the row vanished from the list
    # instead of raising the mangled-row error the temp= and wind= tails get. The printer no
    # longer emits one (#727: a dash names WHICH absence); the regex refuses it by name anyway.
    b_biome = ('[surfmap] t=2.6s body="Earth" 512x256 map=biome level=ground albedo=- shaded=- '
               'shade=on ocean=off sites=34 seed=3.000000 built=2 '
               'biome=ocean=71.3,lowlands=28.0,midlands=0.7,mountains=0.0 '
               'elev_cache=miss sweep_ms=142.5')
    brows = parse_surfmap(b_biome)
    if len(brows) != 1 or brows[0]["biome"].get("mountains") != 0.0:
        fails.append("a measured [surfmap] biome row read as %r" % (brows,))
    try:
        gone = parse_surfmap(b_biome.replace(
            "biome=ocean=71.3,lowlands=28.0,midlands=0.7,mountains=0.0", "biome=-"))
        fails.append("a bare [surfmap] biome=- read as %r instead of naming itself" % (gone,))
    except ValueError as e:
        if "biome" not in str(e):
            fails.append("the bare-dash refusal did not name biome: %s" % e)
    # #1449: a guarded parser that could not read a row has to say so, and say WHICH kind.
    # A row the tail guard alone refused (a column this regex has not met) and a row the
    # pattern has no arm for at all are different bugs with different fixes.
    named = guarded_unread_diag("orbit", "[orbitlog]", ORBIT_RE,
                                [good_orbit_row, good_orbit_row + " NewestColumn=1.0"],
                                1, [])
    if len(named) != 1 or "NewestColumn" not in named[0] or "tail guard" not in named[0]:
        fails.append("guarded_unread_diag() did not name the row only the tail guard "
                     "refused: %r" % (named,))
    named = guarded_unread_diag("orbit", "[orbitlog]", ORBIT_RE,
                               [good_orbit_row, "[orbitlog] t=1.0s nope"], 1, [])
    if len(named) != 1 or "no arm" not in named[0]:
        fails.append("guarded_unread_diag() missed or mislabelled a row of a shape it has "
                     "no arm for: %r" % (named,))
    # #1475: a negative exit code is a signal. "exit code -11" alone cannot tell a teardown
    # race from the OOM killer, and a busy sweep makes both plausible.
    if exit_code_note(-11) != "-11 (SIGSEGV)" or exit_code_note(7) != "7":
        fails.append("a signalled exit stopped naming its signal: %r / %r"
                     % (exit_code_note(-11), exit_code_note(7)))
    if "SIG" not in exit_code_note(-signal.SIGKILL):
        fails.append("exit_code_note() lost the signal name for SIGKILL")
    # The row #408 already named for inf/nan must not be named twice, and the counts in the
    # line are the parser's read/offer figures, not the refusal count.
    bad_nan = good_orbit_row.replace(" r=727500 m", " r=-nan m")
    if guarded_unread_diag("orbit", "[orbitlog]", ORBIT_RE, [good_orbit_row, bad_nan],
                           1, [bad_nan]):
        fails.append("guarded_unread_diag() named an inf/nan row a second time")
    if guarded_unread_diag("drag", "[drag]", DRAG_RE, [good_drag_row], 1, []):
        fails.append("guarded_unread_diag() double-named a STRICT_ROW_TAGS parser")
    # The fixture builds its own unguarded parser: which tags take the guard is a per-tag
    # decision that moves (#1459), and this pin is about the guard being absent, not PERF.
    if guarded_unread_diag("perf", "[perf]", rowPat(r"\[perf\]\s+t=[-\d.]+s\s+.*"),
                           ["[perf] anything"], 0, []):
        fails.append("guarded_unread_diag() invented a refusal for an unguarded parser")
    # A row a SIBLING parser of the same tag reads is not unread: [force]'s header parser
    # would otherwise name every per-vector row, which is why the trio was unguarded (#1459).
    force_hdr = ('[force] t=0.0s hull="sp" vecs=42 aero=39 other=3 aeroSum '
                 'F=[+494.6 -47.8 -214.8] N tau(R/P/Y)=[+10.6 -103.1 +57.4] Nm '
                 'dF=0.000 N dTau=0.000 Nm silent=1')
    force_vec = ('[force] t=0.0s   drag (at center of pressure)           '
                 'part=(bodies_union)         arm=[+0.04 -0.07 +0.53] m '
                 'F=[+346.3 -2.8 -194.1] N |F|=397.0 tauR=-23.0 tauP=+14.3 tauY=-173.9 Nm')
    if guarded_unread_diag("forcelog", "[force]", FORCELOG_RE, [force_hdr, force_vec], 1, []):
        fails.append("guarded_unread_diag() named a [force] row its sibling parser reads")
    if len(guarded_unread_diag("forcelog", "[force]", FORCELOG_RE,
                               [force_hdr, "[force] t=0.0s nothing of any shape"], 1, [])) != 1:
        fails.append("guarded_unread_diag() stopped naming a [force] row no parser reads")
    # #1474: a latched law with nothing to point at prints a row that is the refusal, and it
    # gets its own list. Two things have to hold: the row parses, and a case naming [slew]'s
    # sample parser is not told its regex is broken when that is all the world printed.
    refuse_row = "[slew] t=1.550 mode=prograde no-target"
    if parse_slewrefuse(refuse_row) != [{"t": 1.55, "mode": "prograde", "why": "no-target"}]:
        fails.append("parse_slewrefuse() does not read the refusal row vehicle.cpp prints")
    if SLEW_RE.match(refuse_row) or KILLROT_RE.match(refuse_row) or STICK_RE.match(refuse_row):
        fails.append("a [slew] sample parser took a refusal row, so the two lists overlap")
    if not sibling_reads_any(SLEW_RE, "[slew]", [refuse_row]):
        fails.append("sibling_reads_any() missed [slew]'s refusal row for the sample parser")
    if sibling_reads_any(SLEW_RE, "[slew]", ["[slew] t=1.5 mode=prograde nope"]):
        fails.append("sibling_reads_any() invented a reader for a [slew] row nothing has")
    # #1449's review finding: a column NAMED refused= is data, not a note. The note filter
    # used to swallow every [gear] row saying why gear would not come down, which blinded
    # both #408 and the naming above to exactly the rows the gear cases assert on.
    if NOTE_WORDS.search('[gear] t=1.0s ship="gearroot" stowed=0 wheels=1 legs=0 '
                         'bearing=0 refused=no_host'):
        fails.append("NOTE_WORDS hid a [gear] row that carries a refused= column")
    for note in ('[toast] Launch refused: fuel links form a cycle',
                 '[vab] fuel link refused (a loop cannot drain): a->b',
                 '[solar] caveat: no body in this system receives any insolation',
                 '[porkchop] t=3.1s target="Mun" no-solution dep=[0,1]s tof=[60,1]s'):
        if not NOTE_WORDS.search(note):
            fails.append("NOTE_WORDS stopped matching the note %r" % note)
    # Three things have to hold at once: the finite malformed row gets a line, the inf/nan
    # row is not named twice, and a parser that is NOT all-or-nothing stays quiet about the
    # shapes it skips on purpose.
    bad_fin = good_drag_row.replace("Profile=0.30 m2", "Profile=abc m2", 1)
    bad_nan = good_drag_row.replace("q=4945.38 Pa", "q=nan Pa", 1)
    named = strict_refusal_diag("drag", "[drag]", DRAG_RE,
                                [good_drag_row, bad_fin, bad_nan], 1, [bad_nan])
    if len(named) != 1 or bad_fin not in named[0]:
        fails.append("strict_refusal_diag() did not name the refused finite [drag] row "
                     "(%r)" % (named,))
    if strict_refusal_diag("orbinfo", "[orbinfo]", ORBINFO_RE, [bad_fin], 0, []) != []:
        fails.append("strict_refusal_diag() spoke for a parser that is not all-or-nothing")
    if strict_refusal_diag("drag", "[drag]", DRAG_RE, [good_drag_row, bad_nan], 1,
                           [bad_nan]) != []:
        fails.append("strict_refusal_diag() repeated an inf/nan row #408's naming covers")
    # #1525: the all-or-nothing set is held to a case even when no CHECK names it, while every
    # other tag stays keyed to the CHECKs -- otherwise a printer change travels green.
    if not row_list_watched("drag", "[drag]", ['all(d["hs"] < 1 for d in surf)']):
        fails.append("row_list_watched() let a case off an all-or-nothing tag it never names")
    if row_list_watched("surf", "[surface]", ['all(d["hs"] < 1 for d in drag)']):
        fails.append("row_list_watched() held a case to a tag no CHECK walks")
    if named_in_checks("drag", ['rx = r"[drag] t="']):
        fails.append("named_in_checks() read a quoted string as an identifier")
    dash_orb = good_orb.replace("prg=8.48935 deg rtg=171.511 deg", "prg=- rtg=-")
    orow = parse_orbinfo(dash_orb)
    if len(orow) != 1 or orow[0]["prg"] is not None or orow[0]["rtg"] is not None:
        fails.append("parse_orbinfo did not read a dashed prg=/rtg= as None (%r)" % (orow,))
    if parse_orbinfo(good_orb)[0]["prg"] != 8.48935:
        fails.append("parse_orbinfo lost a numeric prg= while adding the dash arm")
    # #901: peri_* and period take any token, so an inf/nan row PARSES and #408's
    # dropped-row naming cannot fire. num() is what makes that state loud rather than a
    # float every comparison with which is quietly false, so both directions are pinned.
    nan_orb = (good_orb.replace("peri_asl=-596631 m", "peri_asl=nan m")
               .replace("period=565.737 s", "period=inf s"))
    nrow = parse_orbinfo(nan_orb)
    if len(nrow) != 1:
        fails.append("an [orbinfo] line carrying peri_asl=nan stopped parsing")
    elif nrow[0]["peri_asl"] is not None or nrow[0]["period"] is not None:
        fails.append("an [orbinfo] inf/nan token parsed as a float instead of None")
    if parse_orbinfo(good_orb)[0]["peri_asl"] != -596631.0:
        fails.append("num() lost a finite [orbinfo] peri_asl")
    # The shared helper has to answer the same way for the strict parsers, where an
    # absent group is the ordinary absence (#894, #405).
    if num(None) is not None or num("-") is not None or num("1.5e+05") != 150000.0:
        fails.append("num() mishandled an absent, dashed or finite token")
    # #659's net= column. The arm is STRICT, unlike [ascent]'s dashed pair, because this
    # figure has no "no value" state to spell: powerTick always pays a number. A row that
    # lost the field, or ever grew a dash, drops out and #408 names it.
    good_power = ('[powerlog] t=5.0s ship="power_test" powered=1 gen=296.5W solar=0.0W '
                  'sunlit=1 const_draw=600.0W charge=11996.3Wh capacity=12000.0Wh '
                  'active=2475.0W prop=0.0W net=-2778.5W')
    if parse_power(good_power)[0]["net"] != -2778.5:
        fails.append("parse_power lost the #659 net= column")
    # #1605: prop= is the disc's shaft bill. It rides net=, so a parser that lost it while
    # gen=/net= survived would let a hull that pays for a propeller look like one that does not.
    if parse_power(good_power)[0]["prop"] != 0.0:
        fails.append("parse_power lost the #1605 prop= column")
    if POWER_RE.match(good_power.replace(" prop=0.0W", "")) is not None:
        fails.append("POWER_RE matched a [powerlog] row missing prop= (#1605)")
    # #1050's two columns: gen= already contains solar, so a parser that lost solar= while
    # gen= survived would let every old CHECK pass -- a case wanting the variable term would
    # read a KeyError, not a failure. Hence pins on both fields and on a row missing either.
    if parse_power(good_power)[0]["solar"] != 0.0 or parse_power(good_power)[0]["sunlit"] != 1:
        fails.append("parse_power lost the #1050 solar=/sunlit= columns")
    for label, mangled in (("missing", good_power.replace(" net=-2778.5W", "")),
                           ("dashed", good_power.replace("net=-2778.5W", "net=-")),
                           ("mangled", good_power.replace("net=-2778.5W", "net=near-2778.5W"))):
        if POWER_RE.match(mangled) is not None:
            fails.append("POWER_RE matched a [powerlog] row whose net= field is %s" % label)
    for lost in (" solar=0.0W", " sunlit=1"):
        if POWER_RE.match(good_power.replace(lost, "")) is not None:
            fails.append("POWER_RE matched a [powerlog] row missing%s (#1050)" % lost)

    # #872: the [mapbldg] row is the only observable face the map's station marks have. A
    # field renamed or reordered in the printf is caught here, in milliseconds.
    good_mb = ('[mapbldg] t=2.5s focus=Kerbin id=kerbin_station kind=orbit r=1000000 '
               'pts=64 peri_r=1000000 gate_r=1000000 pos=1000000,0,0 '
               'anchor=1000000,0,0 drawn=2')
    if MAPBLDG_RE.match(good_mb) is None:
        fails.append("the #872 pin's clean [mapbldg] line stopped matching MAPBLDG_RE")
    for lost in (" pos=1000000,0,0 anchor=1000000,0,0", " drawn=2", " peri_r=1000000",
                 " gate_r=1000000", " pts=64"):
        if MAPBLDG_RE.match(good_mb.replace(lost, "")) is not None:
            fails.append("MAPBLDG_RE matched a [mapbldg] row missing%s" % lost)
    # The row prints pos=..., with commas: a space-separated triplet would parse as one
    # field and silently drop the rest of the line.
    if MAPBLDG_RE.match(good_mb.replace("pos=1000000,0,0", "pos=1000000 0 0")) is not None:
        fails.append("MAPBLDG_RE took a space-separated pos=, so the #872 pins read noise")
    # The air-platform spelling: no anchor, no ring start (its pose is the wind law) and
    # drawn=-1 all have to survive the parse.
    air_mb = (good_mb.replace("kind=orbit", "kind=air")
              .replace("pts=64 peri_r=1000000 gate_r=1000000", "pts=0 peri_r=0 gate_r=6107800")
              .replace("anchor=1000000,0,0", "anchor=none").replace("drawn=2", "drawn=-1"))
    if MAPBLDG_RE.match(air_mb) is None:
        fails.append("the #872 air [mapbldg] spelling stopped matching MAPBLDG_RE")
    air_row = parse_mapbldg(air_mb)[0]
    if air_row["anchor"] is not None or air_row["drawn"] != -1 or air_row["pts"] != 0:
        fails.append("parse_mapbldg misread anchor=none, drawn=-1 or pts=0")
    if air_row["gate_r"] != 6107800.0 or air_row["peri_r"] != 0.0:
        fails.append("parse_mapbldg misread the gate_r/peri_r pair")

    # #873: the [relvel] row is the only face the HUD's two relative-velocity markers
    # have, and a case that walks it field by field is only as good as this row shape.
    good_rv = ('[relvel] t=2.5s target="Kerbin station" kind=station rel_spd=1762.8765 m/s '
               'tgt_v=1879.3299 m/s rel=[1120.3823 1127.0262 -763.0785]')
    if RELVEL_RE.match(good_rv) is None:
        fails.append("the #873 pin's clean [relvel] line stopped matching RELVEL_RE")
    for lost in (" kind=station", " tgt_v=1879.3299 m/s", " rel_spd=1762.8765 m/s",
                 ' target="Kerbin station"'):
        if RELVEL_RE.match(good_rv.replace(lost, "")) is not None:
            fails.append("RELVEL_RE matched a [relvel] row missing%s" % lost)
    # rel= prints a space-separated bracket (like burn= in [xferlog]); a parenthesised
    # or comma-separated triplet would parse as one field and drop the rest of the line.
    if RELVEL_RE.match(good_rv.replace(
            "rel=[1120.3823 1127.0262 -763.0785]", "rel=(1120.3823,1127.0262,-763.0785)")) is not None:
        fails.append("RELVEL_RE took a parenthesised rel=, so the #873 pins read noise")
    rv = parse_relvel(good_rv)[0]
    if (rv["kind"] != "station" or rv["rel_spd"] != 1762.8765 or rv["tgt_v"] != 1879.3299
            or rv["rel"] != (1120.3823, 1127.0262, -763.0785)):
        fails.append("parse_relvel misread kind, rel_spd, tgt_v or rel")
    # A negative dv is not a speed the printer can produce, but a parse that swallowed
    # "dv=-1" as "dv=" plus junk would hide a printf bug.
    if parse_relvel(good_rv.replace("rel_spd=1762.8765", "rel_spd=-1"))[0]["rel_spd"] != -1.0:
        fails.append("parse_relvel did not read a signed rel_spd=")

    # #1145: [tgtmark] is the only face the target mark has, and every CHECK about it
    # walks these columns, so the row shape gets the same guard [relvel] has.
    good_tm = ('[tgtmark] t=2.9s target="Kerbin station" kind=station '
               'com=[683893.562 -344590.855 643075.998] m r_f=1000000.0 m '
               'cam=[3011.252 3001.246 600248.962] m dist=765673.0 m '
               'dir=[0.889260 -0.453969 0.055934] drawn=1')
    if TGTMARK_RE.match(good_tm) is None:
        fails.append("the #1145 pin's clean [tgtmark] line stopped matching TGTMARK_RE")
    for lost in (" kind=station", ' target="Kerbin station"', " r_f=1000000.0 m",
                 " dist=765673.0 m", "com=[683893.562 -344590.855 643075.998] m",
                 " cam=[3011.252 3001.246 600248.962] m",
                 " dir=[0.889260 -0.453969 0.055934]", " drawn=1"):
        if TGTMARK_RE.match(good_tm.replace(lost, "")) is not None:
            fails.append("TGTMARK_RE matched a [tgtmark] row missing%s" % lost)
    if TGTMARK_RE.match(good_tm.replace(
            "com=[683893.562 -344590.855 643075.998]",
            "com=(683893.562,-344590.855,643075.998)")) is not None:
        fails.append("TGTMARK_RE took a parenthesised com=, so the #1145 pins read noise")
    tm = parse_tgtmark(good_tm)[0]
    if (tm["kind"] != "station" or tm["r_f"] != 1000000.0 or tm["dist"] != 765673.0
            or tm["com"] != (683893.562, -344590.855, 643075.998)
            or tm["cam"] != (3011.252, 3001.246, 600248.962)
            or tm["dir"] != (0.889260, -0.453969, 0.055934) or tm["drawn"] != 1):
        fails.append("parse_tgtmark misread kind, r_f, cam, dist, dir or drawn")
    # The skipped-draw row dashes dir rather than repeating the vector the marker
    # held last frame, so a case can tell "not placed" from "placed there".
    tm0 = parse_tgtmark(good_tm.replace(
        "dir=[0.889260 -0.453969 0.055934] drawn=1", "dir=- drawn=0"))[0]
    if tm0["dir"] is not None or tm0["drawn"] != 0:
        fails.append("the #1145 row's dashed dir= did not read as an absence")

    # #447: a row belongs to the ship that was ACTIVE when it printed, and the marker that
    # says so carries no timestamp -- line order is the only evidence. Pinned on the four
    # marker spellings, the ordering, and [mass] keeping the name its own line prints.
    log447 = "\n".join([
        good_orb.replace("t=3.9s", "t=1.0s"),
        "Active ship 2 of 8: tanker",
        good_orb.replace("t=3.9s", "t=2.0s"),
        "Removed 'racer'; active ship 1 of 7: hauler",
        good_orb.replace("t=3.9s", "t=3.0s"),
        "Removed 'hauler'; nothing left to control -- no active vessel",
        good_orb.replace("t=3.9s", "t=4.0s"),
    ])
    rows447 = parse_scoped(log447, parse_orbinfo)
    if [r.get("ship") for r in rows447] != [None, "tanker", "hauler", NO_VESSEL]:
        fails.append("the ship each [orbinfo] row belongs to is wrong: %r"
                     % [r.get("ship") for r in rows447])
    if [r["t"] for r in rows447] != [1.0, 2.0, 3.0, 4.0]:
        fails.append("parse_scoped lost the line order across ship segments")
    if [r.get("ship") for r in parse_scoped(good_orb, parse_orbinfo)] != [None]:
        fails.append("a run that never switched ships invented a handoff")
    mass_line = '[mass] t=0.333s ship="stager" parts=7 mass=3573.42 kg ' \
                 'hullmass=3573.42 kg railed=0'
    if [r.get("ship") for r in parse_scoped("Active ship 3 of 3: tanker\n" + mass_line,
                                            parse_mass)] != ["stager"]:
        fails.append("the marker overwrote the ship [mass] printed for its own row")
    if ([(s["verb"], s["name"]) for s in parse_shipswitch(log447)]
            != [("switch", "tanker"), ("removed", "hauler"),
                ("none", NO_VESSEL)]):
        fails.append("the shipswitch rows do not describe the four markers")
    if parse_shipswitch("Removed 'x' (active unchanged: (none))") != [
            {"verb": "unchanged", "name": NO_VESSEL}]:
        fails.append("'active unchanged: (none)' is the shipless game too")
    if [s["name"] for s in parse_shipswitch(
            "Removed 'x' (active unchanged: pod (2))")] != ["pod (2)"]:
        fails.append("the marker's closing paren ate a display name's own paren")
    if parse_shipswitch("[toast] Active ship: racer, warp 10x"):
        fails.append("a toast that merely names the active ship read as a handoff")

    # --ui-list gives a CHECK numeric rects; the flag tail is what says a rect is dead
    # rather than merely off-screen (#1432), partly outside its window (#1394), disabled,
    # or a readout row that cannot be clicked at all.
    ul_rows = parse_uilist("\n".join([
        "[uilist] loop=3.01s items=5",
        '[uilist] window="Windows" label="Vessel Info" rect=419,159-523,179',
        '[uilist] window="Game Debug" label="Acc:" rect=778,700-880,714 clipped',
        '[uilist] window="Settings" label="Apply DPI" rect=800,900-940,920 disabled',
        '[uilist] window="Game Debug" label="Time: 3.08" rect=778,551-880,565 text',
        '[uilist] window="Game Debug" label="Gimbal torque: 0 / 9657 N m" '
        'rect=708,594-1281,608 cut',
        # A readout row can carry anything the game prints, so the dump escapes quote,
        # backslash and newline. The label has to come back as the player reads it.
        '[uilist] window="Notes" label="Say \\"hi\\" \\\\ end" rect=10,20-30,40 text',
    ]))
    if [(r["label"], r["rect"], r["clipped"], r["cut"], r["disabled"], r["text"])
            for r in ul_rows] != [
            ("Vessel Info", (419, 159, 523, 179), False, False, False, False),
            ("Acc:", (778, 700, 880, 714), True, False, False, False),
            ("Apply DPI", (800, 900, 940, 920), False, False, True, False),
            ("Time: 3.08", (778, 551, 880, 565), False, False, False, True),
            ("Gimbal torque: 0 / 9657 N m", (708, 594, 1281, 608),
             False, True, False, False),
            ('Say "hi" \\ end', (10, 20, 30, 40), False, False, False, True)]:
        fails.append("the [uilist] rows are not what the dump printed: %r"
                     % (ul_rows,))
    try:
        parse_uilist('[uilist] loop=1.00s items=2\n'
                     '[uilist] window="W" label="L" rect=nowhere\n')
        fails.append("a dump declaring 2 items and printing rows that did not parse "
                     "did not raise")
    except ValueError:
        pass
    # The other side of that raise: a frame whose registered items are all unlabelled
    # decorations prints a header and no rows. That is a scene, not a format break.
    try:
        if parse_uilist('[uilist] loop=1.00s items=3\n') != []:
            fails.append("a rowless uilist dump returned rows")
    except ValueError as e:
        fails.append("a rowless uilist dump raised %s" % (e,))

    # #860: the game reports every scripted UI action. Two ways that hid a run that never
    # did the thing the CHECKs weigh: an action the game never reported at all, and a
    # FAILED line the case did not ask for. The opt-in is an EXPECT of the line.
    ui_log = "\n".join([
        '[uiclick] loop=1.01s path="Game Debug/Load e2e fixture saves" '
        'window="Game Debug" label="Load e2e fixture saves" at=870,508 pressed',
        '[uiclick] loop=3.03s path="Save/Load/##filter" window="Save/Load" '
        'label="##filter" at=960,463 pressed',
        '[uitype] loop=3.04s path="Save/Load/##filter" typed="save_eva_ground"',
        '[uiclick] loop=6.52s path="Settings/Apply DPI" FAILED disabled (the '
        'widget is greyed out)',
    ])
    ui_clicks, ui_types, ui_scrolls = parse_ui_actions(ui_log)
    if [(r["path"], r["ok"]) for r in ui_clicks] != [
            ("Game Debug/Load e2e fixture saves", True),
            ("Save/Load/##filter", True), ("Settings/Apply DPI", False)]:
        fails.append("the [uiclick] rows are not the three the log printed")
    if len(ui_types) != 1 or ui_types[0]["ok"] is not True:
        fails.append("the [uitype] echo is not a row")
    if ui_scrolls:
        fails.append("the log has no [uiscroll] line")
    if ui_clicks[0].get("window") != "Game Debug" or ui_clicks[0].get("at") != (870, 508):
        fails.append("a landed click lost the window/label/rect it reported")
    if not (ui_clicks[2]["why"] or "").startswith("disabled"):
        fails.append("a refusal lost its reason: %r" % (ui_clicks[2]["why"],))
    ui_args = shlex.split(
        '--ui-click 1000,"Game Debug/Load e2e fixture saves" '
        '--ui-click 2500,"fixtures" '
        '--ui-type 3000,"Save/Load/##filter",save_eva_ground '
        '--ui-click 6500,"Settings/Apply DPI"')
    ui_specs = ui_actions(ui_args)
    if [p for _f, _t, p in ui_specs] != ["Game Debug/Load e2e fixture saves",
                                         "fixtures", "Save/Load/##filter",
                                         "Settings/Apply DPI"]:
        fails.append("the scheduled UI actions were not read off ARGS: %r"
                     % (ui_specs,))
    # A label that holds a comma is the trap: cli.cpp splits a CLICK's path to the end of
    # the value and a SCROLL's TARGET at the LAST comma (#1170).
    comma_specs = ui_actions(shlex.split(
        '--ui-click 4300,"Capsule (2m, cylinder)##capsule_cyl_r1h2" '
        '--ui-scroll 4500,"Save/Load,slot 1",3 '
        '--ui-type 4700,"##newgame_name",my,game'))
    if [(t, p) for _f, t, p in comma_specs] != [
            ("uiclick", "Capsule (2m, cylinder)##capsule_cyl_r1h2"),
            ("uiscroll", "Save/Load,slot 1"),
            ("uitype", "##newgame_name")]:
        fails.append("a comma-bearing UI path was mis-split: %r" % (comma_specs,))
    all_rows = ui_clicks + ui_types + ui_scrolls
    pinned = ['path="Settings/Apply DPI" FAILED disabled']
    if ui_action_gaps(ui_specs, all_rows, pinned) != (
            [("--ui-click", "uiclick", "fixtures")], []):
        fails.append("a click the game never reported is not named: %r"
                     % (ui_action_gaps(ui_specs, all_rows, pinned)[0],))
    # --ui-focus reports the same two unreal halves in a row shape of its own: the aim prints
    # "-> x,y" when it found a pixel a click can reach and FAILED when it did not (since
    # #1132, that includes every pixel standing under an imgui window).
    focus_rows = parse_ui_focus(
        "[uifocus] 'skiff_trim/pod' -> 960,540\n"
        "[uifocus] 'tanker/engine_1' FAILED every pixel the spiral tried that "
        "picks it stands under the Staging window\n"
        "[uifocus] 'racer/pod' re-aim FAILED not clickable from this camera angle")
    if [(r["path"], r["ok"]) for r in focus_rows] != [
            ("skiff_trim/pod", True), ("tanker/engine_1", False),
            ("racer/pod", False)]:
        fails.append("the [uifocus] rows are not the three the log printed: %r"
                     % (focus_rows,))
    if ui_actions(shlex.split("--ui-focus 2000,skiff_trim/pod")) != [
            ("--ui-focus", "uifocus", "skiff_trim/pod")]:
        fails.append("a scheduled --ui-focus was not read off ARGS")
    focus_missed, focus_refused = ui_action_gaps(
        ui_actions(shlex.split("--ui-focus 1000,skiff_trim/pod "
                               "--ui-focus 2000,tanker/engine_1")),
        focus_rows, ["'tanker/engine_1' FAILED"])
    if focus_missed or [r["path"] for r in focus_refused] != ["racer/pod"]:
        fails.append("an unpinned aim refusal is not named: %r / %r"
                     % (focus_missed, focus_refused))
    missed, refused = ui_action_gaps(ui_specs, all_rows, [])
    if len(refused) != 1 or refused[0]["path"] != "Settings/Apply DPI":
        fails.append("a FAILED line with no EXPECT behind it is not named: %r"
                     % ([r["path"] for r in refused],))
    if ui_action_gaps(ui_specs, all_rows, pinned)[1]:
        fails.append("an EXPECTed refusal still reddened the case")

    # EXPECT/FORBID are substring tests, so a line written as a regex is a DEAD pin. Refusing
    # it at parse time is only worth anything if the refusal itself is pinned: the shapes
    # that must be refused, and the literals that must NOT be (real stdout that merely looks
    # like a pattern, which a guard that reddens gets switched off rather than obeyed).
    for want_refused, expect_txt, forbid_txt in (
            (True, "", r"ground lag\s+0\.000 rad"),
            (True, "", "lag_tau=[0-9]"),
            (True, r"Loaded game from (\w+)", ""),
            (False, "", "lag=0.0000"),
            (False, "Loaded game from e2e/fixtures/save_name_clash (active: Ash) [v0]",
             "temp_ramp=[0.00 0.00]")):
        try:
            check_literal_shapes([expect_txt] if expect_txt else [],
                                 [forbid_txt] if forbid_txt else [],
                                 "self_test_case.txt")
            if want_refused:
                fails.append("regex-shaped FORBID %r was accepted" % (forbid_txt,))
        except ValueError:
            if not want_refused:
                fails.append("literal %r was refused as regex-shaped"
                             % (forbid_txt or expect_txt,))
    # The CHECK namespace (#910), in both directions. The ordering trio has to be there --
    # and the empty __builtins__ that makes CHECK_BUILTINS an ALLOWLIST has to stay empty,
    # because a "helpful" widening turns every case file into a script that can read the repo.
    for expr, want in (('tuple(sorted(r["n"] for r in rows))', (1, 2, 3)),
                       ('[i for i in range(len(rows))]', [0, 1, 2]),
                       ('sum(sum(t) for t in zip(range(3), range(3)))', 6)):
        try:
            got = eval(expr, dict(CHECK_BUILTINS, __builtins__={},
                                  rows=[{"n": 3}, {"n": 1}, {"n": 2}]))
            if got != want:
                fails.append("CHECK namespace %r gave %r, want %r"
                             % (expr, got, want))
        except Exception as e:
            fails.append("CHECK namespace cannot evaluate %r: %s" % (expr, e))
    for barred in ("open", "exec", "eval", "compile", "__import__", "globals",
                   "vars", "dir", "getattr", "input"):
        try:
            eval(barred, dict(CHECK_BUILTINS, __builtins__={}))
            fails.append("CHECK namespace lets a case reach %r" % barred)
        except NameError:
            pass
    # The default FORBID list, pinned so a case author cannot assume "error:" is in
    # it -- a clean boot refusal prints that on purpose, and a case wanting it says
    # so itself (#1429). Moving the list means moving the three lines below too.
    if sorted(DEFAULT_FORBID) != sorted(["GL_", "Segmentation", "Assertion",
                                         "terminate called", "Error compiling shader",
                                         "Error linking shader program"]):
        fails.append("DEFAULT_FORBID changed: %r -- a case author reading the case "
                     "format docs needs to meet that change here too" % (DEFAULT_FORBID,))
    # A selector is an intent (#1061). Temp files rather than the real battery, so this pin
    # cannot be satisfied or broken by what e2e/cases happens to hold today.
    with tempfile.TemporaryDirectory() as d:
        real = os.path.join(d, "flight", "05-real-thing.txt")
        os.makedirs(os.path.dirname(real))
        with open(real, "w", encoding="utf-8") as f:
            f.write("\n".join(base) + "\n")
        picked, missed = select_cases([real], ["selftest", "05-real",
                                               "flight/nope", "nope-name"])
        if len(picked) != 1:
            fails.append("select_cases dropped a case its selectors matched")
        if missed != ["flight/nope", "nope-name"]:
            fails.append("select_cases missed-selector report is %r, want "
                         "['flight/nope', 'nope-name'] -- `selftest` matches "
                         "only the NAME line and must count as matched"
                         % (missed,))
        _, missed_all = select_cases([real], [])
        if missed_all:
            fails.append("no selectors produced a missed list %r" % (missed_all,))

    # #1386: a new case with no INDEX.md row reddens CI and nothing local. The shapes it
    # must name are planted here rather than trusted.
    have = ("| case | kind | pins |\n|---|---|---|\n"
            "| `flight/1-a.txt` | invariant | keeps working |\n"
            "| `flight/2-b.txt` | golden | pins 3.0 |\n")
    if index_staleness(have, have) is not None:
        fails.append("a current index reported itself stale")
    want = ("| case | kind | pins |\n|---|---|---|\n"
            "| `flight/1-a.txt` | invariant | keeps working, now at 4 degrees |\n"
            "| `flight/3-c.txt` | golden | pins 4.0 |\n")
    note = index_staleness(have, want) or ""
    for named in ("flight/3-c.txt", "flight/2-b.txt", "flight/1-a.txt"):
        if named not in note:
            fails.append("a stale index did not name %s: %r" % (named, note))
    if "totals or headings moved" not in (index_staleness(
            "| x |\n| `flight/1-a.txt` | golden | ok |\n",
            "| y |\n| `flight/1-a.txt` | golden | ok |\n") or ""):
        fails.append("a drift with every row intact went unnamed")
    # The legend rows carry backticks too; a total changing must not read as a case
    # appearing and vanishing.
    if "totals or headings moved" not in (index_staleness(
            "| `golden` | tuned numbers | 9 |\n", "| `golden` | tuned numbers | 10 |\n")
            or ""):
        fails.append("the kind legend read as case drift")
    if fails:
        for f in fails:
            print("SELF-TEST FAIL: %s" % f)
        return 1
    print("e2e runner self-test ok: dead-shape CHECKs (a trailing comma, a container, "
          "an uncalled lambda) refused at parse and eval; a CHECK whose all()/any() "
          "walked an empty input recorded as a note that cannot redden the case, while "
          "an empty TIME window reddens and names the window it missed while a filter "
          "that pairs logs or qualifies the span keeps its note, and a KNOWN-RED bed "
          "cannot read that miss as its witness (#1643); a "
          "printed row dropped because its number reads inf/nan named, and "
          "[ascent]'s dashed fields parsed as None while its nan row is named too; "
          "[surface]'s dashed angle parsed as an absence that keeps its row and the "
          "other figures on it; [attlog]'s railed= column read as the model that "
          "produced the row, and a row that lost that column refused and named; "
          "every world-scoped row stamped with the vessel that was active when it "
          "printed, in line order, and [mass]'s own ship= kept; a scripted UI action "
          "the game never reported, and a FAILED line with no EXPECT behind it, both "
          "named, and a click or scroll path that holds a comma split the way cli.cpp "
          "splits it; regex-shaped EXPECT/FORBID refused at parse while literal text "
          "containing brackets stays legal; re.search, walrus, comprehension and "
          "immediately-called lambda CHECKs accepted; CHECK failed/raised wording "
          "intact; KNOWN-RED refused without an issue, without a CHECK, and twice, "
          "and an expected red reported as its own bucket that cannot redden the "
          "exit code, while a witness that went green does; a batch selector that "
          "matches no case named and the run refused "
          "rather than a count quietly lowered; RUNS refused at one run, over the "
          "cap, twice, and as a word, and reaching the case otherwise, while "
          "compare_runs() ignores only the process's own timing and names both a "
          "world-row disagreement and a run that came back short; the CHECK "
          "allowlist carries sorted/tuple/range and still refuses "
          "open/exec/__import__; a [drag] row that misspells any of its plantable "
          "columns (nan, -nan, -inf, +0.05, a word, a column this file does not know) is "
          "refused whole rather than parsed with a hole where that column and everything "
          "after it used to be, that refusal is named to the case rather than left as a "
          "shorter row list, and the row's own dash columns still parse -- before and "
          "after a column is appended after them; the same refusal on the sixteen row "
          "shapes that now read whole or not at all (#1390's eight plus [porkchop] and "
          "[surfmap], whose unread perf column #1448 closed, plus [drainlog] and [fuel], "
          "whose catch-all tails #1459 spelled out, plus the #1682 terrain cluster's "
          "[terrain], [ground], [groundseed] and [groundhold]), each with one real row "
          "that has to keep parsing; "
          "a stale e2e/INDEX.md named by the runner that walked "
          "the cases -- case added, case gone, claim moved, totals-only, and the kind "
          "legend not mistakable for a case; the DEFAULT_FORBID set pinned, so any "
          "entry added or dropped -- above all the \"error:\" that is deliberately "
          "absent -- has to be written down there as well; a [uilist] row keeps its "
          "rect as numbers and its clipped/cut/disabled/text tail as flags, and a dump "
          "that declares items and parses none raises; a --aero-sweep CSV cell "
          "carrying -nan reads as None instead of a float that compares false to "
          "every CHECK that touches it; no row reader in the table keeps a "
          "newline-capable separator, and a [powerlog] row whose write split "
          "mid-line is refused instead of finished on the next line (#1451); a "
          "RUNS pair whose only difference is a cost column (sweep_ms=, sweep=) "
          "agrees, while a real column on that same row still names both printed "
          "figures (#1450); a sweep's load note stays silent on a quiet box and on a "
          "loaded one names a process outside e2e only when that process used more than "
          "a core -- not the load itself, since osp runs 19 threads and 6 workers can "
          "put 26 on load on a 16-core box (#1475); the sampler behind that name is "
          "proven on a spinning child process, and a parallel sweep's reds get an automatic "
          "serial re-run whose gate stays shut on a serial sweep and with nothing red, while "
          "its report keeps green, still-red, never-re-checked and dropped-by-the-"
          "runner as four different answers (#1475, #1539)")
    return 0


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("selectors", nargs="*",
                        help="case name/filename/path substring(s) to run; "
                             "omit to run the whole battery")
    parser.add_argument("--jobs", type=int, default=DEFAULT_JOBS,
                        help="max cases to run in parallel (1 = serial; "
                             "default: 2)")
    parser.add_argument("--game", default=None,
                        help="game binary to launch (default: ./osp)")
    parser.add_argument("--limit", type=float, default=None,
                        help="wall-clock ceiling per case, in seconds, "
                             "overriding every case's LIMIT (the game still "
                             "exits on its own --timeout; this only decides "
                             "when the runner kills the process tree)")
    parser.add_argument("--rerun-cap", type=int, default=SERIAL_RERUN_CAP,
                        help="how many reds a parallel sweep re-runs alone at "
                             "--jobs 1 before reporting the rest unchecked "
                             "(#1475; default: %d). Raise it to answer 'which "
                             "reds does the tree actually have?' for a whole "
                             "sweep instead of the first twelve"
                             % SERIAL_RERUN_CAP)
    parser.add_argument("--show-cmd", action="store_true",
                        help="print each case's exact command line (and the "
                             "env it differs in) before running it, so a "
                             "failure can be re-run under gdb/valgrind "
                             "without rebuilding the invocation by hand")
    parser.add_argument("--pin-steps", action="store_true",
                        help="experimental (#1475): give every case that drives input "
                             "with --sim-press/--ui-click but pins nothing a "
                             "--sim-steps budget of --timeout x --time-accel x 60 Hz, so "
                             "its presses land on fixed sim ticks instead of wall-clock "
                             "milliseconds. Measured, not adopted: pinned runs ARE "
                             "reproducible (the same verdict twice under load), but the "
                             "pinned regime is a different run -- a case that schedules "
                             "UI clicks got through 480 steps and lost the widget it was "
                             "looking for. Pin per case, with its own budget, or don't "
                             "pin it")
    parser.add_argument("--visible", action="store_true",
                        help="watch mode: run each case in a real borderless "
                             "window on the desktop (DISPLAY inherited, no "
                             "offscreen driver), serially, so you can see what "
                             "the case is doing. Verdicts are for eyeballing: "
                             "cases that pin window geometry or frame timing "
                             "can read differently than headless")
    parser.add_argument("--kind", action="append", choices=KINDS,
                        help="run only cases of this KIND (repeatable): "
                             "invariant, golden, harness or canary")
    parser.add_argument("--self-test", action="store_true",
                        help="run the runner's own pins and exit: the rules "
                             "about CHECK lines themselves, which no e2e case "
                             "can assert about (make test runs this)")
    args = parser.parse_args()
    if args.self_test:
        # Run no cases, so say so rather than exiting 0 on a selection meant to run.
        if args.selectors or args.kind:
            parser.error("--self-test runs no cases; drop the selectors")
        return self_test()
    if args.jobs < 1:
        parser.error("--jobs must be >= 1")
    if args.limit is not None and args.limit <= 0:
        parser.error("--limit must be > 0")
    global GAME, LIMIT, SHOW_CMD, PIN_STEPS, RERUN_DONE, VISIBLE
    GAME = args.game
    LIMIT = args.limit
    SHOW_CMD = args.show_cmd
    PIN_STEPS = args.pin_steps
    VISIBLE = args.visible
    if VISIBLE and args.jobs > 1:
        print("watch mode: forcing --jobs 1 so windows do not stack")
        args.jobs = 1
    if wine_for(GAME or ""):
        renderer = "wine+xvfb"
    elif VISIBLE:
        renderer = "visible-borderless"
        print("GL: visible borderless windows on the desktop (watch mode)")
    elif have_render_node():
        renderer = "egl-offscreen"
        print("GL: SDL offscreen/EGL (DRM render node present)")
    else:
        renderer = "xvfb-glx"
        print("GL: Xvfb/GLX software (no /dev/dri/renderD*)")
    commit, dirty = git_state()
    drift, holes = world_fixture_drift()
    if drift:
        print("world fixture: %s behind res/systems (utils/fixture_drift.py)" % drift)
    if holes:
        # Not drift: an overlay hole, where a case silently flies the shipped world.
        print("world fixture PROBLEM: %s" % holes)
    # Default to serial under Wine: concurrent wine+Xvfb+llvmpipe instances
    # overload a dev box and go flaky. An explicit --jobs wins.
    if args.jobs == DEFAULT_JOBS and GAME and wine_for(GAME):
        args.jobs = 1
    selectors = args.selectors

    # No selectors means the whole battery, which is what `make release` runs; the
    # wide-selection warning below tells a day-to-day runner it asked for too much.
    all_files = sorted(glob.glob(os.path.join(CASES_DIR, "**", "*.txt"),
                                 recursive=True))
    if not all_files:
        print("no case files found in %s" % CASES_DIR)
        return 1

    case_files, missed = select_cases(all_files, selectors)
    if args.kind:
        case_files = [p for p in case_files if case_kind(p) in args.kind]
    if missed:
        # A dead selector inside a batch used to just lower the count: five asked,
        # `4/4 passed`, exit 0 (#1061). Refuse the whole run, naming only the dead ones.
        print_no_match(["%r" % s for s in missed], all_files)
        return 1
    if not case_files:
        # Name every filter that contributed: with no selectors a --kind that
        # matches nothing otherwise reads as `no case matches ()`.
        asked = ["%r" % s for s in selectors]
        asked += ["--kind %s" % k for k in (args.kind or [])]
        print_no_match(asked, all_files)
        return 1

    # Cases are independent (own Xvfb display + stdout capture), so they can run
    # concurrently. Progress prints in completion order; the table stays in case order.
    started = datetime.datetime.now(datetime.timezone.utc)
    total = len(case_files)
    results = [None] * total
    if args.jobs == 1:
        for i, p in enumerate(case_files):
            results[i] = run_one(p)
            print_progress(i + 1, total, results[i])
    else:
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            fut_idx = {pool.submit(run_one, p): i for i, p in enumerate(case_files)}
            for done, fut in enumerate(as_completed(fut_idx), 1):
                i = fut_idx[fut]
                results[i] = fut.result()
                print_progress(done, total, results[i])
    finished = datetime.datetime.now(datetime.timezone.utc)

    # Persist before printing so the console can point at the artifacts.
    # A persist failure must not swallow the summary or the exit code.
    meta = {
        "started": started,
        "finished": finished,
        "commit": commit,
        "dirty": dirty,
        "renderer": renderer,
        "game": os.path.relpath(GAME or os.path.join(REPO_ROOT, "osp"), REPO_ROOT),
        "jobs": args.jobs,
        "selectors": list(args.selectors),
    }
    try:
        run_dir, history = write_run_artifacts(results, meta)
    except OSError as e:
        print("warning: run artifacts not saved: %s" % e, file=sys.stderr)
        run_dir = history = None

    # Decide the serial re-runs BEFORE printing: the load note has to know they happened,
    # and the box is quietest right after the sweep. Printing waits for the summary.
    rerun = None
    counts = verdict_counts(results)
    if should_rerun_reds(args.jobs, PEAK_LOAD, counts[2] + counts[3]):
        rerun = rerun_reds_serially(results, case_files, args.rerun_cap)
        RERUN_DONE = True

    print(format_summary(results, jobs=args.jobs))
    if run_dir is not None:
        print("logs:    %s" % run_dir)
        print("history: %s" % history)
    if rerun:
        if run_dir is not None:
            record_alone_split(run_dir, rerun)
        print(rerun_note(*rerun, cap=args.rerun_cap))
    stale = index_staleness_note()
    if stale:
        warn(stale)
    # verdict_counts(), not r[2]: a KNOWN-RED case's r[2] is True because its CHECKs went
    # red as designed; a stale witness's is False because they went green (#1330). A case
    # the runner dropped is red for the harness, and a sweep is still not green (#1539).
    return 1 if counts[2] or counts[3] else 0


if __name__ == "__main__":
    sys.exit(main())

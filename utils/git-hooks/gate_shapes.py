#!/usr/bin/env python3
"""Gate acceptance on REAL git state: scratch repo, stage one shape, run the hook.

pre-commit --self-test feeds hand-written diffs; this feeds git's own, which is
where the exemption's holes actually lived -- a `git rm`'d donor never appears on
a `+++` line, and rename/copy detection hides the added lines of a move entirely
(#1468). Seven shapes, four that must pass and three essays that must not.
"""
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
HOOK = os.path.join(HERE, "pre-commit")
REPO = os.path.join(os.path.dirname(HERE), "..", "tmp", "gate_shapes")
ESSAY = """/* The recorder keeps a ring, not a log, so a channel's extent is a scan and
   the scan is what the chart's axis asks for every frame. Two rules live
   here: the ring is oldest-first, and a seam is where the warp skipped.
   Neither is obvious from the call site, which is why the paragraph exists
   at all rather than in the header. */"""

OLD_CLUSTER = """// oldcluster.cpp
#include "a.h"
static int one = 1;   static int two = 2;   static int three = 3;
static int four = 4;  static int five = 5;  static int six = 6;
static int seven = 7; static int eight = 8; static int nine = 9;
void a(void) {}  void b(void) {}  void c(void) {}  void d(void) {}
void e(void) {}  void f(void) {}  void g2(void) {}  void h2(void) {}
""" + ESSAY + """
void z(void) {}
"""


def git(*a):
    return subprocess.run(("git",) + a, cwd=REPO, capture_output=True, text=True)


def init():
    shutil.rmtree(REPO, ignore_errors=True)
    os.makedirs(REPO)
    git("init", "-q", ".")
    write("oldcluster.cpp", OLD_CLUSTER)
    git("add", "-A")
    commit("base")


def write(path, text):
    open(os.path.join(REPO, path), "w").write(text)


def commit(msg):
    git("-c", "user.email=t@t", "-c", "user.name=t", "commit", "-qm", msg)


def verdict():
    r = subprocess.run((sys.executable, HOOK), cwd=REPO, capture_output=True, text=True)
    return r.returncode, r.stdout


CASES = []


def case(name, want_reject, stage):
    init()
    stage()
    code, out = verdict()
    rejected = code != 0
    ok = rejected == want_reject
    CASES.append((ok, name, want_reject, out.strip().splitlines()[:1]))


def s_split_into_dissimilar():
    git("rm", "-q", "oldcluster.cpp")
    write("newcluster.cpp", "// newcluster.cpp\n#include \"x.h\"\n#include \"y.h\"\n"
                            "struct Big { double m[64]; };\nvoid rd(int q) { (void)q; }\n"
                            + ESSAY + "\nvoid other(void);\n")
    git("add", "-A")


def s_move_within_one_file():
    write("one.cpp", "// one.cpp\n" + ESSAY + "\nint f(void);\nint g(void);\nint h(void);\n")
    git("add", "-A")
    commit("with essay at the top")
    write("one.cpp", "// one.cpp\nint f(void);\nint g(void);\nint h(void);\n" + ESSAY + "\n")
    git("add", "-A")


def s_rename_plus_edit():
    git("mv", "oldcluster.cpp", "renamed_home.cpp")
    with open(os.path.join(REPO, "renamed_home.cpp"), "a") as fh:
        fh.write("int extra(void);\n")
    git("add", "-A")


def s_partial_move():
    """Four of six // lines move out; the donor keeps two. A block comment cannot be
    split verbatim -- the closing */ has to move -- so this is line comments."""
    write("big.cpp", "// big.cpp\nint f(void);\n"
                     "// one\n// two\n// three\n// four\n// five\n// six\n"
                     "int g(void);\n")
    git("add", "-A")
    commit("six comment lines")
    git("rm", "-q", "big.cpp")
    write("small_home.cpp", "// small_home.cpp\nint q(void);\n"
                            "// three\n// four\n// five\n// six\nint r(void);\n")
    git("add", "-A")


def s_copy_keeps_original():
    write("holder.cpp", "// holder.cpp\nint keep(void);\n" + ESSAY + "\n")
    git("add", "-A")
    commit("essay lives here")
    write("copy.cpp", "// copy.cpp\nint other(void);\n" + ESSAY + "\nint third(void);\n")
    git("add", "-A")


def s_essay_written_fresh():
    write("fresh.cpp", "// fresh.cpp\nint other(void);\n" + ESSAY + "\nint third(void);\n")
    git("add", "-A")


def s_untouched_donor_elsewhere():
    write("holder.cpp", "// holder.cpp\nint keep(void);\n" + ESSAY + "\n")
    git("add", "-A")
    commit("essay lives here")
    write("holder.cpp", "// holder.cpp\nint keep(void);\nint now_too(void);\n" + ESSAY + "\n")
    git("add", "-A")
    write("copy.cpp", "// copy.cpp\nint other(void);\n" + ESSAY + "\nint third(void);\n")
    git("add", "-A")


case("split into a dissimilar new file (donor git rm)", False, s_split_into_dissimilar)
case("essay moved within one file", False, s_move_within_one_file)
case("git mv plus an edit", False, s_rename_plus_edit)
case("partial move: donor loses more than the gain", False, s_partial_move)
case("essay copied, original kept", True, s_copy_keeps_original)
case("essay written fresh", True, s_essay_written_fresh)
case("copy plus an unrelated edit to the holder", True, s_untouched_donor_elsewhere)

bad = 0
for ok, name, want, first in CASES:
    print(f"  {'ok ' if ok else 'BAD'}  {'reject' if want else 'accept'}  {name}")
    if not ok:
        bad += 1
print("gate shapes:", "PASS" if not bad else f"{bad} FAILED")
sys.exit(1 if bad else 0)

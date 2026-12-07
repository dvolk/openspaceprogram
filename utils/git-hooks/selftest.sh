#!/bin/sh
# Pin what the two commit gates are FOR, so a rule that stops being able to fail is noticed
# here rather than as a surprise rejection (or a silent pass) months later. Run by test-gen,
# which is what CI runs. Each shape is one commit in a scratch repo whose hooksPath is this
# directory; the shape's file content decides which gate should fire, and the expected answer
# is written next to it.

set -u
hooks=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work=$(mktemp -d) || exit 1
errf=$(mktemp) || exit 1
msgf=$(mktemp) || exit 1
trap 'rm -rf "$work" "$errf" "$msgf"' EXIT
git -C "$work" init -q .
git -C "$work" config user.email selftest@invalid
git -C "$work" config user.name selftest
git -C "$work" config core.hooksPath "$hooks"
# A gate that cannot run exits 1, which looks exactly like a correct refusal: without
# this, every "want fail" shape below could pass for the wrong reason.
python3 "$hooks/pre-commit" --self-test || { echo "gate cannot run: see above" >&2; exit 1; }
fails=0
printf 'subject\n\nbody line, short enough.\n' > "$msgf"

seqn=0
change() { seqn=$((seqn + 1)); printf 'x = %d\n' "$seqn" > "$work/add.sh"; }
# Every shape needs a staged diff, or git refuses for "nothing to commit" and the shape
# passes without the gate ever running -- which is a vacuous ok, not a pin.
shape() { # shape <expect: ok|fail> <label>
    local want=$1 label=$2 got
    git -C "$work" add -A
    if git -C "$work" commit -q -F "$msgf" 2> "$errf"; then got=ok; else got=fail; fi
    if [ "$got" = "$want" ]; then
        printf '  ok   %-52s %s\n' "$label" "$got"
    else
        printf '  FAIL %-52s want %s, got %s\n' "$label" "$want" "$got"
        sed 's/^/        /' "$errf"
        fails=$((fails + 1))
    fi
    git -C "$work" reset -q --hard
    git -C "$work" clean -qfd
}

hdr() { # hdr <n> <file>: a leading comment block of n lines, then case-ish content
    n=$1; f=$work/$2
    : > "$f"; i=1
    while [ "$i" -le "$n" ]; do printf '# header line %d\n' "$i" >> "$f"; i=$((i + 1)); done
    printf 'NAME probe\nCLAIM x\nKIND invariant\nARGS --x\nEXPECT y\n' >> "$f"
}

# ---- pre-commit: comment runs ---------------------------------------------------------

# A case header is long by design: QWEN.md allows it, so both creating one and editing it in
# the middle are allowed. This is the shape that used to be rejected as an inline essay.
hdr 5 case.txt
shape ok "5-line run creating a leading block"
python3 - "$work/case.txt" <<'EOF'
import sys
p = sys.argv[1]; L = open(p).read().split("\n")
L[1:1] = ["# inserted mid-header, five new lines", "# because the header is where the",
          "# mutation, the tolerance and the", "# blind-to line all live, and",
          "# none of them is an inline essay."]
open(p, "w").write("\n".join(L))
EOF
shape ok "5 new lines inserted mid-header"

# The same run after the file has started: that is the essay the gate exists for.
printf 'int main() {\n    return 0;\n}\n' > "$work/code.cpp"
shape ok "code.cpp seeded (no comments)"
python3 - "$work/code.cpp" <<'EOF'
import sys
p = sys.argv[1]; L = open(p).read().split("\n")
L[1:1] = ["// four lines of reasoning about", "// a return value that cannot be",
          "// anything but zero, which is", "// exactly the essay to refuse."]
open(p, "w").write("\n".join(L))
EOF
shape fail "4-line inline run in code"
python3 - "$work/code.cpp" <<'EOF'
import sys
p = sys.argv[1]; L = open(p).read().split("\n")
L[1:1] = ["// three lines is inside the limit,", "// so the gate must stay quiet here",
          "// and let the constraint through."]
open(p, "w").write("\n".join(L))
EOF
shape ok "3-line inline run in code"

# A shebang does not end a header.
printf '#!/bin/sh\n' > "$work/s.sh"
i=1; while [ "$i" -le 6 ]; do printf '# doc line %d\n' "$i" >> "$work/s.sh"; i=$((i + 1)); done
printf 'x=1\n' >> "$work/s.sh"
shape ok "shebang plus a 6-line leading block"
python3 - "$work/s.sh" <<'EOF'
import sys
p = sys.argv[1]; L = open(p).read().split("\n")
L[3:3] = ["# four more lines inside that block,", "# which is documentation the file",
          "# needs before its first command,", "# not an essay after it."]
open(p, "w").write("\n".join(L))
EOF
shape ok "4 new lines inside a shebang header"

# ---- commit-msg: subject, blank line, width -------------------------------------------

printf 'a subject that fits\n\nand a body that fits too.\n' > "$msgf"
change
shape ok "subject, blank line, short body"

python3 - "$msgf" <<'EOF'
import sys
open(sys.argv[1], "w").write("subject\n\n" + "x" * 80 + "\n")
EOF
change
shape fail "80-char body line"

python3 - "$msgf" <<'EOF'
import sys
open(sys.argv[1], "w").write("subject\nbody straight after, no blank line\n")
EOF
change
shape fail "no blank line after the subject"

# The shape that used to escape: a `#` line typed with -F is committed verbatim, so it is not
# a comment and its width counts. The subject deliberately has no `#`, so a hook that skipped
# `#` lines here would accept the commit rather than find a second reason to refuse it.
python3 - "$msgf" <<'EOF'
import sys
open(sys.argv[1], "w").write("a subject with no hash in it\n\n"
                              + "# " + "y" * 80 + "\n")
EOF
change
shape fail "80-char `#` body line from -F"

python3 - "$msgf" <<'EOF'
import sys
open(sys.argv[1], "w").write("subject from the editor\n\n"
                             "# Please enter the commit message for your changes.\n"
                             "# " + "z" * 90 + "\n")
EOF
change
shape ok "80-char template line on the editor path"

if [ "$fails" -ne 0 ]; then
    echo "git-hook self-test FAILED: $fails shape(s) answered wrong" >&2
    exit 1
fi
echo "git-hook self-test ok: leading blocks (incl. mid-header and shebang) allowed, inline"
echo "  4-line runs refused, 3-line runs allowed; subject/blank/width enforced, an 80-char #"
echo "  line refused when typed and allowed only on the editor path"
exit 0

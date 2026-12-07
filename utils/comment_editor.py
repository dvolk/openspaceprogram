#!/usr/bin/env python3
"""A browser workbench for trimming source comments by hand, one at a time.

    python3 utils/comment_editor.py              # serves http://127.0.0.1:5000
    python3 utils/comment_editor.py --self-test  # round-trip pins, needs only pygments

Three panes: the file with its comments highlighted, an editor holding only the comment
text (Save splices it back into the source, Delete removes it, one-level Undo), and a
prompt box that sends one comment to a llama.cpp server (--llm-url, default
http://localhost:8080) for a lazy trim. The response is reviewed before it is used.

Needs flask and pygments:  python3 -m pip install --user flask pygments
(on a PEP 668 "externally managed" python add --break-system-packages).

Comment spans come from the pre-commit gate's own lexer (utils/git-hooks/pre-commit,
imported below), so the two agree on language and spans; shebangs are gated but not
editable here. A run of whole-line // comments is one editable unit; a trailing
comment is its own unit and stays on one line. Writes are atomic, refused when the
file changed on disk since it was loaded, and reports/, e2e/fixtures/, docs/ and
vendored trees are read-only here (QWEN.md).
"""

import argparse
import bisect
import hashlib
import importlib.machinery
import importlib.util
import json
import os
import re
import subprocess
import sys
import threading
import traceback
import urllib.error
import urllib.request
from collections import OrderedDict

try:
    from pygments.token import Comment
except ImportError:
    sys.stderr.write("needs pygments: python3 -m pip install --user pygments\n")
    raise SystemExit(1)

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.realpath(os.path.dirname(HERE))

# The gate already names the lexers pygments guesses wrong (#1460: it reads our .fs
# fragment shaders as Forth). Import it rather than keep a second copy of that table.
_gate_loader = importlib.machinery.SourceFileLoader(
    "comment_gate", os.path.join(HERE, "git-hooks", "pre-commit"))
_gate = importlib.util.module_from_spec(
    importlib.util.spec_from_loader("comment_gate", _gate_loader))
_gate_loader.exec_module(_gate)
lexer_for = _gate.lexer_for

# Immutable or other people's bytes: browsing is fine, splicing is not.
BLOCKED_WRITE = ("reports/", "e2e/fixtures/", "middleware/", "utils/rss/",
                 "utils/doc/third-party/", "staging/", "docs/")
LIST_EXT = {".cpp", ".h", ".hpp", ".cc", ".cxx", ".c", ".py", ".sh", ".bash",
            ".vs", ".fs", ".vert", ".frag", ".geom", ".comp", ".glsl",
            ".cmake", ".mk"}

MARKER_RE = re.compile(r"^(/{2,}|#+)([!<>]{0,2})( ?)(.*)$")


def is_comment(tok):
    # Preproc/Hashbang are directives, not prose; String.Doc never reaches Comment.
    return tok in Comment.Single or tok in Comment.Multiline or tok in Comment.Special


def line_starts(text):
    out = [0]
    pos = text.find("\n")
    while pos >= 0:
        out.append(pos + 1)
        pos = text.find("\n", pos + 1)
    return out


def block_flat(interior):
    """Dedent a /* */ interior for editing, plus the style needed to rebuild it.
    The opening separator, continuation indent and closing placement are not text."""
    interior = interior.replace("\r\n", "\n")
    lines = interior.split("\n")
    first = lines[0]
    lead = first[:len(first) - len(first.lstrip(" \t"))]
    first_text = first.strip()
    rest = lines[1:]
    tail = []
    while rest and not rest[-1].strip():
        tail.insert(0, rest.pop())
    indents = [l[:len(l) - len(l.lstrip(" \t"))] for l in rest if l.strip()]
    cont = os.path.commonprefix(indents) if indents else ""
    flat_rest = []
    for l in rest:
        cut = l[:len(cont)]
        flat_rest.append((l[len(cont):] if cut.strip() == "" else l.lstrip(" \t")).rstrip())
    if first_text:
        flat = first_text + ("\n" + "\n".join(flat_rest) if flat_rest else "")
    else:
        flat = "\n".join(flat_rest)
    last = rest[-1] if rest else first
    suffix = last[len(last.rstrip()):]
    if tail:
        suffix += "\n" + "\n".join(tail)
    return flat, {"lead": lead, "cont": cont, "suffix": suffix, "first": bool(first_text)}


def extract(text, lexer):
    """Comment units in source order: what the editor shows as one editable text."""
    starts = line_starts(text)
    # A // comment at EOF without a final newline is not a token to some lexers; the
    # appended newline is stripped off every span below, so offsets stay the file's.
    lexed = text + "\n" if text and not text.endswith("\n") else text
    units = []
    for idx, tok, val in lexer.get_tokens_unprocessed(lexed):
        if not is_comment(tok):
            continue
        end = idx + len(val)
        body = val
        while body and body[-1] in "\r\n":
            body = body[:-1]
            end -= 1
        if not body:
            continue
        assert idx < end <= len(text)
        line0 = bisect.bisect_right(starts, idx) - 1
        line1 = bisect.bisect_right(starts, end - 1) - 1
        standalone = not text[starts[line0]:idx].lstrip("\ufeff").strip()
        unit = dict(start=idx, end=end, line0=line0, line1=line1,
                    standalone=standalone, prefixes=None)
        if tok in Comment.Multiline:
            if not (body.startswith("/*") and body.endswith("*/")):
                unit.update(kind="raw", text=body)
            else:
                line_end = starts[line1 + 1] if line1 + 1 < len(starts) else len(text)
                unit["standalone"] = standalone and not text[end:line_end].strip()
                flat, style = block_flat(body[2:-2])
                style["open_indent"] = text[starts[line0]:idx].lstrip("\ufeff") \
                    if standalone else ""
                unit.update(kind="block", text=flat, block=style)
        elif "\n" in body or body.endswith("\\"):
            # Backslash-continued // comment. With CRLF the lexer stops at the \r, so
            # walk the continuation lines here; re-wrapping could turn prose into code.
            stop, last = end, line1
            while last + 1 < len(starts) and \
                    text[starts[last]:starts[last + 1]].rstrip("\r\n").endswith("\\"):
                last += 1
                stop = starts[last + 1] if last + 1 < len(starts) else len(text)
            while stop > idx and text[stop - 1] in "\r\n":
                stop -= 1
            unit.update(kind="raw", text=text[idx:stop], end=stop, line1=last)
        else:
            m = MARKER_RE.match(body)
            if m is None:
                unit.update(kind="raw", text=body)
            else:
                marker, deco, sep, rest = m.groups()
                # Indent is a separate Text token to the lexer; take it from the source.
                indent = text[starts[line0]:idx] if standalone else ""
                prev = units[-1] if units else None
                if standalone and prev and prev["kind"] == "lines" \
                        and prev["line1"] == line0 - 1:
                    prev["end"], prev["line1"] = end, line1
                    prev["prefixes"].append((indent, marker, deco, sep))
                    prev["texts"].append(rest)
                    prev["text"] = "\n".join(prev["texts"])
                    continue
                kind = "lines" if standalone else "trailing"
                unit.update(kind=kind, prefixes=[(indent, marker, deco, sep)],
                            texts=[rest], text=rest)
        units.append(unit)
    for u in units:
        u.pop("texts", None)
        u["words"] = len(u["text"].split())
    return units


def render(unit, text, eol):
    """Source for an edited unit. The splice starts AT the marker, so the first
    rendered line carries no indent -- the source already holds it."""
    kind = unit["kind"]
    if kind == "block":
        st = unit["block"]
        # An edit reflows continuation under the first text char, off the opening's
        # indent; an unchanged save preserves the file's own style byte for byte.
        changed = text.replace("\r\n", "\n") != unit["text"]
        cont = st["open_indent"] + " " * (2 + len(st["lead"])) \
            if changed and st["first"] and unit["standalone"] else st["cont"]
        lines = text.replace("\r\n", "\n").split("\n")
        if st["first"]:
            out = "/*" + st["lead"] + lines[0].strip()
            rest = lines[1:]
        else:
            out = "/*" + st["lead"]
            rest = lines
        for l in rest:
            l = l.rstrip()
            out += "\n" + (cont + l if l else "")
        return (out + st["suffix"] + "*/").replace("\n", eol)
    if kind == "raw":
        return text.replace("\r\n", "\n").replace("\n", eol).rstrip("\r\n")
    if kind == "trailing":
        flat = " ".join(p.strip() for p in text.split("\n") if p.strip())
        _, marker, deco, sep = unit["prefixes"][0]
        return marker + deco + (sep if flat else "") + flat
    lines = text.split("\n")
    prefixes = unit["prefixes"]
    if len(lines) != len(prefixes):
        prefixes = [prefixes[0]] * len(lines)
    out = []
    for i, ((indent, marker, deco, sep), line) in enumerate(zip(prefixes, lines)):
        line = line.rstrip()
        out.append((indent if i else "") + marker + deco + (sep if line else "") + line)
    return eol.join(out)


def delete_span(text, unit, starts):
    start, end = unit["start"], unit["end"]
    if unit["standalone"]:
        stop = starts[unit["line1"] + 1] if unit["line1"] + 1 < len(starts) else len(text)
        return text[:starts[unit["line0"]]] + text[stop:]
    before, after = text[:start], text[end:]
    if not after or after[0] in "\r\n":
        return before.rstrip(" \t") + after
    if not before[starts[unit["line0"]]:].strip():
        return before + after.lstrip(" \t")  # comment led the line; keep the indent
    if before[-1:] in (" ", "\t") and after[:1] in (" ", "\t"):
        return before.rstrip(" \t") + " " + after.lstrip(" \t")
    # A comment IS whitespace: deleting a tight one must not fuse tokens (int/*c*/x).
    return before + " " + after.lstrip(" \t")


def apply_edit(text, unit, new_text):
    """Splice an edited comment into the source; empty text deletes the comment."""
    assert unit["start"] < unit["end"] <= len(text)
    if not new_text.strip():
        return delete_span(text, unit, line_starts(text))
    if unit["kind"] == "block" and "*/" in new_text:
        raise ValueError("block comment text cannot contain */")
    if unit["kind"] == "raw" and any(
            not l.endswith("\\") for l in new_text.split("\n")[:-1]):
        raise ValueError("every line of a continued comment but the last must end with \\")
    eol = "\r\n" if "\r\n" in text else "\n"
    return text[:unit["start"]] + render(unit, new_text, eol) + text[unit["end"]:]


def selftest():
    fails, total = [], 0

    def eq(name, got, want):
        nonlocal total
        total += 1
        if got != want:
            fails.append(name)
            print("FAIL %s\n  got:  %r\n  want: %r" % (name, got, want))

    cpp = lexer_for("t.cpp", "")
    py = lexer_for("t.py", "")

    src = "int f();\n// alpha beta\n// gamma\nint g();\n"
    us = extract(src, cpp)
    eq("run is one unit", len(us), 1)
    eq("run text", us[0]["text"], "alpha beta\ngamma")
    eq("trim keeps marker", apply_edit(src, us[0], "alpha"),
       "int f();\n// alpha\nint g();\n")
    eq("grow reuses first prefix", apply_edit(src, us[0], "a\nb\nc"),
       "int f();\n// a\n// b\n// c\nint g();\n")
    eq("delete run", apply_edit(src, us[0], ""), "int f();\nint g();\n")
    eq("unchanged save is a no-op", apply_edit(src, us[0], us[0]["text"]), src)

    src = "// a\n    // b\n"
    us = extract(src, cpp)
    eq("per-line indent kept", apply_edit(src, us[0], "x\ny"), "// x\n    // y\n")

    src = "int x;  // note one\n"
    us = extract(src, cpp)
    eq("trailing kind", us[0]["kind"], "trailing")
    eq("trailing trim", apply_edit(src, us[0], "note"), "int x;  // note\n")
    eq("trailing flattens", apply_edit(src, us[0], "a\nb"), "int x;  // a b\n")
    eq("trailing delete", apply_edit(src, us[0], ""), "int x;\n")

    eq("EOF no newline", apply_edit("int x; // c", extract("int x; // c", cpp)[0], ""),
       "int x;")
    eq("comment-only file", apply_edit("// only", extract("// only", cpp)[0], ""), "")

    src = "int /* why */ x;\n"
    us = extract(src, cpp)
    eq("block text", us[0]["text"], "why")
    eq("inline block delete joins", apply_edit(src, us[0], ""), "int x;\n")
    eq("tight block delete keeps tokens apart",
       apply_edit("a/*c*/b\n", extract("a/*c*/b\n", cpp)[0], ""), "a b\n")
    eq("tight digit block delete",
       apply_edit("1/*c*/2;\n", extract("1/*c*/2;\n", cpp)[0], ""), "1 2;\n")
    eq("leading indent kept", apply_edit("int f();\n   /* c */ int x;\n",
                                         extract("int f();\n   /* c */ int x;\n", cpp)[0], ""),
       "int f();\n   int x;\n")

    src = "int f();\n/* one\n   two */\nint g();\n"
    us = extract(src, cpp)
    eq("standalone block", us[0]["standalone"], True)
    eq("block delete removes lines", apply_edit(src, us[0], ""), "int f();\nint g();\n")
    eq("block interior edit", apply_edit(src, us[0], " short "),
       "int f();\n/* short */\nint g();\n")

    src = "def f():\n    # one\n    # two\n    return 1\n"
    us = extract(src, py)
    eq("python run", len(us), 1)
    eq("python trim", apply_edit(src, us[0], "one"), "def f():\n    # one\n    return 1\n")

    src = "/// doc line\nint f();\n"
    eq("doc marker kept", apply_edit(src, extract(src, cpp)[0], "short"),
       "/// short\nint f();\n")

    eq("preproc is not a comment", len(extract("#include <x>\n// c\n", cpp)), 1)
    eq("string is not a comment", len(extract('const char* s = "// no";\n', cpp)), 0)
    eq("hashbang is not editable", len(extract("#!/bin/sh\n# c\n", lexer_for("t.sh", "#!/bin/sh\n"))), 1)

    src = "int x;\r\n// c\r\n"
    eq("crlf delete", apply_edit(src, extract(src, cpp)[0], ""), "int x;\r\n")

    src = "int x; // a \\\n b\n"
    us = extract(src, cpp)
    eq("continuation is raw", us[0]["kind"], "raw")
    eq("continuation delete", apply_edit(src, us[0], ""), "int x;\n")

    src = "int x; // a \\\r\n b\r\nint y;\r\n"
    us = extract(src, cpp)
    eq("crlf continuation is raw", us[0]["kind"], "raw")
    eq("crlf continuation delete", apply_edit(src, us[0], ""), "int x;\r\nint y;\r\n")

    src = "\ufeff// bom comment\nint x;\n"
    us = extract(src, cpp)
    eq("bom comment is a run", us[0]["kind"], "lines")
    eq("bom delete", apply_edit(src, us[0], ""), "int x;\n")

    src = "/* one\r\n two */\r\nint x;\r\n"
    us = extract(src, cpp)
    eq("crlf block unchanged save is a no-op",
       apply_edit(src, us[0], "one\ntwo"), src)

    src = ("    /* Asteroid rails are BACKGROUND: drawn first and a shade closer\n"
           "       to the canvas -- same-width lines drawn last read as gaps. */\n")
    us = extract(src, cpp)
    eq("block dedented", us[0]["text"],
       "Asteroid rails are BACKGROUND: drawn first and a shade closer\n"
       "to the canvas -- same-width lines drawn last read as gaps.")
    eq("block rebuild is a no-op", apply_edit(src, us[0], us[0]["text"]), src)
    eq("block reindent on edit", apply_edit(src, us[0], "short\nmore"),
       "    /* short\n       more */\n")

    src = "/*\n * text\n */\n"
    eq("star block round-trip", apply_edit(src, extract(src, cpp)[0],
                                           extract(src, cpp)[0]["text"]), src)
    src = "/* text\n   */\n"
    eq("closing style kept", apply_edit(src, extract(src, cpp)[0], "text"), src)

    src = "    /* a\n b */\n"
    eq("misaligned continuation heals", apply_edit(src, extract(src, cpp)[0], "x\ny"),
       "    /* x\n       y */\n")
    src = "int /* a\n   b */ x;\n"
    eq("inline block keeps its cont", apply_edit(src, extract(src, cpp)[0], "p\nq"),
       "int /* p\n   q */ x;\n")

    src = "int x; //!< member doc\n"
    us = extract(src, cpp)
    eq("doxygen deco text", us[0]["text"], "member doc")
    eq("doxygen deco kept", apply_edit(src, us[0], "short"), "int x; //!< short\n")

    def raises(fn):
        try:
            fn()
            return False
        except ValueError:
            return True

    eq("block */ rejected", raises(lambda: apply_edit(
        "/* c */\n", extract("/* c */\n", cpp)[0], "*/ evil /*")), True)
    eq("raw uncontinued rejected", raises(lambda: apply_edit(
        "int x; // a \\\n b\n", extract("int x; // a \\\n b\n", cpp)[0], "a\nb")), True)

    if fails:
        print("comment_editor self-test FAILED (%d of %d)" % (len(fails), total))
        return 1
    print("comment_editor self-test ok: %d checks" % total)
    return 0


class Stale(Exception):
    """The file on disk is not what the browser was shown."""


def resolve(path):
    if not path or "\0" in path:
        raise ValueError("bad path")
    full = os.path.realpath(os.path.join(ROOT, path))
    if not full.startswith(ROOT + os.sep):
        raise ValueError("path escapes the repo: " + path)
    if not os.path.isfile(full):
        raise ValueError("not a file: " + path)
    rel = os.path.relpath(full, ROOT)
    if rel.split(os.sep)[0] == ".git":
        raise ValueError("not editable: " + rel)
    return rel


def read_source(full):
    with open(full, "rb") as fh:
        blob = fh.read()
    try:
        return blob, blob.decode("utf-8")
    except UnicodeDecodeError:
        raise ValueError("not UTF-8 text: " + os.path.relpath(full, ROOT))


def tracked():
    out = subprocess.run(["git", "-C", ROOT, "ls-files", "-z"], capture_output=True)
    return [p for p in out.stdout.decode("utf-8", "replace").split("\0") if p]


def listable(path):
    if path.startswith(BLOCKED_WRITE):
        return False
    ext = os.path.splitext(path)[1].lower()
    return (ext in LIST_EXT or os.path.basename(path) in ("Makefile", "CMakeLists.txt")
            or path.startswith("utils/git-hooks/"))


_undo = OrderedDict()
UNDO_MAX = 32
_count_cache = {}
_write_lock = threading.Lock()
# Lexing every source file is slow; the cache makes restarts and refreshes instant
# and re-lexes only what changed. It is a cache, so losing it is harmless.
COUNTS_CACHE = os.path.join(ROOT, "tmp", "comment_editor_counts.json")


def load_counts():
    try:
        with open(COUNTS_CACHE) as fh:
            for p, (mt, sz, n, w) in json.load(fh).items():
                _count_cache[p] = ((mt, sz), (n, w))
    except (OSError, ValueError, TypeError):
        pass


def save_counts():
    try:
        os.makedirs(os.path.dirname(COUNTS_CACHE), exist_ok=True)
        tmp = COUNTS_CACHE + ".%d" % threading.get_ident()
        with open(tmp, "w") as fh:
            json.dump({p: [k[0], k[1], c[0], c[1]] for p, (k, c) in _count_cache.items()}, fh)
        os.replace(tmp, COUNTS_CACHE)
    except OSError:
        pass


def write_atomic(full, blob):
    """tmp/ + os.replace: a crash mid-write must not truncate the source (same fs)."""
    tmp = os.path.join(ROOT, "tmp", ".ce_write_%d_%d" % (os.getpid(), threading.get_ident()))
    os.makedirs(os.path.dirname(tmp), exist_ok=True)
    with open(tmp, "wb") as fh:
        fh.write(blob)
    os.chmod(tmp, os.stat(full).st_mode & 0o7777)
    os.replace(tmp, full)


def file_counts(path):
    full = os.path.join(ROOT, path)
    st = os.stat(full)
    key = (st.st_mtime_ns, st.st_size)
    hit = _count_cache.get(path)
    if hit and hit[0] == key:
        return hit[1]
    blob, text = read_source(full)
    lexer = lexer_for(path, text)
    units = extract(text, lexer) if lexer else []
    counts = (len(units), sum(u["words"] for u in units))
    _count_cache[path] = (key, counts)
    return counts


def payload(rel, blob, text):
    lexer = lexer_for(rel, text)
    sha = hashlib.sha256(blob).hexdigest()
    ent = _undo.get(rel)
    return {"path": rel, "sha": sha, "source": text,
            "comments": extract(text, lexer) if lexer else [],
            "undoable": bool(ent and ent[1] == sha),
            "writable": not rel.startswith(BLOCKED_WRITE)}


DEFAULT_PROMPT = """Trim this source-code comment for a game engine repo. Keep only what the code cannot say itself: the constraint, the trap, the non-obvious why. Cut restatements of the code, design history, and measured numbers. At most 3 lines; fewer is better. If it is already tight, return it unchanged. If it adds nothing, return exactly DELETE.
Output only the comment text: no // or # markers, no quotes, no code fences, no explanation.

Comment:
%c"""

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>comment editor</title>
<style>
* { box-sizing: border-box; }
html, body { margin: 0; height: 100%; }
body { background: #14161a; color: #d8dee9; font: 13px/1.45 ui-monospace, Menlo, Consolas, monospace; overflow: hidden; }
#app { display: grid; grid-template-columns: 280px minmax(0, 1fr) minmax(0, 1fr); grid-template-rows: minmax(0, 1fr); height: 100vh; }
aside, main { display: flex; flex-direction: column; min-width: 0; min-height: 0; border-right: 1px solid #2a2f3a; }
#edit { border-right: none; overflow-y: auto; }
.hdr { padding: 6px 10px; background: #1c1f26; border-bottom: 1px solid #2a2f3a; font-weight: 600; display: flex; justify-content: space-between; align-items: center; gap: 6px; }
.hdr span { font-weight: 400; color: #7f8ca3; }
#fileList { overflow-y: auto; flex: 1; }
.file { padding: 3px 10px; cursor: pointer; display: flex; justify-content: space-between; gap: 8px; white-space: nowrap; }
.file:hover { background: #232833; }
.file.active { background: #2c3e50; }
.count { color: #7f8ca3; flex: none; }
input, textarea, select, button { font: inherit; color: inherit; background: #10131a; border: 1px solid #333a4a; border-radius: 4px; }
input, select { padding: 3px 6px; }
textarea { width: 100%; resize: vertical; padding: 6px; }
button { padding: 3px 10px; cursor: pointer; background: #232a38; }
button:hover:not(:disabled) { background: #2e3749; }
button:disabled { opacity: .45; cursor: default; }
button.danger { background: #4a2730; }
button.primary { background: #24405c; }
.toolbar { display: flex; gap: 6px; align-items: center; padding: 6px 10px; background: #1c1f26; border-bottom: 1px solid #2a2f3a; flex-wrap: wrap; }
.toolbar span { color: #7f8ca3; }
#code { overflow: auto; flex: 1; padding: 6px 0; }
.ln { display: flex; white-space: pre; }
.no { flex: none; width: 52px; text-align: right; padding-right: 10px; color: #4a5568; user-select: none; }
.cmt { background: #33301c; color: #e5c07b; cursor: pointer; border-radius: 2px; }
.cmt.dim { opacity: .35; }
.cmt.sel { background: #4d4318; outline: 1px solid #61afef; }
#ed, #prompt { flex: 1 1 0; min-height: 60px; resize: none; }
#llmOut { flex: 1 1 0; overflow: auto; margin: 0; padding: 8px 10px; white-space: pre-wrap; color: #98c379; background: #10131a; min-height: 60px; }
.row { display: flex; gap: 6px; align-items: center; padding: 6px 10px; flex-wrap: wrap; }
.row span { color: #7f8ca3; }
#status { padding: 4px 10px; min-height: 24px; color: #7f8ca3; }
#status.err { color: #e06c75; }
#status.ok { color: #98c379; }
#fileFilter { margin: 6px 10px; }
</style></head>
<body>
<div id="app">
  <aside>
    <div class="hdr">files <button id="refreshBtn" title="rescan">&#8635;</button></div>
    <input id="fileFilter" placeholder="filter paths...">
    <div id="fileList"></div>
  </aside>
  <main>
    <div class="toolbar">
      <input id="pathOpen" size="28" placeholder="open repo path...">
      <button id="openBtn">open</button>
      <button id="prevBtn" title="previous (k)">&#8592;</button>
      <button id="nextBtn" title="next (j)">&#8594;</button>
      <span id="navInfo"></span>
      <label>min words <input id="minWords" type="number" min="0" style="width:56px"></label>
      <button id="undoBtn">undo</button>
      <span id="srcInfo"></span>
    </div>
    <div id="code"></div>
  </main>
  <aside id="edit">
    <div class="hdr">comment <span id="cInfo"></span></div>
    <textarea id="ed" spellcheck="false"></textarea>
    <div class="row">
      <span id="wc"></span>
      <button id="saveBtn" class="primary" title="Ctrl+S">Save</button>
      <button id="saveNextBtn" title="Ctrl+Shift+S">Save &amp; next</button>
      <button id="delBtn" class="danger">Delete</button>
    </div>
    <div id="status"></div>
    <div class="hdr">llm <span>{{ llm_url }}</span></div>
    <textarea id="prompt" spellcheck="false"></textarea>
    <div class="row">
      <button id="sendBtn" class="primary">Send</button>
      <button id="useBtn" disabled>Use response</button>
    </div>
    <pre id="llmOut"></pre>
  </aside>
</div>
<script>
const $ = id => document.getElementById(id);
const DEFAULT_PROMPT = __PROMPT__;
let files = [], cur = null, sel = -1, lastResponse = null;
const drafts = {};
function draftKey() { return cur && sel >= 0 ? cur.path + ':' + cur.comments[sel].start : null; }
function saveDraft() { const k = draftKey(); if (k) drafts[k] = $('ed').value; }
function clearDrafts(path) { for (const k of Object.keys(drafts)) if (k.startsWith(path + ':')) delete drafts[k]; }
function syncUseBtn() {
  const ok = lastResponse && cur && sel >= 0
    && cur.path === lastResponse.path && cur.comments[sel].start === lastResponse.start;
  $('useBtn').disabled = !ok;
}

async function api(url, opts) {
  const r = await fetch(url, opts);
  const j = await r.json();
  if (!r.ok) throw new Error(j.error || r.statusText);
  return j;
}
const post = (url, body) => api(url, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)});

function status(msg, kind) { $('status').textContent = msg; $('status').className = kind || ''; }
function esc(s) { return s.replace(/\\r/g, '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;'); }

async function loadFiles() {
  status('scanning files...');
  try { files = (await api('/api/files')).files; renderFiles(); status(''); }
  catch (e) { status(e.message, 'err'); }
}
function renderFiles() {
  const f = $('fileFilter').value.toLowerCase();
  const el = $('fileList'); el.innerHTML = '';
  for (const file of files) {
    if (f && !file.path.toLowerCase().includes(f)) continue;
    const d = document.createElement('div');
    d.className = 'file' + (cur && cur.path === file.path ? ' active' : '');
    d.textContent = file.path;
    const n = document.createElement('span');
    n.className = 'count';
    n.textContent = file.comments + 'c ' + file.words + 'w';
    d.appendChild(n);
    d.onclick = () => openFile(file.path);
    el.appendChild(d);
  }
}
function bumpCounts() {
  const f = files.find(x => cur && x.path === cur.path);
  if (f) { f.comments = cur.comments.length; f.words = cur.comments.reduce((a, c) => a + c.words, 0); }
  renderFiles();
}

async function openFile(path) {
  try {
    cur = await api('/api/file?path=' + encodeURIComponent(path));
    clearDrafts(path);
    sel = -1; lastResponse = null; $('llmOut').textContent = ''; $('useBtn').disabled = true;
    localStorage.setItem('ce.path', path);
    $('pathOpen').value = path;
    renderFiles(); renderCode();
    const list = navList();
    if (list.length) select(list[0]); else syncEditor();
    status('loaded ' + path + ' - ' + cur.comments.length + ' comments' + (cur.writable ? '' : ' (read-only area)'));
  } catch (e) {
    status(e.message, 'err');
    if (/not a file/.test(e.message)) localStorage.removeItem('ce.path');
  }
}

function renderCode() {
  if (!cur) return;
  const src = cur.source, cs = cur.comments, min = +$('minWords').value || 0;
  // Server offsets count code points, JS strings count UTF-16 units; they diverge
  // only after astral characters, so build the mapping only when one is present.
  let map = null;
  if (/[\\uD800-\\uDBFF]/.test(src)) {
    map = [0];
    for (const ch of src) map.push(map[map.length - 1] + ch.length);
  }
  const mo = p => map ? map[p] : p;
  const lines = src.split('\\n');
  const starts = [0];
  for (let i = 0; i < lines.length - 1; i++) starts.push(starts[i] + lines[i].length + 1);
  let html = '', ci = 0;
  for (let L = 0; L < lines.length; L++) {
    const ls = starts[L], le = ls + lines[L].length;
    while (ci < cs.length && mo(cs[ci].end) <= ls) ci++;
    let out = '', pos = ls, k = ci;
    while (k < cs.length && mo(cs[k].start) < le) {
      const c = cs[k];
      const a = Math.max(mo(c.start), ls), b = Math.min(mo(c.end), le);
      if (a > pos) out += esc(src.slice(pos, a));
      if (b > a) {
        const cls = 'cmt' + (k === sel ? ' sel' : '') + (c.words < min ? ' dim' : '');
        out += '<span class="' + cls + '" data-i="' + k + '">' + esc(src.slice(a, b)) + '</span>';
      }
      pos = Math.max(pos, b);
      k++;
    }
    if (pos < le) out += esc(src.slice(pos, le));
    html += '<div class="ln"><span class="no">' + (L + 1) + '</span><span>' + (out || ' ') + '</span></div>';
  }
  $('code').innerHTML = html;
}

function navList() {
  const min = +$('minWords').value || 0, out = [];
  if (cur) cur.comments.forEach((c, i) => { if (c.words >= min) out.push(i); });
  return out;
}
function select(i) {
  sel = i;
  document.querySelectorAll('.cmt.sel').forEach(s => s.classList.remove('sel'));
  const spans = document.querySelectorAll('.cmt[data-i="' + i + '"]');
  spans.forEach(s => s.classList.add('sel'));
  if (spans.length) {
    // Scroll only when the unit is (partly) out of view: clicking a visible
    // comment must not jump the pane.
    const box = $('code').getBoundingClientRect();
    const top = spans[0].getBoundingClientRect().top;
    const bot = spans[spans.length - 1].getBoundingClientRect().bottom;
    if (top < box.top || bot > box.bottom) spans[0].scrollIntoView({block: 'center'});
  }
  syncEditor();
}
function step(dir) {
  const list = navList();
  if (!list.length) return;
  let idx;
  if (dir > 0) idx = list.find(i => i > sel);
  else { const before = list.filter(i => i < sel); idx = before.length ? before[before.length - 1] : undefined; }
  if (idx === undefined) idx = dir > 0 ? list[0] : list[list.length - 1];
  select(idx);
}
function reselect(start) {
  const cs = cur.comments;
  let i = cs.findIndex(c => c.start === start);
  if (i < 0) i = cs.findIndex(c => c.start > start);
  if (i < 0) i = cs.length - 1;
  if (i >= 0) select(i);
  else { sel = -1; renderCode(); syncEditor(); }
}

function syncEditor() {
  const c = cur && sel >= 0 ? cur.comments[sel] : null;
  const k = draftKey();
  $('ed').value = c ? (k && drafts[k] !== undefined ? drafts[k] : c.text) : '';
  $('ed').disabled = !c || !cur.writable;
  const editable = c && cur.writable;
  $('saveBtn').disabled = $('saveNextBtn').disabled = $('delBtn').disabled = !editable;
  $('cInfo').textContent = c
    ? 'lines ' + (c.line0 + 1) + (c.line1 > c.line0 ? '-' + (c.line1 + 1) : '') + ' | ' + c.kind + (c.standalone ? '' : ' | inline')
    : 'no comment selected';
  $('srcInfo').textContent = cur ? cur.path + ' | ' + cur.comments.length + ' comments' : '';
  const pos = navList().indexOf(sel);
  $('navInfo').textContent = cur && sel >= 0 ? (pos >= 0 ? pos + 1 : '-') + ' / ' + navList().length : '';
  $('undoBtn').disabled = !cur || !cur.undoable;
  syncUseBtn();
  updateWc();
}
function updateWc() {
  const c = cur && sel >= 0 ? cur.comments[sel] : null;
  const v = $('ed').value.trim();
  const dirty = c && $('ed').value !== c.text ? ' *' : '';
  $('wc').textContent = c ? c.words + 'w -> ' + (v ? v.split(/\\s+/).length : 0) + 'w' + dirty : '';
}

async function save(andNext) {
  if (!cur || sel < 0 || !cur.writable) return;
  const c = cur.comments[sel], text = $('ed').value;
  try {
    cur = await post('/api/save', {path: cur.path, sha: cur.sha, start: c.start, text: text});
    clearDrafts(cur.path); renderCode(); reselect(c.start); bumpCounts();
    if (text.trim()) { status('saved'); if (andNext) step(1); }
    else status('empty text - comment deleted (undo available)');
  } catch (e) { status(e.message, 'err'); }
}
async function del() {
  if (!cur || sel < 0 || !cur.writable) return;
  const c = cur.comments[sel];
  try {
    cur = await post('/api/delete', {path: cur.path, sha: cur.sha, start: c.start});
    clearDrafts(cur.path); renderCode(); reselect(c.start); bumpCounts();
    status('deleted comment at line ' + (c.line0 + 1) + ' (undo available)');
  } catch (e) { status(e.message, 'err'); }
}
async function undo() {
  if (!cur) return;
  try {
    cur = await post('/api/undo', {path: cur.path});
    clearDrafts(cur.path); renderCode(); reselect(0); bumpCounts();
    status('undone');
  } catch (e) { status(e.message, 'err'); }
}

async function send() {
  if (!cur || sel < 0) { status('select a comment first', 'err'); return; }
  const tpl = $('prompt').value;
  if (!tpl.includes('%c')) { status('prompt has no %c - the comment would not be included', 'err'); return; }
  // The response belongs to THIS comment; a slow model invites j/k navigation
  // while it thinks, so bind it and refuse to apply it anywhere else.
  const snap = {path: cur.path, start: cur.comments[sel].start};
  const prompt = tpl.split('%c').join(cur.comments[sel].text);
  $('sendBtn').disabled = true; $('useBtn').disabled = true;
  $('llmOut').textContent = 'thinking...';
  const t0 = Date.now();
  try {
    const j = await post('/api/llm', {prompt: prompt});
    lastResponse = {text: j.text, path: snap.path, start: snap.start};
    $('llmOut').textContent = j.text;
    const secs = ((Date.now() - t0) / 1000).toFixed(1);
    const here = cur && cur.path === snap.path && sel >= 0 && cur.comments[sel].start === snap.start;
    if (j.text.trim() === 'DELETE') status('model says DELETE (' + secs + 's)' + (here ? ' - use the Delete button' : ' (for another comment)'), 'ok');
    else {
      syncUseBtn();
      status('response in ' + secs + 's - ' + (here ? 'review, then Use response' : 'for another comment; reselect it to use'), 'ok');
    }
  } catch (e) { $('llmOut').textContent = ''; lastResponse = null; status(e.message, 'err'); }
  $('sendBtn').disabled = false;
}
function useResponse() {
  if (!lastResponse || !cur || sel < 0) return;
  if (cur.path !== lastResponse.path || cur.comments[sel].start !== lastResponse.start) return;
  let t = lastResponse.text.trim();
  let lines = t.split('\\n');
  if (lines[0].startsWith('```')) {
    lines.shift();
    if (lines.length && lines[lines.length - 1].trim() === '```') lines.pop();
    t = lines.join('\\n');
  }
  const c = cur.comments[sel];
  if (c.kind === 'block') {
    if (t.startsWith('/*') && t.endsWith('*/')) t = t.slice(2, -2).trim();
  } else if (c.prefixes && c.prefixes[0]) {
    // Strip markers the model added despite instructions, of this comment's own
    // family only. '#' must be followed by a space or EOL: "#include is a C
    // directive" is prose, not a marker.
    const fam = c.prefixes[0][1][0];
    const re = fam === '/' ? /^(\\s*)\\/\\/+([!<>]{0,2}) ?/ : /^(\\s*)#+([!<>]{0,2})( |$)/;
    lines = t.split('\\n');
    const ne = lines.filter(l => l.trim());
    if (ne.length && ne.every(l => re.test(l))) t = lines.map(l => l.replace(re, '')).join('\\n');
  }
  $('ed').value = t;
  saveDraft();
  updateWc();
  $('ed').focus();
  status('response copied into the editor - review and Save');
}

$('code').addEventListener('click', e => {
  const s = e.target.closest('.cmt');
  if (s) select(+s.dataset.i);
});
$('refreshBtn').onclick = loadFiles;
$('openBtn').onclick = () => openFile($('pathOpen').value.trim());
$('pathOpen').addEventListener('keydown', e => { if (e.key === 'Enter') openFile($('pathOpen').value.trim()); });
$('fileFilter').addEventListener('input', renderFiles);
$('prevBtn').onclick = () => step(-1);
$('nextBtn').onclick = () => step(1);
$('undoBtn').onclick = undo;
$('saveBtn').onclick = () => save(false);
$('saveNextBtn').onclick = () => save(true);
$('delBtn').onclick = del;
$('sendBtn').onclick = send;
$('useBtn').onclick = useResponse;
$('ed').addEventListener('input', () => { saveDraft(); updateWc(); });
$('prompt').addEventListener('input', () => localStorage.setItem('ce.prompt', $('prompt').value));
$('minWords').addEventListener('input', () => {
  localStorage.setItem('ce.min', $('minWords').value);
  renderCode(); syncEditor();
});
document.addEventListener('keydown', e => {
  if ((e.ctrlKey || e.metaKey) && e.key === 's') { e.preventDefault(); save(e.shiftKey); return; }
  if (/^(INPUT|TEXTAREA|SELECT)$/.test(e.target.tagName)) return;
  if (e.key === 'j' || e.key === 'n') step(1);
  if (e.key === 'k' || e.key === 'p') step(-1);
});

$('prompt').value = localStorage.getItem('ce.prompt') || DEFAULT_PROMPT;
$('minWords').value = localStorage.getItem('ce.min') || 0;
loadFiles().then(() => { const p = localStorage.getItem('ce.path'); if (p) openFile(p); });
</script>
</body></html>
"""


def create_app(llm_url, llm_timeout):
    from flask import Flask, jsonify, request, render_template_string
    from werkzeug.exceptions import HTTPException

    app = Flask(__name__)
    load_counts()
    page = PAGE.replace("__PROMPT__", json.dumps(DEFAULT_PROMPT))

    @app.errorhandler(Stale)
    def on_stale(e):
        return jsonify(error=str(e)), 409

    @app.errorhandler(ValueError)
    def on_bad(e):
        return jsonify(error=str(e)), 400

    @app.errorhandler(Exception)
    def on_error(e):
        if isinstance(e, HTTPException):
            return jsonify(error=e.description), e.code
        traceback.print_exc()
        return jsonify(error=str(e)), 500

    @app.get("/")
    def index():
        return render_template_string(page, llm_url=llm_url)

    @app.get("/api/files")
    def api_files():
        out = []
        for p in tracked():
            if not listable(p):
                continue
            try:
                n, w = file_counts(p)
            except (OSError, ValueError):
                continue  # unreadable or binary: not a comment source
            out.append({"path": p, "comments": n, "words": w})
        save_counts()
        return jsonify(files=out)

    @app.get("/api/file")
    def api_file():
        rel = resolve(request.args.get("path", ""))
        blob, text = read_source(os.path.join(ROOT, rel))
        return jsonify(payload(rel, blob, text))

    def edit(delete):
        body = request.get_json()
        if not isinstance(body, dict):
            raise ValueError("expected a JSON object")
        rel = resolve(body.get("path", ""))
        if rel.startswith(BLOCKED_WRITE):
            raise ValueError("read-only here (QWEN.md): " + rel)
        full = os.path.join(ROOT, rel)
        # The lock makes read-check-write atomic: two tabs racing on one sha must
        # produce one 200 and one 409, not a lost update.
        with _write_lock:
            blob, text = read_source(full)
            if hashlib.sha256(blob).hexdigest() != body.get("sha"):
                raise Stale("file changed on disk since it was loaded - reload it")
            lexer = lexer_for(rel, text)
            units = extract(text, lexer) if lexer else []
            unit = next((u for u in units if u["start"] == body.get("start")), None)
            if unit is None:
                raise ValueError("no comment at that offset - reload the file")
            new_text = "" if delete else body.get("text", "")
            if not isinstance(new_text, str):
                raise ValueError("text must be a string")
            new = apply_edit(text, unit, new_text)
            if new == text:
                return jsonify(payload(rel, blob, text))
            new_blob = new.encode("utf-8")
            write_atomic(full, new_blob)
            _undo[rel] = (blob, hashlib.sha256(new_blob).hexdigest())
            _undo.move_to_end(rel)
            while len(_undo) > UNDO_MAX:
                _undo.popitem(last=False)
        return jsonify(payload(rel, new_blob, new))

    @app.post("/api/save")
    def api_save():
        return edit(delete=False)

    @app.post("/api/delete")
    def api_delete():
        return edit(delete=True)

    @app.post("/api/undo")
    def api_undo():
        body = request.get_json()
        if not isinstance(body, dict):
            raise ValueError("expected a JSON object")
        rel = resolve(body.get("path", ""))
        with _write_lock:
            ent = _undo.get(rel)
            if not ent:
                raise ValueError("nothing to undo for " + rel)
            full = os.path.join(ROOT, rel)
            blob, text = read_source(full)
            prev, sha_after = ent
            if hashlib.sha256(blob).hexdigest() != sha_after:
                raise Stale("file changed since the edit - undo refused")
            write_atomic(full, prev)
            del _undo[rel]
        return jsonify(payload(rel, prev, prev.decode("utf-8")))

    @app.post("/api/llm")
    def api_llm():
        body = request.get_json()
        if not isinstance(body, dict) or not isinstance(body.get("prompt", ""), str):
            raise ValueError("expected a JSON object with a string prompt")
        prompt = body.get("prompt", "")
        url = llm_url.rstrip("/") + "/v1/chat/completions"
        req_body = {"messages": [{"role": "user", "content": prompt}],
                    "temperature": 0.2, "max_tokens": 2048, "stream": False}
        req = urllib.request.Request(url, data=json.dumps(req_body).encode("utf-8"),
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=llm_timeout) as resp:
                data = json.loads(resp.read())
            text = data["choices"][0]["message"]["content"]
        except urllib.error.HTTPError as e:
            detail = e.read().decode("utf-8", "replace")[:300]
            return jsonify(error="llama.cpp HTTP %d: %s" % (e.code, detail)), 502
        except (urllib.error.URLError, OSError, ValueError, KeyError, IndexError) as e:
            return jsonify(error="llama.cpp at %s failed: %s" % (llm_url, e)), 502
        return jsonify(text=text)

    return app


def main():
    ap = argparse.ArgumentParser(description="browser workbench for trimming source comments")
    ap.add_argument("--host", default="127.0.0.1",
                    help="bind address; non-local hosts expose unauthenticated writes")
    ap.add_argument("--port", type=int, default=5000)
    ap.add_argument("--llm-url", default="http://localhost:8080")
    ap.add_argument("--llm-timeout", type=float, default=180,
                    help="seconds to wait for llama.cpp (default 180)")
    ap.add_argument("--self-test", action="store_true", help="round-trip pins, no flask needed")
    args = ap.parse_args()
    if args.self_test:
        return selftest()
    try:
        import flask  # noqa: F401
    except ImportError:
        sys.stderr.write("needs flask: python3 -m pip install --user flask\n"
                         "  (PEP 668 'externally managed' python: add --break-system-packages)\n")
        return 1
    app = create_app(args.llm_url, args.llm_timeout)
    print("comment editor: http://%s:%d  (llm: %s, repo: %s)"
          % (args.host, args.port, args.llm_url, ROOT))
    app.run(host=args.host, port=args.port, threaded=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())

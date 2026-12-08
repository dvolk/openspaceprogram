#!/usr/bin/env python3
"""Issue tracker wrapper: Gitea's REST API directly, with one JSON contract.

The name is historical. This used to wrap the `tea` CLI, and most of that
version's machinery existed only because tea is a terminal program: it printed a
rendered card instead of a payload for every write, so each write had to be
re-read to be believed; it space-joined label names that contain spaces; it took
a comment body as one argv string, under the kernel's 128 KB per-argument cap;
it hid paging behind a page clamp. Talking to /api/v1 removes all of that, and
the proof of a write is the object the server returns.

Why keep a wrapper at all: the API still has sharp edges worth standing on --
label writes need ids and separate endpoints (PATCH silently ignores label
fields on this server, measured 2026-10-27), a page is capped at 50 rows and
only X-Total-Count says so, the issue and pull request numbers share one space,
bodies are markdown that a shell will happily eat, and every answer needs to be
the same shape for a caller that is a script and not a human.

Contract:
- every subcommand prints one JSON value on stdout; every failure is
  {"error": ...} there with non-zero exit, so output can be piped freely;
- explanations that are not failures go to stderr as "note: ...", deduped and
  capped so a 450-row listing cannot bury its own answer. `show` is the one
  place a note rides in the JSON instead, under a "note" key: it is a pointer at
  a flag the caller has to know about before it can ask, and a stderr line is
  the first thing lost when stdout goes through jq;
- a write answers {"ok": true, "confirmed": bool, "wrote": bool, "per_index":
  [...], ...}. `confirmed` means the change was read back and found to be what
  was asked -- title, description text, state, labels -- not that the request was
  accepted. `wrote` says a write went out (or went out without an answer), which
  is what tells a caller that retrying could change things twice. `per_index`
  gives the same two answers per index, because a note a long sweep caps away is
  not a record. A write that is not confirmed is still an answer, not a failure:
  the exit code stays 0 and the reason is on stderr.
- a request that got no answer is never reported as "nothing happened": retrying
  a write that landed is how duplicate comments get made.

Config comes from tea's own config (~/.config/tea/config.yml: the default login
gives the server url and token, and the git remote gives owner/repo). Set
TEAWRAP_BASE and TEAWRAP_TOKEN to point it somewhere else -- tests do, at a mock
server, so a test run can never touch the real tracker. Setting only the base is
an error rather than a way to leak the configured token to another host.

Bodies and comments are MARKDOWN -- the web UI renders them, and headings,
bullets and ``` fences are what make a ticket skimmable. For anything longer
than a sentence, write the body as a markdown file and pipe it:

  utils/tea.py new --title "..." < tmp/issue.md      # or a <<'MD' heredoc

Usage:
  utils/tea.py new --title "..." [--body "..." | < body.md] [--labels a,b]
                       [--milestone m]
                       (the create answer carries the labels it just set, so
                        there is nothing to re-read)
  utils/tea.py ls [--state all|open|closed] [--keyword str] [--limit N]
                       [--all | --page N]
                       (a page is a page; --all walks them, and X-Total-Count
                        makes both the page size and the total exact. If a page
                        partway through --all fails, the issues already read are
                        still printed and the exit code is 1 -- losing nine good
                        pages over a bad tenth is how a list comes to look
                        complete and empty. --state defaults to open, and a
                        listing that is complete for its filter says how many the
                        filter hides: --all and --state all are different flags,
                        and reading 548 as if it were 1473 is what #1485 was)
  utils/tea.py show INDEX [--comments]
                       (--comments off answers "comments": null, because an empty
                        list would look like an issue nobody discussed. The count
                        the server sends with the issue turns into a "note" saying
                        how many there are and pointing at --comments. "resolution"
                        comes out of those comments too, so it is null until they
                        are asked for -- and stays null for issues closed before
                        the reason rule (#985), which never recorded one)
  utils/tea.py comment INDEX [--body "..." | < body.md]
  utils/tea.py close INDEX [INDEX...]
  utils/tea.py open INDEX [INDEX...]
                       (a repeated INDEX is written once)
  utils/tea.py edit INDEX [INDEX...] [--title ...] [--body ...]
                          [--close | --open] [--labels a,b] [--remove-labels a,b]
                          (an empty pipe is not a body; a blank --body needs
                           --allow-empty-body; several indexes are for labels
                           and state only -- --title/--body takes one; --body
                           wins over a pipe and says so, it does not swallow it)
  utils/tea.py labels            (the repo's label list, names and ids)
  utils/tea.py ci [--limit N] [--branch B] [--sha SHA] [--jobs] [--wait SECS]
                       (the workflow runs a push produced: id, branch, sha, how it
                        ended, and --jobs the jobs and steps behind it. A run answers
                        status -- whether a runner still holds it -- and conclusion,
                        which is the verdict, so "green" means done + success. --sha
                        picks the run for a commit; --wait polls (3s apart, at least
                        one interval and never past 600s) until every returned run has
                        completed, and a wait that runs out is a stderr note with the
                        current state, not an error. --jobs costs one request per run,
                        so past 10 runs it describes the newest 10 and says so)
  utils/tea.py ci-log [--run N] [--job NAME] [--step NAME] [--grep RE]
                          [--tail N] [--full]
                       (the text a job printed. --run defaults to the newest run and
                        says so on stderr; a run's jobs are listed by 'ci --jobs'.
                        --step slices one step out of the ::group:: markers, --grep
                        filters lines, and the answer is the LAST --tail matching lines
                        (60) plus how many there were -- a failure is at the end of a
                        log, and --full is there when you want the whole thing)

Labels within one name group ("Priority/") are exclusive on this server, so
`edit N --labels Priority/High` on an issue that holds Priority/Low moves the
priority rather than stacking a second one; the label that came off is said on
stderr. `--labels` and `--remove-labels` naming the same label is an error
instead of a coin flip.
"""

import argparse
import io
import json
import os
import re
import subprocess
import sys
import time
import traceback
import urllib.error
import urllib.parse
import urllib.request
import zipfile

# The network is the thing that hangs. No request is allowed to wait forever:
# a hung caller learns nothing, and on a write it cannot even tell whether the
# write happened. TEAWRAP_TIMEOUT exists so a test can watch that path instead
# of waiting half a minute for it.
HTTP_TIMEOUT = int(os.environ.get("TEAWRAP_TIMEOUT", "30"))
# Gitea's own page cap; asking for more gets 50 back and no warning.
SERVER_PAGE_CAP = 50
LS_MAX_PAGES = 200      # guards `ls --all`; 200 x 50 is far past this repo
BODY_MAX_CHARS = 1 << 20  # past this it is not an issue description (/dev/zero, ...)
CONFIG_PATH = os.path.expanduser("~/.config/tea/config.yml")


class Tracker:
    """Server url, token and repo slug, from tea's config and the git remote.

    tea's config is a small YAML document; PyYAML is used when it is installed
    and a two-level scan handles it when it is not, so the wrapper keeps working
    on a machine that has no YAML library.
    """

    def __init__(self):
        base = os.environ.get("TEAWRAP_BASE")
        token = os.environ.get("TEAWRAP_TOKEN")
        if base and not token:
            # The token in tea's config belongs to the url in tea's config. A
            # caller that redirects the wrapper at some other host -- a proxy, a
            # mirror, a test server on another name -- must say which token that
            # host gets.
            fail("TEAWRAP_BASE is set without TEAWRAP_TOKEN -- not sending the "
                 "token from the tracker config to a host it was not issued "
                 "for; set TEAWRAP_TOKEN too (a test value is fine)")
        if not base or not token:
            url, tok = self._login()
            base = base or url
            token = token or tok
        self.base = base.rstrip("/")
        self.token = token
        self.owner, self.repo = self._slug()

    @staticmethod
    def _login():
        try:
            with open(CONFIG_PATH, encoding="utf-8") as fh:
                text = fh.read()
        except OSError as e:
            fail(f"cannot read {CONFIG_PATH}: {e} -- or point TEAWRAP_BASE and "
                 f"TEAWRAP_TOKEN at a server")
        logins = _logins_from_yaml(text)
        if not logins:
            fail(f"no login in {CONFIG_PATH} -- `tea login add`, or "
                 f"TEAWRAP_BASE and TEAWRAP_TOKEN")
        login = next((l for l in logins if l.get("default")), logins[0])
        if not login.get("url") or not login.get("token"):
            fail(f"{CONFIG_PATH} login {login.get('name')!r} has no url/token")
        return login["url"], login["token"]

    @staticmethod
    def _slug():
        try:
            proc = subprocess.run(["git", "remote", "get-url", "origin"],
                                  capture_output=True, text=True, timeout=10)
        except (OSError, subprocess.SubprocessError) as e:
            # A missing git says "FileNotFoundError" in a traceback, which tells
            # the caller nothing about what to do next.
            fail(f"could not run `git remote get-url origin`: {e} -- run this "
                 f"inside the repo")
        url = proc.stdout.strip()
        # https://host/owner/repo(.git) or git@host:owner/repo(.git)
        m = re.search(r"[:/]([^/:]+)/([^/:]+?)(?:\.git)?/?$", url)
        if proc.returncode or not m:
            fail("could not read owner/repo from `git remote get-url origin` "
                 f"({url!r}) -- run this inside the repo")
        return m.group(1), m.group(2)

    def call(self, method, path, params=None, payload=None, soft=False):
        """One API call -> (status, parsed body or None, headers).

        HTTP errors come back as a value rather than an exception: several
        callers need the status and the server's message, and one place that
        formats them is one place that cannot forget the timeout caveat.

        soft=True is for a call on a path where something may already have been
        written. A request that gets no answer then returns (None, None, {}) --
        no status, so `status != 200` already covers it -- instead of ending the
        run, which would take the proof of a change that did land along with it.
        """
        url = f"{self.base}/api/v1{path}"
        if params:
            url += "?" + urllib.parse.urlencode(params)
        data = None
        headers = {"Authorization": f"token {self.token}",
                   "Accept": "application/json"}
        if payload is not None:
            data = json.dumps(payload).encode("utf-8")
            headers["Content-Type"] = "application/json"
        req = urllib.request.Request(url, data=data, headers=headers,
                                     method=method)
        try:
            with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT) as resp:
                return resp.status, _json_or_none(resp.read()), _hdr(resp.headers)
        except urllib.error.HTTPError as e:
            return e.code, _json_or_none(e.read()), _hdr(e.headers)
        except (urllib.error.URLError, TimeoutError, OSError) as e:
            # The request may already have reached Gitea, so this is "unknown",
            # never "nothing happened".
            if soft:
                return None, None, {}
            fail(f"{method} {path} got no answer ({e}) -- if that was a write it "
                 f"may have reached the server, so check before retrying it")

    def api(self, method, path, params=None, payload=None, want=(200, 201)):
        """Like call(), but anything unexpected is a hard error."""
        status, body, headers = self.call(method, path, params, payload)
        if status not in want:
            fail(f"{method} {path} -> HTTP {status}: {_why(body)}")
        return body, headers

    def raw(self, method, path, params=None, want=(200,)):
        """One API call whose answer is bytes, not JSON -- the action log
        endpoints. Same timeout and error discipline as call(); a caller that
        cannot say what it got is worse than one that fails."""
        url = f"{self.base}/api/v1{path}"
        if params:
            url += "?" + urllib.parse.urlencode(params)
        req = urllib.request.Request(url, method=method,
                                    headers={"Authorization": f"token {self.token}"})
        try:
            with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT) as resp:
                return resp.status, resp.read(), _hdr(resp.headers)
        except urllib.error.HTTPError as e:
            return e.code, e.read(), _hdr(e.headers)
        except (urllib.error.URLError, TimeoutError, OSError) as e:
            fail(f"{method} {path} got no answer ({e})")

    def repo_path(self, rest=""):
        return f"/repos/{self.owner}/{self.repo}{rest}"


def _logins_from_yaml(text):
    """The logins: list of tea's config, without assuming PyYAML exists."""
    try:
        import yaml
        data = yaml.safe_load(text) or {}
        logins = data.get("logins") or []
        return [l for l in logins if isinstance(l, dict)]
    except ImportError:
        pass
    logins, current, in_logins = [], None, False
    for line in text.splitlines():
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        indent = len(line) - len(line.lstrip())
        if indent == 0:
            in_logins = line.strip().rstrip(":") == "logins"
            continue
        if not in_logins:
            continue
        stripped = line.strip()
        if stripped.startswith("- "):
            current = {}
            logins.append(current)
            stripped = stripped[2:]
        elif current is None:
            continue
        m = re.match(r"([A-Za-z0-9_\-]+):\s*(.*)$", stripped)
        if m and current is not None:
            key, val = m.group(1), m.group(2).strip().strip('"')
            current[key] = {"true": True, "false": False, "": None,
                            "null": None}.get(val.lower(), val)
    return logins


def _json_or_none(raw):
    if not raw:
        return None
    try:
        return json.loads(raw.decode("utf-8", "replace"))
    except (json.JSONDecodeError, UnicodeDecodeError):
        return None


class _Headers(dict):
    """Response headers with a case-insensitive get. HTTP header names have no
    agreed case, and a proxy that lowercases one would otherwise turn an exact
    count into "no total" -- a silently dumber answer."""

    def get(self, name, default=None):
        return super().get(name.lower(), default)


def _hdr(msg):
    return _Headers((k.lower(), v) for k, v in (msg.items() if msg else []))


def total_count(headers):
    """X-Total-Count as an int, or None when the server did not say one -- or
    said something that is not a number. The rows are the answer; the count only
    says whether there are more of them, so a junk count is a note and not a
    reason to lose a listing already in hand."""
    raw = headers.get("X-Total-Count")
    if raw is None:
        return None
    try:
        return int(raw)
    except (TypeError, ValueError):
        note(f"the server answered X-Total-Count {raw!r}, which is not a number "
             f"-- no paging notes this time, but the rows are still the answer")
        return None


def _why(body):
    """What the server said about an error, in one line, without the body of a
    request that may have been a whole ticket."""
    if isinstance(body, dict):
        for key in ("message", "errors"):
            if body.get(key):
                return str(body[key])[:300]
    return (str(body)[:300] if body else "no message from the server")


_notes = []          # notes this run has printed, so one can be said once
_note_limit = 40     # ... and a run never says more than this many
_notes_dropped = 0


def note(msg):
    """A stderr note, printed at most once per identical message. A note about
    every row of a 450-row listing is a note nobody reads, so past the limit
    they are counted instead and the count is said at the end."""
    global _notes_dropped
    if msg in _notes:
        return
    if len(_notes) >= _note_limit:
        _notes_dropped += 1
        return
    _notes.append(msg)
    print(f"note: {msg}", file=sys.stderr)


def flush_note_count():
    if _notes_dropped:
        print(f"note: {_notes_dropped} more note(s) not printed -- {len(_notes)} "
              f"different ones already were; the JSON answer is unchanged",
              file=sys.stderr)


def fail(msg):
    flush_note_count()
    print(json.dumps({"error": msg}))
    sys.exit(1)


def check_index(idx):
    # isdigit() alone accepts unicode digits like "١٢" -> 12.
    if not (idx.isascii() and idx.isdigit() and int(idx) > 0):
        fail(f"issue index must be a positive integer, got {idx!r}")
    return int(idx)


def check_limit(n):
    n = int(n)
    if n < 1:
        raise argparse.ArgumentTypeError("--limit must be >= 1")
    if n > SERVER_PAGE_CAP:
        raise argparse.ArgumentTypeError(
            f"--limit cannot be past the server's page cap of "
            f"{SERVER_PAGE_CAP} -- use --all for the whole list")
    return n


def check_page(n):
    n = int(n)
    if n < 1:
        raise argparse.ArgumentTypeError("--page must be >= 1")
    return n


def check_ci_limit(n):
    """`ci --limit`. Not bound by SERVER_PAGE_CAP: the actions endpoint ignores
    per_page (walk_runs), so the answer is bounded by how many runs the repo has,
    not by this number -- and `ci` has no --all to be sent to instead."""
    n = int(n)
    if n < 1:
        raise argparse.ArgumentTypeError("--limit must be >= 1")
    return n


def check_ci_wait(n):
    n = int(n)
    if n < CI_POLL_SECS:
        # A budget shorter than one interval cannot poll, so it would answer the
        # question the caller already had before asking.
        raise argparse.ArgumentTypeError(
            f"--wait needs at least one poll interval ({CI_POLL_SECS}s)")
    if n > CI_WAIT_MAX:
        raise argparse.ArgumentTypeError(
            f"--wait cannot be past {CI_WAIT_MAX}s -- this polls with a deadline "
            f"rather than holding a caller open forever; ask again after")
    return n


def check_tail(n):
    n = int(n)
    if n < 1:
        raise argparse.ArgumentTypeError("--tail must be at least 1 line")
    return n


def check_body(text, what):
    """Refuse locally what should never be sent, before touching the network. A
    NUL byte means binary input reached a description; bytes that are not UTF-8
    arrive as lone surrogates that would be mangled on the way out; and a body
    this size is a mistake (or /dev/zero) rather than a description."""
    if "\x00" in text:
        fail(f"{what} contains a NUL byte")
    try:
        text.encode("utf-8")
    except UnicodeEncodeError as e:
        fail(f"{what} cannot be sent as UTF-8: {e}")
    if len(text) > BODY_MAX_CHARS:
        note(f"{what} is {len(text)} characters -- past what a ticket usually "
             f"means; sending it anyway")


def read_pipe():
    # Bounded read: a misconfigured caller streaming /dev/zero would otherwise be
    # swallowed whole before anything says so.
    text = sys.stdin.read(BODY_MAX_CHARS + 1)
    if len(text) > BODY_MAX_CHARS:
        fail(f"piped body is longer than {BODY_MAX_CHARS} characters -- that is "
             f"not a description (a mistaken /dev/zero, a binary file); aborting "
             f"rather than sending it")
    return text


def get_body(args):
    body = args.body
    if body is None and not sys.stdin.isatty():
        body = read_pipe()
    if body is None:
        fail("no body: pass --body or pipe markdown on stdin")
    check_body(body, "body")
    return body


def norm_issue(d, body_chars=True):
    """Gitea's issue object -> the shape this wrapper has always answered.
    `index` not `number`, no db id, author rather than a user object. A shape
    nobody predicted is a JSON error, not a traceback next to a write that
    already ran."""
    if not isinstance(d, dict) or "number" not in d:
        fail(f"the server answered an issue with something else: {str(d)[:160]}")
    milestone = d.get("milestone")
    out = {"index": d["number"], "state": d.get("state"), "title": d.get("title"),
           "url": d.get("html_url"),
           "author": (d.get("user") or {}).get("login"),
           "labels": [l.get("name") for l in d.get("labels") or []
                      if isinstance(l, dict)],
           # Read back rather than assumed: a milestone that could be set and
           # never seen is a field the tool cannot say anything about.
           "milestone": (milestone.get("title")
                         if isinstance(milestone, dict) else None),
           "created": d.get("created_at"), "updated": d.get("updated_at")}
    if body_chars:
        out["closed_at"] = d.get("closed_at")
        out["body_chars"] = len(d.get("body") or "")
    return out


def issue_proof(d):
    """What a write answers about an issue: the fields that show the change."""
    return norm_issue(d, body_chars=True)


class Labels:
    """The repo's label list: names to ids and back, fetched once per run.

    Label writes take ids and their own endpoints -- PATCH on this Gitea ignores
    `labels`, `add_labels` and `remove_labels` without saying so, which is the
    same silent-ignore class of bug the tea wrapper used to re-read its way out
    of. Resolving names here also means a typo'd --labels is a hard error before
    anything is written, instead of an exit 0 that changed nothing.
    """

    def __init__(self, tracker):
        self.tracker = tracker
        self._by_name = None
        self._by_id = None
        self._asked_names = {}     # id -> name, remembered for after a write

    def by_name(self):
        """name -> the whole label object. The whole object because a label write
        has to know whether a label is exclusive and in which group, and only the
        label itself says so."""
        if self._by_name is None:
            rows, page = [], 1
            while page <= LS_MAX_PAGES:
                part, headers = self.tracker.api(
                    "GET", self.tracker.repo_path("/labels"),
                    {"limit": SERVER_PAGE_CAP, "page": page})
                if not isinstance(part, list):
                    fail(f"the label list came back {type(part).__name__}")
                rows += [l for l in part if isinstance(l, dict)]
                if not part or len(part) < SERVER_PAGE_CAP:
                    break
                page += 1
            self._by_name = {(l.get("name") or ""): l for l in rows
                             if l.get("id") is not None}
            self._by_name.pop("", None)
            total = total_count(headers)
            if total is not None and total != len(self._by_name):
                note(f"the label list answered {len(self._by_name)} of the "
                     f"{total} labels the server counts -- a name past what was "
                     f"read will look unknown")
            if not self._by_name:
                note("the repo has no labels at all, so any --labels is unknown")
        return self._by_name

    def by_id(self):
        if self._by_id is None:
            self._by_id = {l["id"]: l for l in self.by_name().values()}
        return self._by_id

    def ids(self, names, what):
        """Resolve names to ids; unknown names are an error, not a no-op.

        This is where the vocabulary is fetched: before anything is written, so
        a typo costs nothing, and the names are remembered for the post-write
        report, which must not need the network to describe a change that has
        already landed."""
        if not names:
            return []
        vocab = self.by_name()
        unknown = [n for n in names if n not in vocab]
        if unknown:
            spellings = (", ".join(sorted(vocab)) if vocab
                         else "(this repo has no labels at all)")
            fail(f"{', '.join(unknown)} not in the repo's label list -- "
                 f"spellings are: {spellings}")
        out = []
        for n in names:
            label_id = vocab[n]["id"]
            self._asked_names[label_id] = n
            out.append(label_id)
        return out

    def names(self, ids):
        """id -> name, preferring what ids() resolved earlier this run. An
        after-the-fact report that has to ask the server again can fail the run
        with the write already done, and that is a worse answer than a name it
        already knows."""
        if not ids:
            return []
        missing = [i for i in ids if i not in self._asked_names]
        if missing:
            inverse = {l["id"]: n for n, l in self.by_name().items()}
            for i in missing:
                self._asked_names[i] = inverse.get(i, f"id {i}")
        return [self._asked_names[i] for i in ids]


def exclusive_group(label):
    """The group an exclusive label belongs to: measured against this server,
    the name before the '/' (Priority/Low and Priority/High fight, Priority/Low
    and Status/Need More Info do not -- and they differ in colour, so colour is
    not the group)."""
    return str(label.get("name") or "").split("/")[0]


def rival_ids(labels, on_issue, want_ids):
    """Labels already on the issue that would block the asked-for ones. An
    exclusive group keeps one member, so `--labels Priority/High` on an issue
    that holds Priority/Low cannot land unless Low comes off in the same write:
    asking the server to hold both loses (measured: it keeps one of them, and
    which one it keeps is not the caller's choice)."""
    if not want_ids:
        return set()
    wanted = [labels.by_id().get(i) for i in want_ids]
    groups = {exclusive_group(l) for l in wanted
              if l and l.get("exclusive")}
    if not groups:
        return set()
    return {l.get("id") for l in on_issue
            if l.get("exclusive") and l.get("id") not in set(want_ids)
            and exclusive_group(l) in groups}


def label_ids_for_edit(labels, args):
    want = [t.strip() for t in (args.labels or "").split(",") if t.strip()]
    gone = [t.strip() for t in (args.remove_labels or "").split(",")
            if t.strip()]
    if not want and not gone:
        return None, None
    both = sorted(set(want) & set(gone))
    if both:
        # Better to say so than to pick a side: the write would end with the
        # label on, which is not what someone writing both lines meant.
        fail(f"{', '.join(both)} asked for in both --labels and "
             f"--remove-labels -- say which one you mean")
    return labels.ids(want, "--labels"), labels.ids(gone, "--remove-labels")


# ---- why an issue closed (#985) -------------------------------------------------
# `closed` covers four different outcomes: a change landed, something else answered
# it, the idea was dropped, the behaviour was correct. Only the first is work done,
# and the closed pile (633 issues at filing) reads like a record of work either way.
# The marker is a COMMENT rather than a label because this tool cannot create labels
# (Labels.ids refuses an unknown name rather than inventing vocabulary), a comment
# needs no schema, and the next reader greps it with `show N --comments`.
# The rule is much newer than the closed pile, so everything closed before it landed
# has no marker: `resolution: null` on an old close is the true answer, not a lost
# one. Backfilling would invent reasons nobody recorded.
RESOLUTION_HELP = ("one of --fixed <sha|#issue> | --superseded #issue "
                   "| --dropped [why] | --not-a-bug <why>")


def add_resolution_opts(s):
    """The four closing reasons as one mutually exclusive group."""
    g = s.add_mutually_exclusive_group()
    g.add_argument("--fixed", metavar="SHA|#ISSUE", default=None,
                   help="a change landed; name the commit sha or the issue")
    g.add_argument("--superseded", metavar="#ISSUE", default=None,
                   help="something else answered it; name the issue")
    g.add_argument("--dropped", metavar="WHY", nargs="?", const="", default=None,
                   help="closed without acting on it (default reason: no player "
                        "impact)")
    g.add_argument("--not-a-bug", dest="not_a_bug", metavar="WHY", default=None,
                   help="the behaviour is correct; give the one-line answer")
    return g


def resolution_of(args):
    """(kind, detail) for the asked flag, or None when nothing was asked."""
    fixed = getattr(args, "fixed", None)
    if fixed is not None:
        return ("fixed", fixed)
    sup = getattr(args, "superseded", None)
    if sup is not None:
        return ("superseded", sup)
    drop = getattr(args, "dropped", None)
    if drop is not None:
        return ("dropped", drop if drop.strip() else "no player impact")
    nab = getattr(args, "not_a_bug", None)
    if nab is not None:
        return ("not a bug", nab)
    return None


def need_resolution(args, what):
    """A close that does not say why is the hole #985 is about, so the tool asks
    instead of remembering to ask. Called before any write."""
    args.resolution = resolution_of(args)
    if args.resolution is None:
        fail(f"{what} has to say why it closed -- {RESOLUTION_HELP} -- nothing "
             f"was written")
    return args.resolution


def resolution_marker(kind, detail):
    if kind == "fixed":
        return f"resolution: fixed by {detail}"
    if kind == "superseded":
        return f"resolution: superseded by {detail}"
    return f"resolution: {kind} -- {detail}"


RESOLUTION_PREFIX = "resolution: "


def cmd_new(args):
    tracker = Tracker()
    labels = Labels(tracker)
    body = get_body(args)
    want = [t.strip() for t in (args.labels or "").split(",") if t.strip()]
    payload = {"title": args.title, "body": body,
               "labels": labels.ids(want, "--labels")}
    if args.milestone is not None:
        payload["milestone"] = milestone_id(tracker, args.milestone)
    # 201 is the create answer and it carries the labels it just set, so a good
    # answer needs no re-read -- the thing the tea version could not do.
    status, raw, _ = tracker.call("POST", tracker.repo_path("/issues"),
                                  payload=payload, soft=True)
    if status is None:
        fail("the create got no answer -- the issue may exist, so check with "
             "`ls` before sending it again")
    if status != 201:
        fail(f"the create was refused (HTTP {status}: {_why(raw)})")
    if not isinstance(raw, dict) or "number" not in raw:
        # Accepted and unreadable. Saying "failed" here invites a retry, and a
        # retry makes a second issue, so the answer says only what is known.
        note("the issue was created but its answer was not an issue object -- "
             "look it up with `ls --limit 5` before creating it again")
        print(json.dumps({"ok": True, "index": None, "written": True,
                          "confirmed": False, "issue": None}))
        return
    d = norm_issue(raw)
    missing = [n for n in want if n not in d["labels"]]
    if missing:
        note(f"created issue {d['index']} without: {', '.join(missing)} -- the "
             f"server took the label list and answered without these")
    milestone_ok = args.milestone is None or d["milestone"] == args.milestone
    if not milestone_ok:
        note(f"created issue {d['index']} with milestone {d['milestone']!r}, not "
             f"{args.milestone!r} -- this server may want the milestone under a "
             f"different field than `milestone`")
    print(json.dumps({"ok": True, "index": d["index"], "written": True,
                      "confirmed": not missing and milestone_ok, "issue": d}))


def milestone_id(tracker, title):
    """Milestone id by exact title, paged like the label list: a milestone past
    the first 50 should not read as "not in this repo"."""
    rows, page, headers = [], 1, {}
    while page <= LS_MAX_PAGES:
        part, headers = tracker.api("GET", tracker.repo_path("/milestones"),
                                    {"state": "all", "limit": SERVER_PAGE_CAP,
                                     "page": page})
        if not isinstance(part, list):
            fail(f"the milestone list came back {type(part).__name__}")
        rows += [m for m in part if isinstance(m, dict)]
        if not part or len(part) < SERVER_PAGE_CAP:
            break
        page += 1
    for m in rows:
        if m.get("title") == title and isinstance(m.get("id"), int):
            return m["id"]
    names = ", ".join(n for n in (m.get("title") for m in rows) if n) or "(none)"
    total = total_count(headers)
    more = (f" -- and the server counts {total}, so this list is short"
            if total is not None and total != len(rows) else "")
    fail(f"milestone {title!r} not in this repo -- milestones: {names}{more}")


def state_hint(tracker, params, shown):
    """`--all` and `--state all` look alike, and a default open-only listing ends
    silently: 548 rows read like the whole tracker when the tracker holds 1473
    (#1485 was filed against a flag that works because of exactly this)."""
    st, _, headers = tracker.call("GET", tracker.repo_path("/issues"),
                                  {**params, "state": "all", "limit": 1, "page": 1},
                                  soft=True)
    every = total_count(headers) if st == 200 else None
    if every is None or every <= shown:
        return
    if shown == 0:
        # An empty open-only search is where "no issue says X" gets written down,
        # so say where the matches are rather than only that the list is empty.
        note(f"nothing matches at the default --state open; {every} match across "
             f"all states -- pass --state all")
        return
    note(f"{shown} issues at the default --state open; the tracker holds "
         f"{every} -- pass --state closed or --state all for the rest")


def cmd_ls(args):
    tracker = Tracker()
    if args.all and args.page is not None:
        fail("--all and --page are mutually exclusive")
    # None means "nobody named a state", which is the only case worth hinting at:
    # a reader who typed --state open knows what they asked for.
    state = args.state or "open"
    params = {"state": state, "type": "issues", "limit": args.limit}
    if args.keyword:
        params["q"] = args.keyword
    if not args.all:
        params["page"] = args.page or 1
        rows, headers = tracker.api("GET", tracker.repo_path("/issues"), params)
        if not isinstance(rows, list):
            fail(f"the issue list came back {type(rows).__name__}, not a list")
        out = [norm_issue(d, body_chars=False) for d in rows]
        total = total_count(headers)
        page = args.page or 1
        if total is not None:
            if not out and total == 0:
                # The one case the past-the-end message rules out is the case in
                # front of it, so it gets its own sentence.
                note("nothing matches this filter -- the repo may well have "
                     "issues, just not ones matching it")
            elif not out and page * args.limit > total:
                note(f"page {page} is empty -- past the end of {total} matching "
                     f"issues, not an empty repository")
            elif page * args.limit < total or \
                    (page - 1) * args.limit + len(out) < total:
                note(f"{len(out)} of {total} matching issues on this page -- "
                     f"pass --all for the whole list (or --page {page + 1})")
        elif len(rows) >= args.limit:
            note(f"page full at {len(rows)} items and the server gave no total "
                 f"-- pass --all for the whole list")
        # Only when the page already holds everything this filter has: a reader
        # being told about more pages is not yet reading a complete listing.
        if args.state is None and total is not None and len(out) >= total:
            state_hint(tracker, params, len(out))
        print(json.dumps(out))
        return
    out, page, seen, repeats = [], 1, set(), 0
    while page <= LS_MAX_PAGES:
        status, rows, headers = tracker.call(
            "GET", tracker.repo_path("/issues"), {**params, "page": page},
            soft=True)
        if status is None:
            why = "got no answer"
        elif status != 200:
            why = f"HTTP {status}: {_why(rows)}"
        elif not isinstance(rows, list):
            why = f"came back {type(rows).__name__}, not a list"
        else:
            why = None
        if why:
            if not out:
                # Nothing read: a hard error, because an empty list here looks
                # like an empty repository.
                fail(f"the issue list did not answer ({why})")
            # Pages already read are real issues. Losing them because a later
            # page failed is the old tea wrapper's bug, so print what was read
            # and let the exit code and the note say that it is short.
            print(json.dumps(out))
            note(f"the list is short: {len(out)} issues from {page - 1} "
                 f"page(s), then page {page} {why} -- the exit code says these "
                 f"are not all of them")
            flush_note_count()
            sys.exit(1)
        total = total_count(headers)
        for d in rows:
            row = norm_issue(d, body_chars=False)
            # A server that ignores `page`, or a sort order that moves under a
            # concurrent write, can hand the same issue back twice. Listing it
            # twice reads as two issues; listing it once and saying so does not.
            if row["index"] in seen:
                repeats += 1
                continue
            seen.add(row["index"])
            out.append(row)
        if len(rows) < args.limit:
            break
        if total is not None and len(seen) >= total:
            break
        page += 1
    if page > LS_MAX_PAGES:
        # The walk pages at --limit, not at the server's cap, so a small --limit
        # hits this ceiling long before the repo runs out.
        note(f"stopped after {LS_MAX_PAGES} pages of {args.limit} ({len(out)} "
             f"items) -- raise --limit, or LS_MAX_PAGES if there really are "
             f"more")
    if repeats:
        note(f"{repeats} issue(s) were answered on more than one page -- listed "
             f"once each")
    # A walk that hit the page ceiling is already told it is short; the state
    # hint is for the walk that finished and still left 924 issues unseen.
    if args.state is None and page <= LS_MAX_PAGES:
        state_hint(tracker, params, len(out))
    print(json.dumps(out))


def cmd_show(args):
    """One issue. `resolution` is read out of the comments (#985), so without
    --comments it is null because nobody looked -- and it stays null for issues
    closed before that rule landed, which never recorded a reason."""
    tracker = Tracker()
    d, ncomments = get_issue(tracker, args.index)
    if args.comments:
        cs = [comment_out(c) for c in list_comments(tracker, args.index)]
        d["comments"] = cs
        # The newest marker describes why the issue is closed. An OPEN issue that
        # carries one was reopened after a close (or closed by a run that was
        # later undone), so its marker is history, not the state: it goes under a
        # name that says so rather than answering as if it still applied. No extra
        # request -- these are the comments --comments already fetched.
        marks = [c["body"].strip() for c in cs
                 if isinstance(c.get("body"), str)
                 and c["body"].strip().startswith(RESOLUTION_PREFIX)]
        last = marks[-1] if marks else None
        if d["state"] == "closed":
            d["resolution"] = last
        else:
            d["resolution"] = None
            if last is not None:
                d["stale_resolution"] = last
    else:
        # An empty list is what a quiet issue answers, so "not asked" has to be
        # said rather than left as []. A bare null is still easy to read as
        # "nobody discussed this", so the count the server already sent becomes a
        # note pointing at --comments -- free, no second request.
        d["comments"] = None
        d["resolution"] = None
        if ncomments is not None and ncomments > 0:
            plural = "" if ncomments == 1 else "s"
            verb = "is" if ncomments == 1 else "are"
            # "any recorded close reason", not "why it closed": most closed
            # issues predate #985 and recorded nothing, so the comments only
            # sometimes hold the reason.
            d["note"] = (f"there {verb} {ncomments} comment{plural} -- add "
                         f"--comments to view them"
                         + (" and any recorded close reason"
                            if d["state"] == "closed" else ""))
    print(json.dumps(d))


def get_issue(tracker, index):
    """One issue, with the 404 explained: issue and pull request numbers share
    one space, and this endpoint only answers issues.

    Answers (shape, comment count). Gitea sends the count with the issue object,
    so a caller can say how many comments there are without a second request --
    None when the server did not answer one, which must never become a note
    claiming a number."""
    status, body, _ = tracker.call("GET", tracker.repo_path(f"/issues/{index}"))
    if status == 404:
        fail(f"no issue {index} -- the number may be a pull request, or the "
             f"issue may be in another repo (numbers are shared)")
    if status not in (200,):
        fail(f"GET issue {index} -> HTTP {status}: {_why(body)}")
    out = norm_issue(body)
    out["body"] = body.get("body")
    n = body.get("comments")
    return out, (n if isinstance(n, int) and not isinstance(n, bool) else None)


def list_comments(tracker, index):
    out, page = [], 1
    while page <= LS_MAX_PAGES:
        rows, headers = tracker.api("GET",
                                    tracker.repo_path(f"/issues/{index}/comments"),
                                    {"limit": SERVER_PAGE_CAP, "page": page})
        if not isinstance(rows, list):
            fail(f"the comment list came back {type(rows).__name__}, not a list")
        out += rows
        if len(rows) < SERVER_PAGE_CAP:
            break
        page += 1
    return out


def comment_out(c):
    return {"id": c.get("id"), "author": (c.get("user") or {}).get("login"),
            "body": c.get("body"), "created": c.get("created_at")}


def cmd_comment(args):
    tracker = Tracker()
    body = get_body(args)
    if not body.strip():
        # An empty comment is a notification and an email for nobody. `edit` has
        # --allow-empty-body for clearing a description; a comment has no such
        # reason to be blank.
        fail("a comment with no text is not a comment -- nothing was posted")
    # `tea comments add` printed a card and had to be found again to be believed.
    # This answers the comment itself, with the server's id and date, so the
    # proof is the response and an identical older comment cannot be mistaken
    # for ours.
    status, raw, _ = tracker.call(
        "POST", tracker.repo_path(f"/issues/{args.index}/comments"),
        payload={"body": body}, soft=True)
    if status is None:
        fail(f"the comment got no answer -- it may have been posted, so check "
             f"with `show {args.index} --comments` before sending it again")
    if status != 201:
        fail(f"the comment was refused (HTTP {status}: {_why(raw)})")
    if not isinstance(raw, dict) or raw.get("id") is None:
        # Posted and unreadable: the answer must not read as "nothing happened",
        # because reposting is the natural and wrong reaction.
        note("the comment was accepted but its answer carried no id -- look for "
             f"it with `show {args.index} --comments` before posting again")
        print(json.dumps({"ok": True, "index": args.index, "written": True,
                          "confirmed": False, "comment": None}))
        return
    proof = comment_out(raw)
    print(json.dumps({"ok": True, "index": args.index, "written": True,
                      "confirmed": proof["id"] is not None, "comment": proof}))


def _res(proof=None, ok=False, wrote=False, answered=True):
    """One index's edit result: what the issue looks like now (if anything does),
    whether the change was confirmed, whether a write went out (or may have), and
    whether the server answered at all."""
    return {"proof": proof, "ok": ok, "wrote": wrote, "answered": answered}


def _edit_one(tracker, labels, index, args, want_ids, gone_ids):
    """One issue's edit -> one _res().

    A refused write is reported for this index rather than ending the run,
    because a sweep over many issues usually has one bad index among good ones.
    A write whose answer never arrived counts as `wrote` and as unanswered: the
    caller has to know that retrying could make the change twice.

    Labels are set by reading the issue, working out the set it should end with,
    and PUTting that whole set. Add-then-remove calls would be two calls and are
    wrong here: this repo's Priority/* labels are exclusive (measured live), so
    adding Low to an issue holding High and then removing High ends with neither.
    The end state is then read back, because a label write on this server can
    answer yes without having done it.
    """
    payload = {}
    if args.title is not None:
        payload["title"] = args.title
    if args.body is not None:
        payload["body"] = args.body
    if args.close:
        payload["state"] = "closed"
    elif args.is_open:
        payload["state"] = "open"
    issue = None
    landed = ""
    before_names = None
    rival_names = set()
    if payload:
        status, issue, _ = tracker.call("PATCH",
                                        tracker.repo_path(f"/issues/{index}"),
                                        payload=payload, soft=True)
        if status is None:
            note(f"issue {index}: the title/body/state write got no answer -- it "
                 f"may have landed, so check before sending it again")
            return _res(wrote=True, answered=False)
        if status == 404:
            note(f"issue {index}: no such issue -- the number may be a pull "
                 f"request, or the issue may be in another repo (numbers are "
                 f"shared)")
            return _res()
        # 201 for an update, measured on this server: it is Gitea saying "here is
        # the object", not a second create.
        if status not in (200, 201):
            note(f"issue {index}: the title/body/state write was refused "
                 f"(HTTP {status}: {_why(issue)})")
            return _res()
        landed = ", ".join(k for k in ("title", "body", "state") if k in payload)
    marker_ok = True
    if args.close and getattr(args, "resolution", None):
        # Said on the issue, after the close landed, so an issue is never marked
        # resolved while it is still open. The marker failing does not undo the
        # close: it leaves a closed issue whose reason is missing, which is the
        # state the caller has to be told about rather than one papered over.
        kind, detail = args.resolution
        status, raw, _ = tracker.call(
            "POST", tracker.repo_path(f"/issues/{index}/comments"),
            payload={"body": resolution_marker(kind, detail)}, soft=True)
        if status is None:
            note(f"issue {index}: closed, but its resolution comment got no "
                 f"answer -- it may be there, so check with `show {index} "
                 f"--comments` before posting it again")
            marker_ok = False
        elif status != 201:
            note(f"issue {index}: closed, but its resolution comment was refused "
                 f"(HTTP {status}: {_why(raw)})")
            marker_ok = False
    if want_ids or gone_ids:
        status, current, _ = tracker.call("GET",
                                          tracker.repo_path(f"/issues/{index}"),
                                          soft=True)
        if status != 200 or not isinstance(current, dict):
            note(f"issue {index}: could not read its current labels (HTTP "
                 f"{status}: {_why(current)})"
                 + (f" -- the {landed} part did land" if landed else ""))
            # Say what the part that did land looks like rather than guessing at
            # the label set: replacing a set that was not read can drop a label.
            return _res(proof_of(issue), wrote=bool(landed))
        on_issue = [l for l in current.get("labels") or [] if isinstance(l, dict)]
        usable = [l for l in on_issue if isinstance(l.get("id"), int)]
        if len(usable) != len(on_issue):
            note(f"issue {index}: {len(on_issue) - len(usable)} of its labels "
                 f"came back without an id -- a label write replaces the whole "
                 f"set, so those would be lost; not writing the set")
            return _res(proof_of(current), wrote=bool(landed))
        before_names = {n for n in (l.get("name") for l in usable)
                        if isinstance(n, str)}
        rivals = rival_ids(labels, usable, want_ids)
        # Dropped on purpose so the asked-for label can land; not a surprise.
        rival_names = {l.get("name") for l in usable if l.get("id") in rivals}
        have_ids = {l["id"] for l in usable}
        final = sorted((have_ids - set(gone_ids) - rivals) | set(want_ids))
        if rivals:
            note(f"issue {index}: {', '.join(sorted(n for n in rival_names if n))}"
                 f" came off to let the asked-for label in -- one label per group")
        status, put_body, _ = tracker.call(
            "PUT", tracker.repo_path(f"/issues/{index}/labels"),
            payload={"labels": final}, soft=True)
        # 200 answers the label list; 204 means yes-with-no-body (both seen from
        # this server), and the read at the end is what is believed either way.
        if status is None:
            note(f"issue {index}: the label write got no answer -- it may have "
                 f"landed, so check before sending it again")
            return _res(proof_of(current), wrote=True, answered=False)
        if status not in (200, 204):
            note(f"issue {index}: setting labels refused (HTTP {status}: "
                 f"{_why(put_body)})"
                 + (f" -- the {landed} part did land" if landed else ""))
            return _res(proof_of(current), wrote=bool(landed))
    # What an edit did is believed from a read, not from the write answers: this
    # server has answered a label write with yes and nothing done (measured).
    fresh = _read_issue(tracker, index)
    if fresh is None:
        note(f"issue {index}: took the write but would not read back -- not "
             f"confirming")
        return _res(proof_of(issue), wrote=True)
    proof = issue_proof(fresh)
    ok = True
    if args.title is not None and proof["title"] != args.title:
        note(f"issue {index} is titled {proof['title']!r}, not {args.title!r}")
        ok = False
    if args.body is not None:
        # The proof carries a length, not the text, so the description is
        # compared against the body the read came back with. This is the one
        # field this repo has already lost in bulk once, so a write that says it
        # set it and did not is the worst answer this tool can give.
        got = (fresh.get("body") or "").replace("\r\n", "\n").strip()
        if got != args.body.replace("\r\n", "\n").strip():
            note(f"issue {index}: the description after the write is "
                 f"{len(got)} characters, not the {len(args.body.strip())} sent "
                 f"-- not confirming")
            ok = False
    want_state = "closed" if args.close else "open" if args.is_open else None
    if want_state and proof["state"] != want_state:
        note(f"issue {index} is {proof['state']!r} after the write meant to "
             f"make it {want_state!r}")
        ok = False
    have = set(proof["labels"])
    want_names = set(labels.names(want_ids or []))
    gone_names = set(labels.names(gone_ids or []))
    missing = sorted(want_names - have)
    leftover = sorted(gone_names & have)
    if missing:
        note(f"issue {index}: not on the issue after the write: "
             f"{', '.join(missing)}")
        ok = False
    if leftover:
        note(f"issue {index}: still on the issue after --remove-labels: "
             f"{', '.join(leftover)}")
        ok = False
    if before_names is not None:
        # A label that came off without being asked for and without being a rival
        # of something asked for: the ask landed, so this is not a failure, but
        # it is the server doing something the caller did not write out.
        lost = sorted(before_names - have - gone_names - rival_names)
        if lost:
            note(f"issue {index}: came off the issue although it was not asked "
                 f"for: {', '.join(lost)}")
    # Reached only by an accepted write, so the write is counted even when the
    # read-back says it did not do what was asked.
    return _res(proof, ok=ok and marker_ok, wrote=True)


def _read_issue(tracker, index):
    """An issue read that returns None instead of ending the run, for the paths
    that run after something was already written: losing the proof of a change
    that landed is worse than an uncertain answer, and a sweep over 40 indexes
    must not die on the 41st read."""
    status, body, _ = tracker.call("GET", tracker.repo_path(f"/issues/{index}"),
                                   soft=True)
    if status != 200 or not isinstance(body, dict) or "number" not in body:
        return None
    return body


def proof_of(issue):
    """The short answer shape this tool prints, or None for 'nothing to show'."""
    if not isinstance(issue, dict) or "number" not in issue:
        return None
    return issue_proof(issue)


def _edit_many(tracker, labels, indexes, args, want_ids, gone_ids):
    """Apply the same change to several indexes. The server answers each one, so
    the proof is per index and a bad index does not hide what the good ones did.
    A total failure is an error; a partial one is an answer with
    confirmed:false, because "nothing happened" would be a lie. `wrote` says that
    some index took a write (or never answered one), which is what tells a caller
    that retrying the same command could change things twice."""
    results = [_edit_one(tracker, labels, index, args, want_ids, gone_ids)
               for index in indexes]
    oks = [r["ok"] for r in results]
    if not any(oks) and all(r["proof"] is None for r in results):
        if any(not r["answered"] for r in results):
            fail("no index was confirmed and at least one write got no answer "
                 "-- it may have landed, so check before sending it again")
        fail("no index ended up with the change -- see the notes above, and "
             "note that part of an edit can land even when the whole of it did "
             "not")
    print(json.dumps({
        "ok": True, "indexes": indexes, "confirmed": all(oks),
        "wrote": any(r["wrote"] for r in results),
        # Which index is which, in the answer and not only in a stderr note a
        # long sweep can cap away.
        "per_index": [{"index": index, "confirmed": r["ok"],
                       "answered": r["proof"] is not None}
                      for index, r in zip(indexes, results)],
        "issues": [r["proof"] for r in results]}))


def cmd_edit(args):
    tracker = Tracker()
    labels = Labels(tracker)
    # Piped stdin is a body even without --body, same as new/comment -- but an
    # EMPTY pipe means "no body given", not "clear the description". Devnull and
    # empty pipes are what a caller uses when it only wants labels; taking them
    # as a blank body once wiped the descriptions of 49 issues. A blank --body is
    # the same write wearing a different hat (usually a "$(cat typoed.path)" that
    # expanded to nothing), so it needs its own opt-in.
    body = args.body
    if body is None and not sys.stdin.isatty():
        piped = read_pipe()
        if piped.strip():
            body = piped
            note("sending piped stdin as the new description")
    elif body is not None and not sys.stdin.isatty():
        # Not read, because a stdin that is not meant for this command must not
        # be swallowed (or waited on). But it must not be dropped in silence
        # either: a caller that pipes a description and also passes --body has
        # two bodies, and the piped one is the one that would vanish.
        note("stdin is a pipe and --body was given: the --body text is used and "
             "the piped text is ignored -- drop one of them if that was not the "
             "plan")
    if body is not None:
        # Same policy for both ways of passing a body: the size and encodability
        # checks belong to the body, not to the channel it arrived through.
        check_body(body, "body")
    if body is not None and not body.strip() and not args.allow_empty_body:
        fail("blank --body would clear the description -- pass "
             "--allow-empty-body if that is really what you mean")
    if args.close and args.is_open:
        fail("--close and --open contradict each other")
    if args.close:
        need_resolution(args, "--close")
    elif resolution_of(args) is not None:
        fail("a closing reason (--fixed/--superseded/--dropped/--not-a-bug) only "
             "means something with --close -- nothing was written")
    else:
        args.resolution = None
    if not any([args.title is not None, body is not None, args.close,
                args.is_open, args.labels, args.remove_labels]):
        fail("nothing to change: pass --title/--body/--close/--open/--labels")
    indexes = list(dict.fromkeys(args.indexes))
    if len(indexes) > 1 and (args.title is not None or body is not None):
        fail("--title/--body take one index -- several indexes are for "
             "--labels/--remove-labels/--close/--open (piped stdin counts as a "
             "--body)")
    if args.title is not None and not args.title.strip():
        note("--title \"\" asks Gitea to unset the title, which it may not "
             "accept")
    args.body = body
    want_ids, gone_ids = label_ids_for_edit(labels, args)
    _edit_many(tracker, labels, indexes, args, want_ids, gone_ids)


def cmd_state(cmd, args):
    tracker = Tracker()
    labels = Labels(tracker)
    indexes = list(dict.fromkeys(args.indexes))   # order kept, each written once
    args.title = args.body = args.labels = args.remove_labels = None
    args.close = cmd == "close"
    args.is_open = cmd == "open"
    args.allow_empty_body = True
    if args.close:
        need_resolution(args, f"closing {', '.join(str(i) for i in indexes)}")
    else:
        args.resolution = None
    _edit_many(tracker, labels, indexes, args, None, None)


def cmd_labels(args):
    tracker = Tracker()
    labels = Labels(tracker)
    # exclusive matters to whoever picks the label: within one name group only
    # one of these can be on an issue at a time.
    print(json.dumps([{"name": n, "id": l["id"], "exclusive": bool(l.get("exclusive"))}
                      for n, l in sorted(labels.by_name().items())]))


# ---- workflow runs ------------------------------------------------------------
# The actions API answers a different shape from the issue one: a run is mostly
# urls and actor metadata, `status` says whether a runner is still on it and
# `conclusion` says how it ended -- and the two are different fields, so "is it
# green" needs both. These helpers narrow a run to what answers "did my push go
# green, and if not what did it print".
CI_RUN_FIELDS = ("id", "status", "conclusion", "event", "display_title", "path",
                 "head_sha", "head_branch", "run_number", "run_attempt",
                 "created_at", "started_at", "completed_at", "updated_at",
                 "html_url")
CI_DONE = "completed"        # the only run status that means "a runner let go of it"
CI_POLL_SECS = 3
CI_WAIT_MAX = 600            # a bounded wait; nothing here may hang forever
CI_LOG_WINDOW = 60           # lines of a job log returned without --full
CI_JOBS_MAX = 10             # --jobs costs one GET per run; nothing here may hang
_ci_walk_notes = set()       # walk-level notes are said once per process, not per poll


def _walk_note(kind, text):
    """A note about how the run list behaves, said once per process. --wait
    re-walks every few seconds and these notes carry counts that would otherwise
    print a new variant of the same complaint on every poll."""
    if kind in _ci_walk_notes:
        return
    _ci_walk_notes.add(kind)
    note(text)


def _when(v):
    """A run's or job's time as a date, or None when it has not happened.
    Measured on run 17 mid-flight: an unfinished run answers
    1970-01-01T00:00:00Z for completed_at, which reads like a date the run
    owns; Go's own zero is 0001-01-01T00:00:00Z."""
    return None if (not v or v in ("1970-01-01T00:00:00Z", "0001-01-01T00:00:00Z")) else v


def run_out(d):
    out = {k: d.get(k) for k in CI_RUN_FIELDS}
    # An unfinished run answers "" for conclusion, which next to a verdict word
    # would read like a verdict of its own.
    out["conclusion"] = out.get("conclusion") or None
    for k in ("created_at", "started_at", "completed_at", "updated_at"):
        out[k] = _when(out.get(k))
    out["done"] = out.get("status") == CI_DONE
    return out


def job_out(d):
    return {"id": d.get("id"), "name": d.get("name"),
            "status": d.get("status"), "conclusion": d.get("conclusion") or None,
            "started_at": _when(d.get("started_at")),
            "completed_at": _when(d.get("completed_at")),
            "html_url": d.get("html_url"),
            "steps": [{"number": s.get("number"), "name": s.get("name"),
                       "status": s.get("status"),
                       "conclusion": s.get("conclusion") or None}
                      for s in (d.get("steps") or [])]}


def list_runs(tracker, params):
    body, headers = tracker.api("GET", tracker.repo_path("/actions/runs"), params)
    if not isinstance(body, dict):
        # Every other list reader in this file says so when the shape moves;
        # betting on one key of one shape is how a wrapper starts lying.
        fail(f"the run list came back {type(body).__name__}, not an object")
    return body.get("workflow_runs") or [], total_count(headers)


def walk_runs(tracker, limit, branch):
    """Runs newest first, up to `limit` of them.

    Measured 2026-11-13: this endpoint ignores per_page -- any value, or none at
    all, answers the whole history on page 1 and nothing on page 2 -- so --limit
    can only ever be honoured here, by trimming. Paging is kept regardless,
    because the day this server starts honouring per_page is the day a
    single-page read silently stops reaching older runs.
    """
    runs, page, total, seen, dups, ran_dry = [], 1, None, set(), 0, False
    while len(runs) < limit and page <= LS_MAX_PAGES:
        params = {"per_page": min(limit, SERVER_PAGE_CAP), "page": page}
        if branch:
            params["branch"] = branch
        got, t = list_runs(tracker, params)
        if total is None:
            total = t
        # Keyed by id, and a row WITHOUT an id is kept rather than deduped: every
        # keyless row would key to None and be thrown away as a repeat of the last.
        fresh = []
        for r in got:
            rid = r.get("id")
            if rid is None:
                fresh.append(r)
            elif rid not in seen:
                seen.add(rid)
                fresh.append(r)
            else:
                dups += 1
        if not fresh:
            # Either the history ends here, or the server ignores `page` too and
            # handed back rows we already hold. Asking harder cannot reach more.
            ran_dry = True
            break
        if page == 1 and len(got) > params["per_page"]:
            _walk_note("per_page",
                       f"the actions endpoint answered {len(got)} runs when asked "
                       f"for {params['per_page']} -- it ignores per_page"
                       + ("; trimming to the --limit asked for" if len(got) > limit
                          else ""))
        runs.extend(fresh)
        page += 1
    if dups:
        # Same as the issue list: if rows repeat, say how many, do not just drop
        # them and leave the caller wondering where the rest went.
        _walk_note("repeats", f"{dups} run(s) were answered on more than one page "
                              f"-- listed once each")
    if ran_dry and total is not None and len(runs) < total:
        # The endpoint counted more than it let us read, so a --sha filter over
        # this list could answer "no such run" for a run that exists.
        _walk_note("ran_dry", f"the actions endpoint ran dry at {len(runs)} runs "
                              f"though it says {total} exist -- this list may be "
                              f"short")
    # The walk stops for exactly one of three reasons; if it ever stops for a
    # fourth, the ran_dry note above starts lying about short lists.
    assert ran_dry or len(runs) >= limit or page > LS_MAX_PAGES
    return runs[:limit], total


def run_jobs(tracker, run_id):
    """The jobs behind a run, shape-checked the way the run list is: one call
    site here and in ci-log, and neither gets to bet that the body is an object."""
    body, _ = tracker.api("GET", tracker.repo_path(f"/actions/runs/{run_id}/jobs"))
    if not isinstance(body, dict):
        fail(f"run {run_id}'s jobs came back {type(body).__name__}, not an object")
    return body.get("jobs") or []


def cmd_ci(args):
    tracker = Tracker()
    started = time.monotonic()
    deadline = started + args.wait if args.wait else None
    while True:
        read_runs, total = walk_runs(tracker, args.limit, args.branch)
        runs = read_runs
        # head_sha is filtered here rather than by the server because a pushed
        # sha has no query parameter that reaches it: the list answers newest
        # first, which is exactly when the run you are chasing does not exist yet.
        if args.sha:
            runs = [r for r in runs
                    if str(r.get("head_sha") or "").startswith(args.sha)]
        if not args.wait:
            break
        if runs and all(r.get("status") == CI_DONE for r in runs):
            break
        # The deadline is checked before sleeping, not after: checking after lets
        # a poll start at N-epsilon and the whole command run to N + CI_POLL_SECS,
        # past the bound the --help text promises.
        if time.monotonic() + CI_POLL_SECS > deadline:
            subject = (f"a run for {args.sha} to appear" if args.sha and not runs
                       else "the run(s) to complete")
            note(f"waited {round(time.monotonic() - started, 1)}s for {subject} and "
                 f"it did not -- this is the state as of now, not a failure")
            break
        time.sleep(CI_POLL_SECS)
    if not runs:
        # The count quoted here is what was actually searched, not what --limit
        # asked for: the two differ exactly when the endpoint ran dry, and the
        # advice has to differ with them.
        if args.sha:
            note(f"no run among the {len(read_runs)} the actions endpoint let us "
                 f"read carries sha {args.sha}"
                 + (f" (it says there are {total} runs in all)" if total else "")
                 + (" -- the list ran dry there, so raising --limit will not help"
                    if len(read_runs) < args.limit
                    else " -- raise --limit, or the push may not have triggered a "
                         "workflow"))
        elif args.branch:
            seen = sorted({str(r.get("head_branch")) for r in read_runs
                           if r.get("head_branch")})
            note(f"no run among the {len(read_runs)} newest carries branch "
                 f"{args.branch!r}"
                 + (f"; those runs carry {', '.join(seen)}" if seen else ""))
    out = [run_out(r) for r in runs]
    if args.jobs:
        if len(out) > CI_JOBS_MAX:
            note(f"--jobs describes the newest {CI_JOBS_MAX} of these {len(out)} "
                 f"runs -- it costs one request per run; narrow --limit for the rest")
        for view, r in zip(out[:CI_JOBS_MAX], runs[:CI_JOBS_MAX]):
            view["jobs"] = [job_out(j) for j in run_jobs(tracker, r.get("id"))]
    waited = round(time.monotonic() - started, 1) if args.wait else None
    print(json.dumps({"runs": out, "total": total, "waited_secs": waited}))


_LOG_TS = re.compile(r"^\d{4}-\d{2}-\d{2}T[\d:.]+Z\s+")


def _log_body(line):
    """A log line with the runner's timestamp peeled off. Every line of a Gitea
    job log is `<iso8601>Z <text>`, so a control marker is never at column 0 --
    matching ::group:: against the raw line finds nothing (measured)."""
    return _LOG_TS.sub("", line.strip(), count=1)


def _step_span(lines, want):
    """Where one step's output lives in a job log.

    A job log is a flat list of timestamped lines with ::group:: / ::endgroup::
    markers, and the group named after a step holds ONLY its env lines: the
    command's own output follows after that group closes. Measured on run 13:
    the "Run make test-gen" group is lines 86-89 and the 600-plus lines of build
    output sit past it. So a step's region runs from its top-level group start to
    the next top-level group start (nested groups belong to the step they are
    inside), not to the matching ::endgroup::.
    Returns (start, end) exclusive of the header, or (None, the names available).
    """
    marker = "::group::"
    bodies = [_log_body(l) for l in lines]
    depth = 0
    tops = []                     # (line index, group name) at depth 1
    for i, b in enumerate(bodies):
        if b.startswith(marker):
            if depth == 0:
                tops.append((i, b[len(marker):]))
            depth += 1
        elif b.startswith("::endgroup::"):
            # Clamped: a truncated log that closes a group it never opened would
            # take depth negative, after which no top-level group is ever seen
            # again and the error message lists a truncated set of step names.
            depth = max(0, depth - 1)
    exact = [(i, n) for i, n in tops if n == want]
    if not exact:
        fold = want.casefold()
        exact = [(i, n) for i, n in tops if fold in n.casefold()]
    if not exact:
        return None, [n for _, n in tops]
    start = exact[0][0]
    after = [i for i, _ in tops if i > start]
    return start + 1, (after[0] if after else len(lines))


def _log_text(raw, what):
    """A job log as text. Measured on this server the job endpoint answers
    text/plain and the run endpoint answers a zip of one file per job, so both
    shapes are accepted rather than betting on the one that is true today."""
    if raw[:2] == b"PK":
        try:
            zf = zipfile.ZipFile(io.BytesIO(raw))
        except zipfile.BadZipFile as e:
            fail(f"{what} came back with a zip magic that is not a zip: {e}")
        names = zf.namelist()
        if not names:
            fail(f"{what} came back as an empty zip")
        note(f"{what} came back as a zip ({len(names)} entries) -- decoding "
             f"{names[0]!r}")
        try:
            blob = zf.read(names[0])
        except (RuntimeError, NotImplementedError, zipfile.BadZipFile) as e:
            # An encrypted entry raises RuntimeError and an unsupported method
            # NotImplementedError. Both are the server's choice, so they answer
            # as errors here instead of escaping as a traceback.
            fail(f"{what}'s entry {names[0]!r} could not be read: {e}")
        return blob.decode("utf-8", "replace")
    return raw.decode("utf-8", "replace")


def cmd_ci_log(args):
    tracker = Tracker()
    run_id = args.run
    if run_id is None:
        # per_page=1 is a request, not a bound: this endpoint ignores it, so the
        # whole history arrives and we use one row of it. Nothing on this server
        # can bound the fetch, which is worth knowing before the run list grows.
        runs, _ = list_runs(tracker, {"per_page": 1, "page": 1})
        if not runs:
            fail("this repo has no workflow runs, so there is no log to read")
        r = runs[0]
        run_id = r.get("id")
        note(f"no --run given: reading run {run_id} "
             f"({r.get('head_branch')}@{(r.get('head_sha') or '')[:8]}, "
             f"{r.get('status')}/{r.get('conclusion') or '-'})")
    jobs = run_jobs(tracker, run_id)
    if not jobs:
        fail(f"run {run_id} has no jobs -- is that run id right? "
             f"(utils/tea.py ci lists the recent ones)")
    if args.job:
        fold = args.job.casefold()
        chosen = [j for j in jobs if str(j.get("id")) == args.job] or \
                 [j for j in jobs if (j.get("name") or "").casefold() == fold] or \
                 [j for j in jobs if fold in (j.get("name") or "").casefold()]
        if not chosen:
            fail(f"no job {args.job!r} in run {run_id}; it has "
                 f"{[j.get('name') for j in jobs]}")
        jobs = chosen
    rx = None
    if args.grep:
        try:
            rx = re.compile(args.grep)
        except re.error as e:
            fail(f"--grep is not a valid regex: {e}")
    out = {"run": run_id, "jobs": []}
    for j in jobs:
        status, raw, _hdrs = tracker.raw(
            "GET", tracker.repo_path(f"/actions/jobs/{j.get('id')}/logs"))
        if status != 200:
            fail(f"job {j.get('id')} log -> HTTP {status}: {_why(_json_or_none(raw))}")
        lines = _log_text(raw, f"job {j.get('id')}").splitlines()
        entry = {"job_id": j.get("id"), "name": j.get("name"),
                 "status": j.get("status"), "conclusion": j.get("conclusion") or None,
                 "log_lines_total": len(lines), "log_bytes": len(raw)}
        if args.step:
            a, b = _step_span(lines, args.step)
            if a is None:
                fail(f"no step {args.step!r} in job {j.get('name')!r}; its steps "
                     f"are {b[:20]}")
            entry["step"] = args.step
            lines = lines[a:b]
        if rx is not None:
            lines = [l for l in lines if rx.search(l)]
        if not args.full and len(lines) > args.tail:
            kind = "matching" if rx is not None else ("step" if args.step else "log")
            entry["window"] = f"last {args.tail} of {len(lines)} {kind} lines"
            lines = lines[-args.tail:]
        entry["lines"] = lines
        out["jobs"].append(entry)
    print(json.dumps(out))


class JsonParser(argparse.ArgumentParser):
    """argparse would print usage on stderr and exit 2; keep the one contract
    this wrapper has with its callers: every failure is a JSON object."""

    def error(self, message):
        fail(message)


def main():
    p = JsonParser(description="Gitea issue tracker wrapper (JSON in, JSON out)")
    sp = p.add_subparsers(dest="cmd", required=True)

    new = sp.add_parser("new", help="create an issue")
    new.add_argument("--title", required=True)
    new.add_argument("--body", help="markdown; or pipe it on stdin")
    new.add_argument("--labels", help="comma-separated label names")
    new.add_argument("--milestone", help="milestone title")
    new.set_defaults(fn=cmd_new)

    ls = sp.add_parser("ls", help="list issues")
    ls.add_argument("--state", default=None,
                    choices=["open", "closed", "all"],
                    help="open (the default) | closed | all")
    ls.add_argument("--keyword", help="search title and description")
    ls.add_argument("--limit", type=check_limit, default=30)
    ls.add_argument("--page", type=check_page, default=None)
    ls.add_argument("--all", action="store_true", help="walk every page")
    ls.set_defaults(fn=cmd_ls)

    show = sp.add_parser("show", help="one issue, body included")
    show.add_argument("index", type=check_index)
    show.add_argument("--comments", action="store_true")
    show.set_defaults(fn=cmd_show)

    cm = sp.add_parser("comment", help="add a comment")
    cm.add_argument("index", type=check_index)
    cm.add_argument("--body", help="markdown; or pipe it on stdin")
    cm.set_defaults(fn=cmd_comment)

    for name, fn in (("close", cmd_state), ("open", cmd_state)):
        s = sp.add_parser(name, help=f"{name} one or more issues")
        s.add_argument("indexes", nargs="+", type=check_index)
        if name == "close":
            add_resolution_opts(s)
        s.set_defaults(fn=fn, cmd=name)

    ed = sp.add_parser("edit", help="change title/body/state/labels")
    ed.add_argument("indexes", nargs="+", type=check_index)
    ed.add_argument("--title")
    ed.add_argument("--body", help="markdown; or pipe it on stdin")
    ed.add_argument("--allow-empty-body", action="store_true",
                    help="let --body \"\" clear the description")
    ed.add_argument("--labels", help="comma-separated label names to add")
    ed.add_argument("--remove-labels", help="comma-separated label names to drop")
    ed.add_argument("--close", action="store_true")
    ed.add_argument("--open", dest="is_open", action="store_true")
    add_resolution_opts(ed)
    ed.set_defaults(fn=cmd_edit, cmd="edit")

    lb = sp.add_parser("labels", help="the repo's labels, with ids")
    lb.set_defaults(fn=cmd_labels)

    ci = sp.add_parser("ci", help="recent workflow runs and how they ended")
    ci.add_argument("--limit", type=check_ci_limit, default=5,
                    help="how many newest runs to return (default %(default)s)")
    ci.add_argument("--branch", help="only runs on this branch")
    ci.add_argument("--sha", help="only runs whose commit starts with this sha")
    ci.add_argument("--jobs", action="store_true",
                    help="include each run's jobs and their steps")
    ci.add_argument("--wait", type=check_ci_wait, default=0,
                    help="poll until every returned run has completed, up to N seconds")
    ci.set_defaults(fn=cmd_ci)

    cl = sp.add_parser("ci-log", help="a job's log as text lines")
    cl.add_argument("--run", type=check_index,
                    help="run id (default: the newest run)")
    cl.add_argument("--job", help="job id or (sub)name; default: every job of the run")
    cl.add_argument("--step", help="only this step's lines, by ::group:: marker")
    cl.add_argument("--grep", help="keep lines matching this regex")
    cl.add_argument("--tail", type=check_tail, default=CI_LOG_WINDOW,
                    help="cap the lines returned (default %(default)s)")
    cl.add_argument("--full", action="store_true",
                    help="return every line, not the last --tail of them")
    cl.set_defaults(fn=cmd_ci_log)

    args = p.parse_args()
    if args.cmd == "close" or args.cmd == "open":
        args.fn(args.cmd, args)
    else:
        args.fn(args)


if __name__ == "__main__":
    try:
        main()
        # Flush inside the try: with a big list the write can succeed only as
        # far as the pipe holds, and the BrokenPipeError then surfaces here
        # rather than as "Exception ignored while flushing sys.stdout".
        sys.stdout.flush()
        flush_note_count()
    except BrokenPipeError:
        # `ls --all | head -1` closes stdout under us. Point what is left at
        # /dev/null so the interpreter's shutdown flush cannot add a second
        # traceback to a run whose JSON already went out.
        os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
        sys.exit(1)
    except Exception as e:
        # The one promise this wrapper makes is that stdout is JSON. A payload
        # shape nobody predicted should not be able to break it with a traceback
        # next to a write that already landed: the traceback goes to stderr where
        # it is still readable, and a caller parsing stdout gets an error object.
        traceback.print_exc(file=sys.stderr)
        print(json.dumps({"error": f"utils/tea.py crashed: "
                                   f"{type(e).__name__}: {e}"}))
        flush_note_count()
        sys.exit(1)

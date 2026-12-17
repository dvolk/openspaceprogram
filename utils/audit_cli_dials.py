#!/usr/bin/env python3
"""audit_cli_dials.py -- every numeric dial must accept its own shipped default.

The bug (#1589, and three more found by this scan): a GameArgs field defaults to a
sentinel like -1 meaning "as authored", while the option's own CLI11 validator
starts at 0. CLI11 never validates a default, so the game runs fine and NOTHING is
wrong until a person reads --help and types the sentinel back, at which point the
parser refuses the value the game itself ships with. Sweeps that pass every dial
explicitly hit it too.

Rules that FAIL:
  * a field's default lies outside its option's validator;
  * the help text documents a magic value ("N =") the validator refuses.
Rules that only NOTE: help prose states its own bounds (eg "try 32..256") that
differ from the check -- usually an invitation, not a domain; and a WHITELIST entry
that has stopped being needed.

The scan reads only `add_option("--x", args.FIELD, ...)` forms, and the summary says
how many add_option calls it did NOT judge, so the count cannot quietly shrink.
"""
import math
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLI_CPP, CLI_H = os.path.join(ROOT, 'src', 'cli.cpp'), os.path.join(ROOT, 'src', 'cli.h')

# Defaults the parser need not accept, with why. -1 here is internal bookkeeping
# (cli_given covers it), never something --help invites you to type.
WHITELIST = {'--sim-steps': '-1 = "not given"; the help never invites a negative'}

# CLI11's PositiveNumber is Range(denorm_min, max): it refuses 0.
DENORM_MIN = 5e-324


def statement(src, start):
    """The whole call up to the first ';' at paren depth 0, as (code, literals) --
    the validator is chained (`->check(...)`) AFTER add_option(...) closes, so the
    option is the statement, not the call. Comments and string bodies are kept
    apart on purpose: help text is full of parentheses and semicolons that must
    not steer the depth walk, and a comment mentioning `CLI::Range(0,50000)` must
    not be read as the live validator."""
    code, lits, depth, i, n = [], [], 0, start, len(src)
    while i < n:
        c = src[i]
        if c == '"':
            j = i + 1
            while j < n and src[j] != '"':
                j += 2 if src[j] == '\\' else 1
            lits.append(src[i + 1:j])
            i = j + 1
            code.append('""')          # keep the arg separator, drop the contents
            continue
        if c == '/' and i + 1 < n and src[i + 1] == '/':
            while i < n and src[i] != '\n':
                i += 1
            continue
        if c == '/' and i + 1 < n and src[i + 1] == '*':
            end = src.find('*/', i + 2)
            i = n if end < 0 else end + 2
            continue
        if c == '(':
            depth += 1
        elif c == ')':
            depth -= 1
        elif c == ';' and depth == 0:
            code.append(';')
            return ''.join(code), lits
        code.append(c)
        i += 1
    return ''.join(code), lits


def number(text):
    """A C++ numeric literal as a float: strips the f/F suffix, maps inf."""
    if text is None:
        return None
    text = text.strip()
    if text in ('inf', 'INFINITY'):
        return math.inf
    try:
        return float(text.rstrip('fF'))
    except ValueError:
        return None


def bounds(stmt):
    """(lo, hi) from the option's numeric validator; ('named', text) when the
    bounds are constexpr names resolved at compile time (--terrain-px uses
    kTerrainPxMin/Max, which settings.h and gameui.cpp static_assert); None when
    the option has no numeric validator."""
    m = re.search(r'CLI::Range\(([^)]*)\)', stmt)
    if m:
        parts = m.group(1).split(',')
        if len(parts) != 2:
            return ('named', m.group(1).strip())
        lo, hi = number(parts[0]), number(parts[1])
        if lo is None or hi is None:
            return ('named', m.group(1).strip())
        return (lo, hi)
    if 'CLI::NonNegativeNumber' in stmt:
        return (0.0, math.inf)
    if 'CLI::PositiveNumber' in stmt:
        return (DENORM_MIN, math.inf)
    return None


def game_args_defaults(hdr):
    """Defaults declared inside `struct GameArgs`, which is what every judged
    option binds to. Header-wide would let a same-named field in another struct
    overwrite the real one."""
    m = re.search(r'struct GameArgs\s*\{', hdr)
    if not m:
        return {}
    depth, i = 1, m.end()
    while i < len(hdr) and depth:
        if hdr[i] == '{':
            depth += 1
        elif hdr[i] == '}':
            depth -= 1
        i += 1
    body = hdr[m.end():i]
    out = {}
    for f in re.finditer(r'^\s*[A-Za-z_][\w:<>,\s]*?(\w+)\s*=\s*([^;{]+);', body, re.M):
        out[f.group(1)] = f.group(2).strip()
    return out


def main():
    dump = '--dump' in sys.argv
    check = '--check' in sys.argv
    cli = open(CLI_CPP).read()
    defaults = game_args_defaults(open(CLI_H).read())

    fails, notes, blind, unbound, guarded, judged = [], [], [], [], 0, 0
    # `opt = add_option(...); opt->check(...)` is a separate statement this scan
    # does not judge, so the receiver gets named rather than the counts shrinking.
    # The chained spelling has no receiver, so it does not match here.
    split = [s.group(1) for s in
             re.finditer(r'([A-Za-z_]\w*)\s*->\s*check\(\s*CLI::(Range|NonNegativeNumber|PositiveNumber)',
                         cli)]
    for m in re.finditer(r'add_option\(', cli):
        stmt, lits = statement(cli, m.start())
        head = cli[m.start():m.start() + 160]
        binding = re.match(r'add_option\("(-[\w.,-]+)",\s*args\.(\w+),', head)
        rg = bounds(stmt)
        if rg is None:
            continue
        guarded += 1
        if not binding:
            # Bound to a local, or registered as `opt = add_option(...)` with the
            # check on the next line: not judged, and said out loud.
            unbound.append(' '.join(head.split()))
            continue
        judged += 1
        flag, field = binding.group(1), binding.group(2)
        if isinstance(rg, tuple) and rg[0] == 'named':
            blind.append((flag, f'named bounds ({rg[1]})'))
            continue
        lo, hi = rg
        help_txt = ' '.join(lits)
        dflt = defaults.get(field)
        dv = number(dflt)
        # Any magic value the help documents, eg "-1 = the shipped value".
        bad_sent = [s for s in re.findall(r'(?<![\w.])(-?\d+(?:\.\d+)?)\s*=', help_txt)
                    if number(s) is not None and not (lo <= float(s) <= hi)]
        why = None
        if dv is None:
            blind.append((flag, field))     # a vector or expression default: unjudged
        elif not (lo <= dv <= hi) and flag not in WHITELIST:
            why = f'shipped default {dflt} refused by validator [{lo}, {hi}]'
        if bad_sent and why is None:
            why = f'help documents {bad_sent}, refused by validator [{lo}, {hi}]'
        prose = [f'{a}-{b}' for a, b in
                 re.findall(r'(?<![\w.])(\d+(?:\.\d+)?)\s*(?:-|\.\.)\s*(\d+(?:\.\d+)?)(?![\w.])',
                            help_txt)
                 if number(a) is not None and number(b) is not None
                 and (float(a), float(b)) != (lo, hi) and float(a) < float(b)]
        stale_wl = flag in WHITELIST and dv is not None and lo <= dv <= hi
        if dump:
            print(f'{flag:24s} [{lo}, {hi}] default={dflt}'
                  + (f'  FAIL: {why}' if why else '')
                  + (f'  (whitelisted: {WHITELIST[flag]})' if flag in WHITELIST else ''))
        if why:
            fails.append((flag, why))
        elif stale_wl:
            notes.append((flag, ['whitelist entry no longer needed'], (lo, hi)))
        elif prose:
            notes.append((flag, prose, (lo, hi)))

    for flag, why in fails:
        print(f'FAIL {flag}: {why}')
    if split:
        print(f'note validators reached via a named option variable are not judged: {split}')
    for flag, prose, rg in notes:
        print(f'note {flag}: {prose} vs validator {rg}')
    print(f'{judged} judged dials of {guarded} with numeric validators'
          f' ({len(unbound)} not judged: {unbound}); {len(fails)} fail, '
          f'{len(notes)} notes, {len(blind)} unjudged defaults: {[f for f, _ in blind]}')
    return 1 if (check and fails) else 0


if __name__ == '__main__':
    sys.exit(main())

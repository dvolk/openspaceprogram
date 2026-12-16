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
Rule that only NOTES: help prose states its own bounds (eg "try 32..256") that
differ from the check -- usually an invitation, not the domain.

Usage: audit_cli_dials.py [--check] [--dump]   (--check exits 1 on a failure)
"""
import math
import re
import sys

CLI_CPP, CLI_H = 'src/cli.cpp', 'src/cli.h'

# Defaults the parser need not accept, with why. -1 here is internal bookkeeping
# (cli_given covers it), never something --help invites you to type.
WHITELIST = {'--sim-steps': '-1 = "not given"; the help never invites a negative'}


def statement(src, start):
    """The whole call, up to the first ';' at paren depth 0 -- the validator is
    chained (`->check(...)`) AFTER add_option(...) closes, so the option is the
    statement, not the call. String literals are skipped: help text is full of
    parentheses and semicolons."""
    depth, i, in_str = 0, start, False
    while i < len(src):
        c = src[i]
        if in_str:
            if c == '\\':
                i += 1
            elif c == '"':
                in_str = False
        elif c == '"':
            in_str = True
        elif c == '(':
            depth += 1
        elif c == ')':
            depth -= 1
        elif c == ';' and depth == 0:
            return src[start:i + 1]
        i += 1
    return src[start:]


def number(text):
    """A C++ numeric literal as a float: strips the f/F suffix, maps inf."""
    text = text.strip()
    if text in ('inf', 'INFINITY'):
        return math.inf
    try:
        return float(text.rstrip('fF'))
    except ValueError:
        return None


def bounds(stmt):
    """(lo, hi) from the option's numeric validator; ('named', text) when the
    bounds are constexpr names the game resolves at compile time (--terrain-px
    uses kTerrainPxMin/Max, which settings.h and gameui.cpp static_assert); None
    when the option has no numeric validator."""
    m = re.search(r'CLI::Range\(([^)]*)\)', stmt)
    if m:
        parts = m.group(1).split(',')
        if len(parts) != 2:
            return ('named', m.group(1).strip())
        lo, hi = number(parts[0]), number(parts[1])
        return (lo, hi) if lo is not None and hi is not None else ('named', m.group(1).strip())
    if 'CLI::NonNegativeNumber' in stmt:
        return (0.0, math.inf)
    if 'CLI::PositiveNumber' in stmt:
        return (0.0, math.inf)
    return None


def main():
    dump = '--dump' in sys.argv
    check = '--check' in sys.argv
    cli = open(CLI_CPP).read()
    hdr = open(CLI_H).read()
    defaults = {}
    for m in re.finditer(r'^\s*[A-Za-z_][\w:<>,\s]*?(\w+)\s*=\s*([^;{]+);', hdr, re.M):
        defaults[m.group(1)] = m.group(2).strip()

    fails, notes, blind, guarded = [], [], [], 0
    for m in re.finditer(r'add_option\("(-[\w.,-]+)",\s*args\.(\w+),', cli):
        flag, field = m.group(1), m.group(2)
        stmt = statement(cli, m.start())
        rg = bounds(stmt)
        if rg is None:
            continue
        guarded += 1
        if isinstance(rg, tuple) and rg[0] == 'named':
            blind.append((flag, f'named bounds ({rg[1]})'))
            continue
        lo, hi = rg
        help_txt = ' '.join(re.findall(r'"([^"]*)"', stmt))
        dflt = defaults.get(field)
        dv = number(dflt) if dflt is not None else None
        # Any magic value the help documents, eg "-1 = the shipped value".
        bad_sent = [s for s in re.findall(r'(?<![\w.])(-?\d+(?:\.\d+)?)\s*=', help_txt)
                    if number(s) is not None and not (lo <= float(s) <= hi)]
        why = None
        if dv is None and field not in ('terrain_pal_lat',):
            blind.append((flag, field))     # a vector/expression default: unjudged
        elif not (lo <= dv <= hi) and flag not in WHITELIST:
            why = f'shipped default {dflt} refused by validator [{lo}, {hi}]'
        if bad_sent and why is None:
            why = f'help documents {bad_sent}, refused by validator [{lo}, {hi}]'
        prose = [f'{a}-{b}' for a, b in
                 re.findall(r'(?<![\w.])(\d+(?:\.\d+)?)\s*(?:-|\.\.)\s*(\d+(?:\.\d+)?)(?![\w.])',
                            help_txt)
                 if number(a) is not None and number(b) is not None
                 and (float(a), float(b)) != (lo, hi) and float(a) < float(b)]
        if dump:
            print(f'{flag:24s} [{lo}, {hi}] default={dflt}'
                  + (f'  FAIL: {why}' if why else '')
                  + (f'  (whitelisted: {WHITELIST[flag]})' if flag in WHITELIST else ''))
        if why:
            fails.append((flag, why, ''))
        elif prose:
            notes.append((flag, prose, (lo, hi)))

    for flag, why, extra in fails:
        print(f'FAIL {flag}: {why} {extra}')
    for flag, prose, rg in notes:
        print(f'note {flag}: help says {prose}, validator is {rg}')
    print(f'{guarded} guarded dials; {len(fails)} fail, {len(notes)} prose notes, '
          f'{len(blind)} unjudged defaults: {[f for f, _ in blind]}')
    return 1 if (check and fails) else 0


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""fixture_drift.py -- how far behind the shipped world is the frozen e2e one?

Every flight case boots e2e/fixtures/world through --res-overlay (#1542), so tuning
res/ cannot redden the bed. That is the design. What the design does not have is a
way to know the freeze has gone stale: the fixture's Earth is a copy made by hand,
and a palette move in res/systems (#1584's sea shelf, #1599's latitude ramp) leaves
the bed measuring a planet the player never gets. That is only wrong when nobody can
say it -- so this says it, in one command.

  fixture_drift.py            report the drift; exit 0 (drift is the design)
  fixture_drift.py --refresh  copy the shipped world into the fixture and print what
                              moved, for when the substrate is meant to follow. This
                              fills an overlay hole too, which is the one refresh that
                              cannot redden a case: that file was flying shipped anyway.

Exits nonzero only on a structural surprise: a shipped system file with no fixture
counterpart (an overlay hole -- the case would silently fly the shipped world while
the author believes it flies the frozen one), or a file that does not parse.
"""
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.join(ROOT, 'res', 'systems')
FIXTURE = os.path.join(ROOT, 'e2e', 'fixtures', 'world', 'res', 'systems')


def leaf_paths(a, b, prefix=''):
    """Dotted paths where the two JSON trees disagree, shallow-first: a body's
    'surface.sea_shelf_depth' is the shape worth naming, not 2.5 kB of text."""
    if isinstance(a, dict) and isinstance(b, dict):
        out = []
        for k in sorted(set(a) | set(b)):
            p = f'{prefix}.{k}' if prefix else k
            if k not in a or k not in b:
                out.append(p)
            else:
                out.extend(leaf_paths(a[k], b[k], p))
        return out
    if isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            return [prefix + f'[{len(a)} != {len(b)}]']
        out = []
        for i, (x, y) in enumerate(zip(a, b)):
            out.extend(leaf_paths(x, y, f'{prefix}[{i}]'))
        return out
    return [] if a == b else [prefix]


def copy_in(repo_p, fix_p):
    """Raw bytes, so the fixture keeps whatever formatting the generator wrote."""
    with open(repo_p) as src, open(fix_p, 'w') as dst:
        dst.write(src.read())


def main():
    refresh = '--refresh' in sys.argv
    if not os.path.isdir(FIXTURE):
        print(f'error: no fixture at {FIXTURE}')
        return 1
    problems, holes_fixed, total, files = [], [], 0, 0
    for name in sorted(os.listdir(REPO)):
        if not name.endswith('.json'):
            continue
        repo_p, fix_p = os.path.join(REPO, name), os.path.join(FIXTURE, name)
        if not os.path.exists(fix_p):
            if refresh:
                # The hole is the one drift that cannot redden a case: with no
                # counterpart the overlay never applied and the case already flew
                # shipped. Freezing it is the fix, so refresh does it.
                copy_in(repo_p, fix_p)
                holes_fixed.append(name)
            else:
                problems.append(f'{name}: no fixture counterpart -- this file flies SHIPPED')
            continue
        try:
            repo_j, fix_j = json.load(open(repo_p)), json.load(open(fix_p))
        except json.JSONDecodeError as e:
            problems.append(f'{name}: does not parse ({e})')
            continue
        bodies = repo_j.get('bodies') if isinstance(repo_j, dict) else None
        fbodies = fix_j.get('bodies') if isinstance(fix_j, dict) else None
        rows = []
        if isinstance(bodies, list) and isinstance(fbodies, list):
            fby = {b.get('name'): b for b in fbodies if isinstance(b, dict)}
            for b in bodies:
                if not isinstance(b, dict):
                    continue
                fb = fby.get(b.get('name'))
                if fb is None:
                    rows.append((b.get('name'), ['absent from the fixture']))
                    continue
                paths = leaf_paths(b, fb)
                if paths:
                    rows.append((b.get('name'), paths))
            for name_only in set(fby) - {b.get('name') for b in bodies if isinstance(b, dict)}:
                rows.append((name_only, ['fixture-only body']))
        else:
            rows = [('(whole file)', leaf_paths(repo_j, fix_j))]
        if rows:
            total += sum(len(p) for _, p in rows)
            print(f'{name}')
            for body, paths in rows:
                shown = paths[:8] + ([f'... +{len(paths) - 8} more'] if len(paths) > 8 else [])
                print(f'  {body}: ' + ', '.join(shown))
        if refresh and rows:
            copy_in(repo_p, fix_p)
            files += 1
    if refresh:
        if holes_fixed:
            print('filled overlay holes: ' + ', '.join(holes_fixed))
        print(f'refreshed {files} file(s), {total} disagreeing path(s)'
              if files else f'nothing to copy: {REPO} and {FIXTURE} already agree')
    else:
        print(f'{total} disagreeing path(s); the bed flies the fixture for these files')
    for p in problems:
        print('PROBLEM ' + p)
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())

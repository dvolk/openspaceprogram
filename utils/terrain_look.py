#!/usr/bin/env python3
"""Appearance rig: judge a terrain change on pixels, not on prose (#1568).

    sites  --body Kerbin                 find poses from the height field
    run    [--poses poses.json] [...]    shoot a corpus, print the pair table
    diff   A.png B.png                   metrics for one pair
    table  [--base B] [--vs V]           score stored variants against a base
    split  [--base B] [--vs V]           sky vs ground luma by FRAME ROW (#1589)

WHAT THE NUMBERS MEAN. They say HOW MUCH a frame moved and at what image scale
(Grad fine/mid/coarse), not whether it moved for the better. The pair of PNGs is
the evidence; the table only says where to look and catches a change that moved
nothing. A diff of 0.000 over a mesh change means the mesh is not what the frame
was reading -- which is a result, not a broken rig.

WHAT THE BED IS BLIND TO: it pins the sim (--time-accel 0, fixed frames), so it
cannot see anything time-dependent -- collider arrival, async build cost, the
sun moving. It frames a still landscape, so it is blind to motion artefacts
(popping during a flight) and to anything off-axis. A pose on the night side
scores as a perfect no-op, so `run` reads the engine's [sun] elevation for the
place and advances the clock until the star is up: pixels cannot make that call,
because a shadowed foreground measures as dark as a body turned away.

POSES come from the game's own height signal (--terrain-transect, whose cut
planes are the constants in terrainaudit.cpp:40), so a pose is a place, stated as
lon/lat/clear -- not a world coordinate that rots when the body spins or the
seed changes. A pose may also carry "flags": {name: value}, appended to that pose's
command; a LIST value is one argv per element, which is how a two-value option
(--terrain-water GLINT WAVE) or a bare switch (empty list, e.g. --no-ocean) gets in.

DETERMINISM: two runs of one pose at 240 frames gave byte-identical PNGs
--repeat 2 re-bills that, because a rig that cannot repeat a frame cannot
attribute a change to the mesh.
"""
import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, 'tmp', 'appear')

# The great-circle planes of --terrain-transect (terrainaudit.cpp kTransectPlane).
# Copy, not import: the rig must be able to name a place without the game.
CUTS = [((1, 0, 0), (0, 1, 0)),
        ((1, 0, 0), (0, 0, 1)),
        ((0, 1, 0), (0, 0, 1)),
        (tuple(map(lambda x: x / math.sqrt(3), (1, 1, 1))),
         tuple(map(lambda x: x / math.sqrt(6), (1, -2, 1))))]


def run_game(args, data_dir, timeout=600):
    env = dict(os.environ, SDL_VIDEODRIVER='offscreen')
    cmd = ['./osp', '--data-dir', data_dir] + args
    r = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True,
                       timeout=timeout)
    return r.stdout + r.stderr


def shot_dir(data_dir):
    return os.path.join(data_dir, 'screenshots')


def collect(data_dir, name):
    """Move the run's shot to OUT/<name>.png. One shot per run, so newest wins."""
    d = shot_dir(data_dir)
    files = sorted(os.listdir(d)) if os.path.isdir(d) else []
    if not files:
        return None
    src = os.path.join(d, files[-1])
    dst = os.path.join(OUT, name + '.png')
    shutil.move(src, dst)
    return dst


NUM_RE = re.compile(r'([a-z_]+)=(-?[0-9.]+(?:e-?[0-9]+)?)')
SUN_RE = re.compile(r'\[sun\] .*?elev=([-+]?\d*\.?\d+|-) deg')


def sun_elev(log):
    """[deg] The star's elevation over the pose, from the game's [sun] row: the
    only honest "is this place lit". Whole-frame luma is not -- measured on one
    ocean pose, a night frame whose sky still glowed ran a mean of 37.6, above
    the --min-lit floor, with a ground that measured 2.6. None if the row is
    absent, so the luma fallback keeps an older build working."""
    last = None
    for line in log.splitlines():
        m = SUN_RE.search(line)
        if m:
            last = m.group(1)
    return None if last is None or last == '-' else float(last)


DAYS = {}


def body_day(system, body):
    """[s] The body's ROTATION period, read from the system JSON it is being shot in.
    The night retry steps a quarter of a day, so an authored guess is a live bug: 10800
    for Kerbin (21555 s) walks only 135 degrees and every shot comes out at night."""
    key = (system or 'res/systems/ksp_system.json', body)
    if key not in DAYS:
        day = 21600.0
        try:
            doc = json.load(open(os.path.join(ROOT, key[0])))
            for b in doc.get('bodies', []):
                if b.get('name') == body:
                    w = b.get('rotating', {}).get('rot_ang_speed')
                    if w:
                        day = 2 * math.pi / w
                    break
        except (OSError, ValueError):
            pass
        DAYS[key] = day
    return DAYS[key]


def tree_state(log):
    """Last --terrain-log row. The rig scores a MESH, so it has to know the mesh
    actually drilled: #1573 is a window-height cliff where the LOD never
    subdivides the face under the camera, and a frame from that is a 640 km ball
    with the detail texture painted on it."""
    rows = [l for l in log.splitlines()
            if l.startswith('[terrain]') and 'patches=' in l]
    if not rows:
        return None
    return {k: float(v) for k, v in NUM_RE.findall(rows[-1])}


def pose_args(p, width, height, frames, shot_ms, system=''):
    # --sim-steps is FRAME-clocked: an event at or after frames/hz ms can never
    # fire, and the game says so in a NOTE. Budget from the frame count, hz=60.
    budget_ms = int(frames / 60.0 * 1000)
    if shot_ms is None:
        shot_ms = int(budget_ms * 0.8)
    elif shot_ms >= budget_ms:
        print(f"  shot at {shot_ms} ms is past the {budget_ms} ms frame budget; "
              f"firing at {int(budget_ms * 0.8)} ms")
        shot_ms = int(budget_ms * 0.8)
    a = []
    if system:
        # Earth lives in solar_system.json, not the default system: a corpus that
        # cannot name its system cannot shoot a mapped body at all.
        a += ['--system', system]
    a += ['--width', str(width), '--height', str(height),
         '--startship', f"test,res/ships/racer.json,{p['body']},pad",
         '--start-time', str(p.get('time', 0)),
         '--free-cam-llh', str(p['lon']), str(p['lat']), str(p['clear']),
         '--free-cam-look', str(p.get('az', 0)), str(p.get('el', -4.0)),
         '--sun-place', str(p['lon']), str(p['lat']),
         '--time-accel', '0', '--sim-steps', str(frames), '--terrain-log',
         '--sim-press', f'{int(shot_ms * 0.3)},0,TAB',
         '--sim-press', f'{shot_ms},0,F12']
    for k, v in p.get('flags', {}).items():
        # --flag NAME=VALUE splits on spaces for the CLI, but a pose JSON's flags
        # dict is keyed however the author wrote it; accept both spellings. A JSON
        # LIST is one argv per element, which is how a multi-value option like
        # --terrain-water GLINT WAVE gets here at all ("1 1" is not a double).
        flag = k if k.startswith('--') else '--' + k
        a += [flag] + ([str(x) for x in v] if isinstance(v, list) else [str(v)])
    return a


def clear_shots(data_dir):
    """One shot per run means the newest file is THIS run's -- only if the last
    run's is gone. A stale PNG silently scores the wrong frame."""
    d = shot_dir(data_dir)
    if os.path.isdir(d):
        shutil.rmtree(d)


def luma(path):
    return np.asarray(Image.open(path).convert('L'), dtype=np.float64)


def bands_box(a, r):
    """Mean over a separable box, numpy-only (no scipy in this repo's env).
    Edge padding, because zero padding makes every mean an average over a grid
    that is ~20% outside the image: a 17 px box then reads 13% under a 1 px box
    for content that never changed (#1577)."""
    if r <= 0:
        return a
    p = np.pad(a, ((r, r), (r, r)), mode='edge')
    c = np.pad(np.cumsum(np.cumsum(p, axis=0), axis=1), ((1, 0), (1, 0)))
    w = 2 * r + 1
    return (c[w:, w:] - c[:-w, w:] - c[w:, :-w] + c[:-w, :-w]) / float(w * w)


def grad_mag(a):
    return np.hypot(np.diff(a, axis=1, prepend=a[:, :1]),
                    np.diff(a, axis=0, prepend=a[:1, :]))


def bands(img):
    """Band-passed |grad|: blur the IMAGE first, then difference the energies,
    so the three columns answer three wavelengths instead of quoting one
    gradient field three times (#1577). Fine is where the detail texture lives
    (its texel pitch on the ground is 0.25 m landed / 32 m flying); mid and
    coarse are where the mesh's shape lives."""
    e = [grad_mag(img if r == 0 else bands_box(img, r)).mean()
         for r in (0, 2, 8)]
    return [e[0] - e[1], e[1] - e[2], e[2]]


def ground_mask(rgb):
    r, g, b = rgb[..., 0].astype(np.int32), rgb[..., 1].astype(np.int32), rgb[..., 2].astype(np.int32)
    return (b <= r + 20) | (b < 90)


def ground_frac(rgb):
    """Sky is bright and blue-dominant; ground and sea are not. A shot with no
    ground in frame is a FAILED shot, not an appearance result -- the coarse
    --terrain-px variants do exactly that, and the rms would read as a big
    improvement while the ground simply left the frustum."""
    return float(ground_mask(rgb).mean())


def ground_luma(rgb, lum):
    """Mean luma over the pixels the sky test calls ground. Reported, never
    judged: at night the dark sky counts as ground, so this says more about the
    sky than the terrain. Whether a place is lit comes from the engine's
    --sun-place row, not from pixels."""
    m = ground_mask(rgb)
    return float(lum[m].mean()) if m.any() else 0.0


def band_luma(path, frac):
    """(sky, ground) mean luma by FRAME POSITION: the top and bottom `frac` of the
    rows. Deliberately colour-blind, because the sky test above is not and a dusk
    frame fails it both ways: toward the sun the dome is red-dominant (measured
    53.5/42.9/39.5), so `b <= r + 20` files it as ground, and a dusk dome away from
    the sun is under 90, so the other clause does. Only honest for a pose aimed at
    the horizon, which is what the dusk corpus is.

    This is the PNG-side twin of lookBands() in src/lookhist.h, which weighs the same
    two bands inside the engine and prints them as [lookhist] (#1506); the two are
    equal only when n*frac is a whole number, so keep frac at 0.25 -- the shipped
    default on both sides -- if a number here is meant to match a number there."""
    L = luma(path)
    n = L.shape[0]
    sky, gnd = L[:int(n * frac)], L[int(n * (1.0 - frac)):]
    return (float(sky.mean()), float(gnd.mean()), float(gnd.std()),
            float(100.0 * (gnd > 0).mean()))


def horizon_row(rgb):
    """Topmost row where half the scanline is ground. None = nothing to horizon."""
    sky = ground_frac(rgb)
    if sky < 0.02:
        return None
    for j in range(rgb.shape[0]):
        if ground_frac(rgb[j:j + 1, :, :]) > 0.5:
            return j / rgb.shape[0]
    return None


def metrics(a, b):
    ra, rb = rgb_img(a), rgb_img(b)
    if ra.shape != rb.shape:
        return None
    ia, ib = luma(a), luma(b)
    d = ib - ia
    ga, gb = bands(ia), bands(ib)
    return dict(px=float((d != 0).mean()) * 100.0,
                rms=float(np.sqrt((d * d).mean())),
                maxd=float(np.abs(d).max()),
                gnd_a=ground_frac(ra), gnd_b=ground_frac(rb),
                lum_a=ground_luma(ra, ia), lum_b=ground_luma(rb, ib),
                hzr_a=horizon_row(ra), hzr_b=horizon_row(rb),
                fine_a=ga[0], fine_b=gb[0],
                mid_a=ga[1], mid_b=gb[1],
                coarse_a=ga[2], coarse_b=gb[2])


def rgb_img(path):
    return np.asarray(Image.open(path).convert('RGB'))


def cmd_diff(a, b):
    m = metrics(a, b)
    if m is None:
        print('shapes differ -- not comparable')
        return 1
    print(f"{a}\n{b}")
    print(f"  pixels changed  {m['px']:6.2f}%   rms luma {m['rms']:7.3f}   "
          f"max {m['maxd']:6.1f}")
    print(f"  ground luma     {m['lum_a']:7.2f} -> {m['lum_b']:7.2f}")
    for tag, k in (('fine', 'fine'), ('mid', 'mid'), ('coarse', 'coarse')):
        print(f"  grad {tag:6s}  {m[k + '_a']:8.3f} -> {m[k + '_b']:8.3f}   "
              f"({(m[k + '_b'] - m[k + '_a']) / max(m[k + '_a'], 1e-9) * 100:+7.1f}%)")
    return 0


def cmd_sites(ns):
    body = ns.body
    sysargs = ['--system', ns.system] if ns.system else []
    log = run_game(sysargs + ['--terrain-transect', f'{body},4,{ns.samples}'],
                   os.path.join(OUT, 'probe'))
    rows = {}
    for line in log.splitlines():
        f = line.split()
        if len(f) >= 5 and f[0] == '[ttrn]' and f[1] == 'S':
            try:
                rows[(int(f[2]), int(f[3]))] = float(f[4])
            except ValueError:
                continue   # the "S circle i asl_full" header
    if not rows:
        print('no [ttrn] rows; the transect did not run. Tail:')
        print('\n'.join(log.splitlines()[-12:]))
        return 1

    dtheta = 2.0 * math.pi / max(256, ns.samples)
    step_m = 0.0
    for line in log.splitlines():
        if '[ttrn] v1 ' in line:
            for tok in line.split():
                if tok.startswith('step_m='):
                    step_m = float(tok.split('=', 1)[1])
    pts = []
    for (c, i), asl in rows.items():
        a = dtheta * i
        u, v = CUTS[c % 4]
        d = tuple(math.cos(a) * u[k] + math.sin(a) * v[k] for k in range(3))
        lat = math.degrees(math.asin(max(-1.0, min(1.0, d[1]))))
        lon = math.degrees(math.atan2(-d[2], d[0])) % 360.0
        pts.append(dict(cut=c, i=i, lon=lon, lat=lat, asl=asl))
    pts.sort(key=lambda p: (p['cut'], p['i']))

    picks = []
    for c in sorted(set(p['cut'] for p in pts)):
        line = [p for p in pts if p['cut'] == c]
        # Steepest neighbour drop: the cliff this cut runs along.
        k = max(range(len(line) - 1),
                key=lambda j: abs(line[j + 1]['asl'] - line[j]['asl']))
        hi = max(line, key=lambda p: p['asl'])
        j = next((q for q in range(len(line) - 1)
                  if line[q]['asl'] < 0.0 <= line[q + 1]['asl']), None)
        picks.append(dict(name=f"c{c}-cliff", body=body, lon=round(line[k]['lon'], 4),
                          lat=round(line[k]['lat'], 4), clear=120,
                          drop=round(abs(line[k + 1]['asl'] - line[k]['asl']), 1),
                          asl=round(line[k]['asl'], 1), az=90.0, el=-6.0))
        picks.append(dict(name=f"c{c}-peak", body=body, lon=round(hi['lon'], 4),
                          lat=round(hi['lat'], 4), clear=120,
                          drop=0.0, asl=round(hi['asl'], 1), az=90.0, el=-6.0))
        if j is not None:
            picks.append(dict(name=f"c{c}-coast", body=body,
                              lon=round(line[j]['lon'], 4), lat=round(line[j]['lat'], 4),
                              clear=30, drop=0.0, asl=round(line[j]['asl'], 1),
                              az=90.0, el=-3.0))
    for p in picks:
        print(f"{p['name']:12s} lon {p['lon']:9.4f} lat {p['lat']:8.4f} "
              f"ground {p['asl']:8.1f} m asl   step {step_m:.0f} m")
    with open(ns.json, 'w') as f:
        json.dump(picks, f, indent=1)
    print(f"wrote {ns.json}")
    return 0


def shot_name(p, variant):
    """Two corpora can both hold a pose called 'skim'. Without the body in the
    filename, one table row silently scores against the other body's frame."""
    return f"{p['body']}_{p['name']}_{variant}"


def cmd_table(ns):
    """One row per (pose, variant): how far the frame moved from --base, and
    which image scale moved. Nothing here says better -- see the header."""
    poses = json.load(open(ns.poses))
    hdr = f"{'pose':8s} {'vs':9s} {'px%':>6s} {'rms':>6s} {'maxd':>5s} " \
          f"{'gnd% base->var':>17s} {'luma base->var':>14s} " \
          f"{'hzr base->var':>14s} " \
          f"{'fine':>6s} {'mid':>6s} {'coarse':>6s}"
    print(hdr)
    print('-' * len(hdr))
    for p in poses:
        a = os.path.join(OUT, shot_name(p, ns.base) + '.png')
        if not os.path.isfile(a):
            print(f"{p['name']:8s} no base shot {a}")
            continue
        for v in ns.vs:
            b = os.path.join(OUT, shot_name(p, v) + '.png')
            if not os.path.isfile(b):
                print(f"{p['name']:8s} {v:9s} MISSING {b}")
                continue
            m = metrics(a, b)
            if m is None:
                print(f"{p['name']:8s} {v:9s} shape mismatch")
                continue
            fmt = lambda x: '-' if x is None else f"{x:.3f}"
            flag = '  NO GROUND' if min(m['gnd_a'], m['gnd_b']) < 0.05 else ''
            clk = os.path.join(OUT, f"clock_{p['body']}_{p['name']}.json")
            if os.path.isfile(clk) and not json.load(open(clk)).get('lit', True):
                flag += '  NIGHT -- measures nothing'
            print(f"{p['name']:8s} {v:9s} {m['px']:6.2f} {m['rms']:6.3f} "
                  f"{m['maxd']:5.0f} "
                  f"{m['gnd_a'] * 100:7.1f} -> {m['gnd_b'] * 100:6.1f}  "
                  f"{m['lum_a']:6.1f} -> {m['lum_b']:6.1f}  "
                  f"{fmt(m['hzr_a']):>6s} -> {fmt(m['hzr_b']):<6s} "
                  f"{m['fine_b'] / m['fine_a']:6.3f} {m['mid_b'] / m['mid_a']:6.3f} "
                  f"{m['coarse_b'] / m['coarse_a']:6.3f}{flag}")
    print("gnd% = share of frame that is not sky; luma = mean luma of those "
          "pixels (a fall in it can be the sky, not the ground); hzr = horizon "
          "row as a fraction of frame height. A NO GROUND row is a failed shot: "
          "its rms means nothing. A NIGHT row was shot on the night side, and "
          "means nothing for the same reason (clock_*.json beside the PNG).")
    print("grad columns are variant/base ratios of BAND-PASSED |grad|: the energy "
          "after 0, 2 and 8 px blur, differenced. fine = detail sharper than ~4 "
          "screen px (the texture's scale), mid = 4-16 px, coarse = broader shape. "
          "Screen px are not ground metres, so compare a variant only against the "
          "same pose; >1 means the variant put MORE energy in that band.")
    return 0


def cmd_split(ns):
    """The dusk instrument (#1589): sky luma and ground luma split by FRAME ROW, so a
    dusk dome cannot be counted as ground. One row per (pose, variant)."""
    poses = json.load(open(ns.poses))
    hdr = f"{'pose':9s} {'sun':>8s} {'sky base->var':>16s} " \
          f"{'ground base->var':>19s} {'ground sd base->var':>22s} " \
          f"{'ground >0 base->var':>21s} {'g/sky base->var':>19s}"
    print(hdr)
    print('-' * len(hdr))
    for p in poses:
        a = os.path.join(OUT, shot_name(p, ns.base) + '.png')
        if not os.path.isfile(a):
            print(f"{p['name']:9s} no base shot {a}")
            continue
        clk = os.path.join(OUT, f"clock_{p['body']}_{p['name']}.json")
        sun, lit = None, True
        if os.path.isfile(clk):
            c = json.load(open(clk))
            sun, lit = c.get('sun'), bool(c.get('lit', True))
        sun_s = f"{sun:+8.1f}" if sun is not None else f"{'-':>8s}"
        night = '' if lit else '  NIGHT -- measures nothing'
        sa = band_luma(a, ns.frac)
        for v in ns.vs:
            b = os.path.join(OUT, shot_name(p, v) + '.png')
            if not os.path.isfile(b):
                print(f"{p['name']:9s} {v:9s} MISSING {b}")
                continue
            if luma(a).shape != luma(b).shape:
                # The row split is a fraction of the frame, so two differently
                # sized frames are not even reading the same band of sky.
                print(f"{p['name']:9s} {v:9s} shape mismatch")
                continue
            sb = band_luma(b, ns.frac)
            print(f"{p['name']:9s} {sun_s} "
                  f"{sa[0]:7.2f} -> {sb[0]:6.2f}   "
                  f"{sa[1]:8.2f} -> {sb[1]:6.2f}   "
                  f"{sa[2]:6.2f} -> {sb[2]:5.2f}   "
                  f"{sa[3]:7.1f}% -> {sb[3]:5.1f}%   "
                  f"{100.0 * sa[1] / max(sa[0], 1e-9):7.2f} -> "
                  f"{100.0 * sb[1] / max(sb[0], 1e-9):6.2f}%{night}")
    print("sky/ground are the mean luma of the top/bottom rows, sd and >0 are read "
          "over the ground band. Both are colour-blind, so they need a pose aimed at "
          "the horizon. The table's gnd%/luma columns use the sky COLOUR test, and a "
          "dusk frame fails it either way: a dusk dome toward the sun is not "
          "blue-dominant, and a dark one is under 90, so both land as ground. Read "
          "this below ~3 deg sun. >0 is the one that says dark versus absent.")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('sites')
    s.add_argument('--body', default='Kerbin')
    s.add_argument('--system', default='',
                   help='system JSON to read the body from; Earth lives in '
                        'res/systems/solar_system.json, not the default one')
    s.add_argument('--samples', type=int, default=1024)
    s.add_argument('--json', default=os.path.join(OUT, 'sites.json'))

    r = sub.add_parser('run')
    r.add_argument('--poses', default=os.path.join(OUT, 'poses.json'))
    r.add_argument('--system', default='',
                   help='system JSON for every pose (see sites --system)')
    r.add_argument('--width', type=int, default=960)
    r.add_argument('--height', type=int, default=540)
    r.add_argument('--frames', type=int, default=600)
    r.add_argument('--shot-ms', type=int, default=None,
                   help='when to fire F12; default 80%% of the frame budget')
    r.add_argument('--variant', default='', help='tag appended to the PNG name')
    r.add_argument('--flag', action='append', default=[], metavar='NAME=VALUE',
                   help='game flag for every pose in this run, e.g. '
                        '--flag terrain-depth=14 --flag terrain-texture=0')
    r.add_argument('--repeat', type=int, default=1,
                   help='shoot each pose twice: a repeat check, not a second pose')
    r.add_argument('--async', dest='async_build', action='store_true',
                   help='leave the terrain builder on the job worker; the shot '
                        'then shows what the tree had reached, not what it can be')
    r.add_argument('--min-lit', type=float, default=18.0,
                   help='mean luma under which the pose is assumed to be on the '
                        'night side; only used if the build prints no [sun] row')
    r.add_argument('--min-sun', type=float, default=3.0,
                   help='star elevation [deg] over the pose below which the clock '
                        'advances a quarter day and retries. 3, not 0: a rising '
                        'sun still rakes the relief, and elev is the geometric '
                        'horizon, so 0 lets a hill finish the job')

    d = sub.add_parser('diff')
    d.add_argument('a')
    d.add_argument('b')

    t = sub.add_parser('table')
    t.add_argument('--poses', default=os.path.join(OUT, 'poses.json'))
    t.add_argument('--base', default='base')
    t.add_argument('--vs', action='append', default=[],
                   help='variant tag to score against --base (repeatable)')

    bd = sub.add_parser('split')
    bd.add_argument('--poses', default=os.path.join(OUT, 'poses.json'))
    bd.add_argument('--base', default='base')
    bd.add_argument('--vs', action='append', default=[])
    bd.add_argument('--frac', type=float, default=0.25,
                    help='fraction of the rows read as sky / as ground (0..0.5]')
    ns = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    if ns.cmd == 'sites':
        return cmd_sites(ns)
    if ns.cmd == 'diff':
        return cmd_diff(ns.a, ns.b)
    if ns.cmd == 'table':
        return cmd_table(ns)
    if ns.cmd == 'split':
        if not 0.0 < ns.frac <= 0.5:
            sys.exit(f"--frac {ns.frac}: it is the share of the rows read from each "
                     "end, so (0, 0.5]. Above that sky and ground overlap and the "
                     "ratio double-counts the middle of the frame.")
        return cmd_split(ns)

    poses = json.load(open(ns.poses))
    data = os.path.join(OUT, 'd')
    os.makedirs(data, exist_ok=True)
    for p in poses:
        # A pose on the night side measures nothing. Advance a quarter of the
        # body's day until the frame is lit, and SAY which time it settled on:
        # the pair is only reproducible if the clock is part of it.
        p['time'] = int(p.get('time', 0))
        lit, elev = False, None
        for _ in range(4):
            for rep in range(ns.repeat):
                name = shot_name(p, ns.variant) + (
                    '_rep%d' % rep if ns.repeat > 1 else '')
                clear_shots(data)
                a = pose_args(p, ns.width, ns.height, ns.frames, ns.shot_ms,
                              ns.system)
                if not ns.async_build:
                    # An appearance shot needs a CONVERGED tree: on the async
                    # builder a far camera shows holes for seconds (#1570 as a
                    # rendering artefact), and the pair would be scoring that.
                    a += ['--terrain-sync']
                for fl in ns.flag:
                    k, sep, v = fl.partition('=')
                    # A space splits: --flag terrain-micro=120 8 0.6 has to reach
                    # a CLI that takes AMP [NOCT] [PERS] as separate arguments.
                    a += (['--' + k] + v.split()) if sep else ['--' + k]
                log = run_game(a, data)
                png = collect(data, name)
                if png is None:
                    print(f"{name}: NO SHOT")
                    print('\n'.join([l for l in log.splitlines()
                                     if 'freecam' in l or 'error' in l.lower()][:6]))
                    break
            bright = luma(png).mean() if png else 0.0
            elev = sun_elev(log)
            line = [l for l in log.splitlines() if 'freecam' in l]
            tree = tree_state(log)
            warn = ''
            # deep_off is the nearest deepest leaf's CENTROID, so a healthy pose
            # still reads a whole patch width there (4.9 km on Earth at md 12).
            if tree is not None and tree['collision'] == 0:
                # True at ANY altitude: a patch only gets a Bullet body at md, and
                # the px ask can stop below md (#1355). Fine for a still frame,
                # load-bearing for anything that lands.
                warn = (f"  NO COLLIDER deepest={int(tree['deepest'])}/"
                        f"{int(tree['max_depth'])} patches="
                        f"{int(tree['patches'])} (#1355)")
            elif tree is not None and p['clear'] < 100 \
                    and tree['deepest'] < tree['max_depth']:
                # A pose metres over the ground that did not reach md is the
                # #1573 signature: the frame is a coarse ball, not the ground.
                warn = (f"  TREE STALLED at a near pose deepest="
                        f"{int(tree['deepest'])}/{int(tree['max_depth'])} (#1573)")
            deep = '-' if tree is None else f"{int(tree['deepest'])}"
            sun = f"{elev:+6.1f} deg" if elev is not None else f"{bright:6.1f} lum"
            print(f"{name}: t={p['time']} sun {sun} deepest {deep}"
                  + (f"  [{line[0].split('] ', 1)[1]}]" if line else '') + warn)
            lit = elev >= ns.min_sun if elev is not None else bright >= ns.min_lit
            if lit or png is None:
                break
            p['time'] += int(p.get('day') or body_day(ns.system, p['body'])) // 4
        else:
            print(f"{name}: STILL DARK after 4 quarter-day steps at t={p['time']} "
                  f"-- this pose measures nothing")
        # A table cannot tell a night frame from a dark foreground -- pixels cannot
        # say it (#404) -- so the clock and the verdict ride beside the PNG (#1595).
        with open(os.path.join(OUT, f"clock_{p['body']}_{p['name']}.json"), 'w') as f:
            json.dump({"t": p['time'], "sun": elev, "lit": bool(lit)}, f)
    # Keep the lit clock: the next variant of this pose must shoot the same hour.
    with open(ns.poses, 'w') as f:
        json.dump(poses, f, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())

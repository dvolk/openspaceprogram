#!/usr/bin/env python3
"""terrain_audit.py -- read --terrain-audit / --terrain-transect rows and say what the
ground actually is, in numbers.

    ./osp --no-paint --terrain-audit                  > tmp/taudit/bodies.txt
    ./osp --no-paint --terrain-transect Kerbin        > tmp/taudit/trn_Kerbin.txt
    ./osp --no-paint --terrain-transect Earth,1,200000  (fine: see below the texel)
    python3 utils/terrain_audit.py tmp/taudit/trn_*.txt

The C++ side bills facts -- a cell, a fade, the signal itself. The reading lives here
so a change of question costs no rebuild. numpy comes from the pinned art env
(requirements-art.txt); this is a tool, not a build gate.

The numbers worth arguing about:

  variance by wavelength band  how much of the height variance lives at each decade.
      A player's eye reads 10 m..2 km as "hills, valleys, texture". A body that puts
      ~0% there looks like a smooth ball whatever its mesh does -- the fix is then in
      the generator's octave amplitudes, not the geometry budget.
  resolved share               the variance a given cell CAN carry (lambda >= 2 cells).
      Near 100% means the mesh is not the limiter: --terrain-px cannot change the look.
  loss vs full at depth d      what the band-limit actually throws away at that depth.
  camera ask                   the depth/patch the render LOD law (lodPxWidth) requests
      at a distance, and the cell that follows from it.

Bodies whose sea is a Flat clamp answer with a perfectly plane floor over the ocean, so
their slice statistics are dominated by continent/sea STEPS, not terrain: those dumps
report the land-only spectrum next to the whole-slice one.
"""

import argparse
import math
import re
import sys

import numpy as np

HDR = re.compile(r'\[ttrn\] v1 body="(?P<name>[^"]+)" r=(?P<r>[-\d.e+]+) md=(?P<md>\d+) '
                 r'cell_ang=(?P<ca>[-\d.e+]+) cell_m=(?P<cm>[-\d.e+]+) '
                 r'fade_md=(?P<fade>[-\d.e+]+) oct=(?P<oct>\d+) freq=(?P<freq>[-\d.e+]+) '
                 r'amp=(?P<amp>[-\d.e+]+) pers=(?P<pers>[-\d.e+]+) '
                 r'sea=(?P<sea>[01]) sea_m=(?P<sea_m>[-\d.e+]+) '
                 r'(?:mode=(?P<mode>arc|span))? '
                 r'circles=(?P<nc>\d+) n=(?P<n>\d+) '
                 r'dtheta=(?P<dt>[-\d.e+]+) step_m=(?P<sm>[-\d.e+]+) '
                 r'(?:wrapped=(?P<wrapped>[01]) )?(?:q=(?P<q>[-\d.e+]+) )?'
                 r'depths=(?P<depths>[\d,]+)'
                 r'(?: ovr="(?P<ovr>[^"]*)")?')
SAMP = re.compile(r'\[ttrn\] S (\d+) (\d+) (.+)$')
MHDR = re.compile(r'\[ttrn\] M depth=(?P<d>\d+) cell_m=(?P<cm>[-\d.e+]+) '
                  r'patch_m=(?P<pm>[-\d.e+]+) nyq_m=(?P<ny>[-\d.e+]+) n=(?P<n>\d+)')
MSAMP = re.compile(r'\[ttrn\] M (\d+) (\d+) ([-\d.e+]+)$')
# The heightmap's own sample at the same point (mapped bodies only). S rows cannot
# answer "is this datum the sea, or land pushed down to it": this column can.
HROW = re.compile(r'\[ttrn\] H (\d+) (\d+) ([-\d.e+]+)$')

# Decades to bill, [m]. Bands are dashed when the dump cannot cover them, so the
# printed shares do NOT sum to 100 -- the un-printed remainder is the part of the
# spectrum this window cannot see, which is the honest reading.
BANDS = [(0, 100), (100, 1e3), (1e3, 1e4), (1e4, 1e5), (1e5, 1e6), (1e6, 1e12)]
GRID_CELLS = 48          # kGridVerts - 1; the one constant lod_ask cannot read
ALT = [10.0, 100.0, 1e3, 5e3, 2e4]   # camera distance above the ground [m]
# Altitudes to ask "what can a pilot see from here" at, [m] above the ground, and the
# view span a feature must cover to count as texture rather than scenery.
EYE_ALT = [1.0, 10.0, 100.0, 1e3, 1e4, 1e5]
EYE_DEG = (1.0, 10.0)


def read_dump(path):
    """Rows arrive by (circle, index). A boot log can splice its line into a sample
    row, so index by i and bridge the gap instead of shifting every later sample."""
    hdr, circles, maps, dropped = None, {}, {}, 0
    with open(path) as f:
        for line in f:
            if hdr is None:
                m = HDR.search(line)
                if not m:
                    continue
                hdr = {"name": m.group("name"), "sea": int(m.group("sea")),
                       "sea_m": float(m.group("sea_m") or 0.0),
                       "mode": m.group("mode") or "arc", "ovr": m.group("ovr") or ""}
                for k in ("r", "md", "ca", "cm", "fade", "oct", "freq", "amp", "pers",
                          "nc", "n", "dt", "sm", "q"):
                    if m.group(k) is not None:
                        hdr[k] = float(m.group(k))
                hdr["depths"] = [int(v) for v in m.group("depths").split(",")]
                continue
            hm = HROW.match(line.strip())
            if hm:
                maps.setdefault(int(hm.group(1)), {})[int(hm.group(2))] = \
                    float(hm.group(3))
                continue
            m = SAMP.search(line)
            if not m:
                continue
            want = 1 + len(hdr["depths"])
            try:
                vals = [float(v) for v in m.group(3).split()]
            except ValueError:
                vals = []
            if len(vals) != want:
                dropped += 1
                continue
            circles.setdefault(int(m.group(1)), {})[int(m.group(2))] = vals
    if not hdr or not circles:
        return None, None, 0, 0, 0
    if not (hdr["sm"] > 0.0):
        # A step that rounds to zero in the header makes every wavelength inf; reading
        # it anyway invents a spectrum from nothing.
        print(f"{hdr['name']}: header step_m={hdr['sm']} is not positive -- dump refused",
              file=sys.stderr)
        return None, None, 0, 0, 0
    n, cols = int(hdr["n"]), 1 + len(hdr["depths"]) + (1 if maps else 0)
    mcol = 1 + len(hdr["depths"])
    stacked, holes, bad_cuts = [], 0, 0
    for cid, row in circles.items():
        arr = np.full((n, cols), np.nan)
        for i, vals in row.items():
            if 0 <= i < n:
                arr[i, :mcol] = vals
        if maps:
            for i, v in maps.get(cid, {}).items():
                if 0 <= i < n:
                    arr[i, mcol] = v
        arr[~np.isfinite(arr)] = np.nan   # a "nan" height is a hole, not a sample
        good = ~np.isnan(arr[:, 0])
        holes += int((~good).sum())
        if (~good).sum() > 0.05 * n:
            bad_cuts += 1     # bridging this much invents most of the record: refuse it
            continue
        if not good.all():
            idx = np.arange(n)
            # Bridge the height columns only: interpolating the map column would invent
            # a base level where the dump has no sample.
            for j in range(mcol):
                arr[:, j] = np.interp(idx, idx[good], arr[good, j])
        stacked.append(arr)
    return hdr, np.array(stacked), holes, dropped, bad_cuts


def measured_quantum(values):
    """[m] The step the dumped heights actually TAKE: the modal gap between distinct
    values. A genuinely varied field scatters its gaps, so the median of the smaller
    half wins. Unlike an asserted ULP(radius), this moves when the code's storage
    moves -- which is the signal worth having. It only sees a COMMON LATTICE, though:
    #1567's drawn error was per-vertex scatter, which reads 7e-5 m here and 0.255 m
    through iid_noise, so a clean row here is not proof the bake adds nothing."""
    u = np.unique(values)
    if len(u) < 3:
        return 0.0
    g = np.diff(u)
    g = g[g > 0]
    if not len(g):
        return 0.0
    lo = g[g <= np.percentile(g, 60.0)]
    return float(np.median(lo)) if len(lo) else float(g.min())


def base_level(full, mapcol):
    """(land, land PINNED at the datum, sea, sea floor PUSHED through it, unknown). A
    Flat-sea body clamps relief AT sea_level, so a near-field band taller than the local
    land stands bakes as bathtub flats, and one under the sea domes the floor up through
    it. Neither is visible in an S row -- datum is datum -- which is why the dump carries
    the map's own height. Both are 0 for a band capped by base level. The land/sea split
    is the MAP's, not the field's: the map sits exactly at the datum where its own floor
    is, and a bridged sample has no map value at all, so land + sea misses samples and
    `unknown` says how many. Folding them into land is how this row ends up contradicting
    the flat-sea share printed above it."""
    land = mapcol > 0.0
    sea = mapcol < 0.0
    return (int(np.count_nonzero(land)),
            int(np.count_nonzero(land & (full <= 1e-3))),
            int(np.count_nonzero(sea)),
            int(np.count_nonzero(sea & (full >= 1.0))),
            int(np.count_nonzero(~np.isfinite(mapcol))))


def band_rms(energy, nsamples):
    """[m] Convert banded periodogram energy to an rms height. Pinned by test, not by
    Parseval algebra: white noise of std 3.0 and a 10 m sine both answer right ONLY with
    the factor 2 (p is one-sided) and nsamples = cuts x samples-per-cut (p is SUMMED over
    cuts, so a 6-cut dump would otherwise report sqrt(6) too much)."""
    return math.sqrt(2.0 * energy / max(1, nsamples))


def periodogram(x, step_m):
    """One-sided power vs wavelength [m], DC dropped."""
    n = len(x)
    x = x - np.mean(x)
    p = np.abs(np.fft.rfft(x)) ** 2 / n
    freq = np.fft.rfftfreq(n, d=step_m)
    keep = freq > 0.0
    return 1.0 / freq[keep], p[keep]


def spectrum(series_by_circle, step_m):
    """Power summed over circles: one great circle can sit in a basin or on a ridge."""
    wl = pacc = None
    for x in series_by_circle:
        w, p = periodogram(x, step_m)
        if pacc is None:
            wl, pacc = w, p
        else:
            pacc = pacc + p
    return wl, pacc


def land_runs(x, min_len=256):
    """Contiguous stretches above the datum. A Flat-sea slice spends most of its length
    on a plane, and the shore steps swamp any spectrum of the whole slice."""
    above = x > 1e-3
    runs, start = [], None
    n = len(x)
    for i in range(n + 1):
        hit = above[i] if i < n else False
        if hit and start is None:
            start = i
        elif not hit and start is not None:
            if i - start >= min_len:
                runs.append(x[start:i])
            start = None
    return runs


def land_bands(runs, step_m):
    """Band share and rms over the land stretches only. The denominator is EVERY run's
    variance, so the shares form a partition of the land signal and the shortfall is
    exactly "the decades this window could not measure" -- per-band denominators made
    them sum past 100%. A run qualifies for a band only if it holds it end to end:
    lo above Nyquist and hi inside its own length."""
    per = []
    for x in runs:
        wl, p = periodogram(x, step_m)
        t = float(p.sum())
        if t > 0.0:
            per.append((wl, p, t, len(x) * step_m, len(x)))
    total = sum(t for _, _, t, _, _ in per)
    out = []
    for lo, hi in BANDS:
        acc_e, nsum = 0.0, 0
        if lo >= 2.0 * step_m:
            for wl, p, t, runlen, nrun in per:
                if hi > runlen:
                    continue          # this stretch is shorter than the band
                acc_e += float(p[(wl >= lo) & (wl < hi)].sum())
                nsum += nrun
        rms = band_rms(acc_e, nsum) if nsum > 0 else None
        out.append((lo, hi, 100.0 * acc_e / total if nsum > 0 and total > 0 else None, rms))
    return out


def land_knee(runs, step_m, db=30.0):
    """Median of the per-run knees: each run only resolves wavelengths up to its own
    length, so a single combined knee would be a fiction of the longest coastline."""
    ks = []
    for x in runs:
        wl, p = periodogram(x, step_m)
        k = knee_db(wl, p, db)
        if np.isfinite(k):
            ks.append(k)
    return float(np.median(ks)) if ks else float("nan")


def band_table(wl, p, step_m, nsamples, reclen=None):
    """Per band: the SHARE of the slice's variance, and the rms height that share is --
    a share alone hides the gap the eye reads when the macro bands are huge and the meso
    band is a rounding error. A band only partly inside the dump's resolvable window is
    dashed, NOT summed short and reported as a small number: that reads as "nothing
    there" when the truth is "we did not look there"."""
    total = p.sum()
    out = []
    for lo, hi in BANDS:
        if hi <= 2.0 * step_m or (reclen and hi > reclen) or lo < 2.0 * step_m:
            out.append((lo, hi, None, None))
        else:
            e = float(p[(wl >= lo) & (wl < hi)].sum())
            out.append((lo, hi, 100.0 * e / total, band_rms(e, nsamples)))
    return out


def knee_db(wl, p, db=30.0):
    cut = p.max() * 10 ** (-db / 10.0)
    hold = wl[p >= cut]
    return float(hold.min()) if hold.size else float("nan")


def fmt_bands(bands):
    lines = []
    for lo, hi, pct, rms in bands:
        if pct is None:
            lines.append(f"     {lo:>9.0f}-{hi:<11.0f}    -       -   (dump window)")
        else:
            lines.append(f"     {lo:>9.0f}-{hi:<11.0f} {pct:6.2f}% {rms:8.2f} m"
                         f"  {'#' * int(round(pct / 2.0))}")
    return lines


def spectral_slope(wl, p, step_m, reclen):
    """H in rms(λ) ∝ λ^H, fitted on the PSD. For a self-affine 1-D profile the PSD per
    linear bin goes as f^-(2H+1), i.e. λ^(2H+1), so H = (slope - 1)/2 -- NOT slope/2:
    that off-by-a-half reads +0.5 on every body and was caught by fitting synthetic fBm
    of known H. Compares a 13 km asteroid with a 6371 km world, because it says how
    relief SPLITS between scales, which survives a radius change. Window-dependent by
    construction, so the caller prints the decades it fitted over: the corpus fits
    shallower inside a 20 km span than across a whole great circle."""
    lo = 2.2 * step_m            # a whisker off Nyquist: the last bins are the filter
    hi = 0.9 * reclen            # and off the record length, where a finite cut rolls off
    sel = (wl >= lo) & (wl <= hi)
    if not np.any(sel) or hi < 10.0 * lo:      # less than a decade is not a slope
        return None, 0.0
    w = wl[sel]
    edges = np.geomspace(w.min(), w.max(), min(24, max(4, int(8 * math.log10(hi / lo)))))
    idx = np.digitize(w, edges)
    xs, ys = [], []
    for b in range(1, len(edges)):
        m = idx == b
        if m.sum() >= 3:
            xs.append(math.log10(math.sqrt(edges[b - 1] * edges[b])))
            ys.append(math.log10(float(p[sel][m].mean())))
    if len(xs) < 3:
        return None, math.log10(hi / lo)
    slope = float(np.polyfit(xs, ys, 1)[0])
    return (slope - 1.0) / 2.0, math.log10(w.max() / w.min())


def eye_bumps(wl, p, alt, step_m, nsamples, reclen=None):
    """[m rms] height at the wavelengths a pilot at `alt` above the ground can resolve:
    a feature spanning EYE_DEG of the view (lo = the pixel limit, hi = the point where it
    stops being texture and becomes scenery). This is the number a terrain change has to
    move; the geometry budget is already past it everywhere."""
    lo = alt * math.tan(math.radians(EYE_DEG[0]))
    hi = alt * math.tan(math.radians(EYE_DEG[1]))
    # Partly outside the window is outside: a band straddling Nyquist used to report the
    # resolvable sliver as if it were the band, which understated smoothness.
    if lo < 2.0 * step_m or (reclen and hi > reclen):
        return lo, hi, None
    return lo, hi, band_rms(float(p[(wl >= lo) & (wl < hi)].sum()), nsamples)


def verdict(b):
    if b is None:
        return "unresolved"
    if b < 0.05:
        return "nothing"
    if b < 0.5:
        return "faint"
    if b < 5.0:
        return "visible"
    return "strong"


def lod_ask(r, cell_m, md, dist, px, viewport_h, fov_deg):
    """The depth the render tree is asked for at slant range `dist`, as (shallow, deep).
    Mirrors terrain.cpp: a patch subdivides while lodPxWidth(width, dist, px_per_rad)
    > px, and the width there is a patch's REAL mean EDGE CHORD, not the arc the fade
    law reads -- so it runs REAL_CELL[0]..REAL_CELL[1] times the depth law and the ask
    is a range by pose, not a number. cell_m/md come from the dump so no constant here
    can drift from terragen.h. Hysteresis (collapse at half budget) and the job queue
    let the live tree lag this; --terrain-mesh is the live answer."""
    px_per_rad = 0.5 * viewport_h / math.tan(math.radians(fov_deg) * 0.5)

    def ask(k):
        for d in range(1, 25):
            arc = cell_m * GRID_CELLS * math.ldexp(1.0, md - d) / r
            width = 2.0 * math.sin(arc * 0.5) * r * k
            if (width / max(dist, 1.0)) * px_per_rad <= px:
                return d
        return 24
    return ask(REAL_CELL[0]), ask(REAL_CELL[1])


def nom_cell(hdr, d):
    return hdr["cm"] * math.ldexp(1.0, int(hdr["md"]) - d)


# A depth's real patches are NOT the nominal cell -- cell size is positional,
# 1.0007x the law at cube corners up to 1.2810x at face centres. Pinned by the
# "cell law" case in tests/test_terrain.cpp; the credit below uses the fine end.
REAL_CELL = (1.0007, 1.2810)


def report(hdr, stack, holes, dropped, bad_cuts, viewport_h, fov_deg, px_budget):
    step_m, r = hdr["sm"], hdr["r"]
    full = stack[:, :, 0]
    relief = float(full.std())

    print(f"\n== {hdr['name']}  r={r:.0f} m  oct={hdr['oct']:.0f}  freq={hdr['freq']:.2f}"
          f"  md={hdr['md']:.0f}  leaf cell={hdr['cm']:.2f} m   sample step={step_m:.1f} m"
          f"  ({hdr['mode']}: {stack.shape[0]} cuts x {stack.shape[1]} samples)")
    tail = f", {bad_cuts} cut(s) dropped" if bad_cuts else ""
    if holes or dropped or bad_cuts:
        print(f"   {holes} sample(s) bridged, {dropped} line(s) refused{tail}")
    if hdr.get("wrapped"):
        print("   note: len= asked for more than one revolution; the cut was cut short.")
    percut = [float(row.std()) for row in full]
    print(f"   relief rms {relief:.1f} m   asl {full.min():.0f} .. {full.max():.0f} m")
    if len(percut) > 1:
        # Cuts land where siteDirs put them, so one body's relief is not one number: a
        # Kerbin span reads 310..737 m across site counts. Trust H and the field/mesh
        # agreement across runs; treat relief and the pilot rows as sample-local.
        print(f"     per-cut rms {min(percut):.1f} .. {max(percut):.1f} m"
              f"   ({len(percut)} cuts at fixed sites -- a spread this wide is sampling,"
              " not a policy)")
    if relief < 1e-6:
        # A banded giant samples a sphere at radius, and a body whose whole surface is
        # under a Flat clamp samples a plane. Both are shapeless: say so instead of
        # dividing by zero and printing nan knees.
        print("   NO HEIGHT SIGNAL: every sample sits on the datum. surface.bands, or a"
              " Flat sea with nothing above it. The mesh and the generator have nothing"
              " to do here.")
        return None
    wl, p = spectrum([row for row in full], step_m)
    reclen = hdr["n"] * step_m     # one cut's length: nothing longer fits inside it
    nall = stack.shape[0] * stack.shape[1]   # p sums the cuts, so energy divides by all
    # The field's OWN quantum: the modal gap between distinct dumped heights, not an
    # asserted ULP(radius), so it moves when the code's storage moves. Earth before
    # #1567: 8 distinct at 0.5 m; after: 924 distinct at 0.002 m (the dump's print floor).
    q_pred = hdr.get("q", 0.0)
    q = measured_quantum(full)
    lev = len(np.unique(full))
    bench = "fine=" in (hdr.get("ovr") or "")
    print(f"   quantum: measured {q:.3g} m (distinct heights {lev})"
          f"   radius-ULP prediction {q_pred:.3g} m"
          + ("   [ladder GONE: the dump is finer than the radius's float step]"
             if q_pred > 0 and q < 0.25 * q_pred else "")
          + ("   [fine= is added in double: this dump is OFF the float ladder]"
             if bench else ""))
    print(f"   spectrum knee (30 dB down): {knee_db(wl, p):.0f} m"
          f"   (cut length {reclen:.0f} m, resolves {2 * step_m:.1f}..{reclen:.0f} m)")
    print("   variance by wavelength band [m], whole slice:   share    rms")
    for L in fmt_bands(band_table(wl, p, step_m, nall, reclen)):
        print(L)
    H, decades = spectral_slope(wl, p, step_m, reclen)
    billed = math.log2(1.0 / hdr["pers"]) if hdr["pers"] > 0 else float("nan")
    hs = "  -  " if H is None else f"{H:.2f}"
    print(f"   spectral slope H (rms ∝ λ^H): {hs} over {decades:.1f} decades"
          f"   [octave policy bills {billed:.2f}; Earth-like relief ~0.8]")
    print(f"   what a pilot can SEE (a feature spanning {EYE_DEG[0]:.0f}..{EYE_DEG[1]:.0f}"
          " deg of view):")
    print("     at [m]   lambda [m]        field     mesh renders   verdict")
    rows = []
    for alt in EYE_ALT:
        lo, hi, b = eye_bumps(wl, p, alt, step_m, nall, reclen)
        if b is None:
            print(f"     {alt:>6.0f}  {lo:>8.1f}-{hi:<9.1f}    -"
                  f"   (dump step {step_m:.1f} m)")
            rows.append((alt, lo, hi, None, None))
            continue
        # Generator's fault or the mesh's: the camera asks a depth, the tree STOPS at
        # md, and only that cell renders. Take the DEEPEST ask -- the finest cell, the
        # best case, matching the fine-end credit below.
        _, d = lod_ask(r, hdr["cm"], int(hdr["md"]), alt, px_budget, viewport_h,
                       fov_deg)
        capped = d > hdr["md"]
        if capped:
            cell_m = hdr["cm"]      # md is the deepest patch that exists
        else:
            cell_m = nom_cell(hdr, d)
        # Credit the FINE end of the real-cell range: the most the mesh could render
        # anywhere on the body, so a field/mesh gap that survives it is not a pose
        # accident. The coarse end rides along in the tag when the two disagree.
        lam_fine = 2.0 * cell_m * REAL_CELL[0]
        lam_coarse = 2.0 * cell_m * REAL_CELL[1]
        carry_fine = band_rms(float(p[(wl >= max(lo, lam_fine)) & (wl < hi)].sum()),
                              nall)
        carry_coarse = band_rms(float(p[(wl >= max(lo, lam_coarse))
                                         & (wl < hi)].sum()), nall)
        soft = False
        if capped:
            rng = (f"real cell {cell_m * REAL_CELL[0]:.2f}..{cell_m * REAL_CELL[1]:.2f} m"
                   f" (lambda >= {lam_fine:.1f}..{lam_coarse:.1f})")
            if carry_coarse < 0.7 * carry_fine:
                soft = True
                cap = f"  [md cap: {rng} -> {carry_coarse:.2f}..{carry_fine:.2f}]"
            else:
                cap = f"  [md cap: {rng}]"
        else:
            cap = ""
        if b < q:   # under the step this dump can represent: not ground
            cap += "  [under the dump's quantum: no signal]"
        print(f"     {alt:>6.0f}  {lo:>8.1f}-{hi:<9.1f} {b:8.2f} m {carry_fine:10.2f} m"
              f"   {'soft' if soft else verdict(carry_fine)}{cap}")
        rows.append((alt, lo, hi, b, carry_fine))
    if hdr["sea"]:
        share = 100.0 * float((full <= 1e-3).mean())
        runs = []
        for row in full:
            runs += land_runs(row)
        print(f"   Flat sea: {share:.1f}% of the slice is a plane. Land stretches only"
              f" ({len(runs)} of >= 256 samples):")
        if not runs:
            print("     no land stretch long enough to periodogram")
        else:
            for L in fmt_bands(land_bands(runs, step_m)):
                print(L)
            print(f"     land knee (30 dB down, median stretch): {land_knee(runs, step_m):.0f} m")

    mcol = 1 + len(hdr["depths"])
    if stack.shape[2] > mcol:
        land, pinned, sea, domed, unk = base_level(full, stack[:, :, mcol])
        print(f"   base level (datum {hdr['sea_m']:.4g}): land {land}, of it pinned AT "
              f"the datum {pinned} ({100.0 * pinned / max(1, land):.2f}%)   map below the "
              f"datum {sea}, of it standing above it {domed}   map exactly at the datum "
              f"{full.size - land - sea - unk}")
        if unk:
            print("     the bridged samples have no map value: billed in neither column")

    print("   by patch depth:   cell [m] (real, --terrain-mesh)   loss vs full    share it can carry")
    for j, d in enumerate(hdr["depths"]):
        cell_m = hdr["cm"] * float(1 << (int(hdr["md"]) - d))   # from the dump, not a copy
        loss = float((stack[:, :, 0] - stack[:, :, 1 + j]).std())
        # terrainFbmOctaves renormalizes by the octaves that SURVIVE the fade, so a
        # band-limited column is re-loudened: a "loss" over 100% is that, not a signal.
        lp = f"{loss:9.2f} m ({100 * loss / max(1e-9, relief):5.2f}%)" \
            if loss <= relief * 1.02 else "        -   (>100%: the fade renormalizes)"
        # Nothing above window/2 exists in this record, so a cell that coarse is
        # unmeasurable here rather than carrying nothing. The share reads the FINE end
        # of the real-cell range, same as the pilot table: the most any pose gets.
        res = (f"{100.0 * p[wl >= 2.0 * cell_m * REAL_CELL[0]].sum() / p.sum():9.3f}%"
               if 2.0 * cell_m * REAL_CELL[0] < 0.9 * reclen else "        -   (window)")
        print(f"     d={d:<3d} {cell_m:>7.2f} ({cell_m * REAL_CELL[0]:>6.2f}..{cell_m * REAL_CELL[1]:<6.2f})"
              f" {lp} {res}")

    print(f"   camera asks (fov {fov_deg:.0f}, {viewport_h} px tall, budget {px_budget} "
          f"px/patch):")
    for dist in ALT:
        d_lo, d_hi = lod_ask(r, hdr["cm"], int(hdr["md"]), dist, px_budget, viewport_h,
                             fov_deg)
        if d_hi > hdr["md"]:   # same clamp the pilot table uses: past md nothing exists
            print(f"     at {dist:>8.0f} m  -> asks depth {d_lo}"
                  f"{'..' + str(d_hi) if d_hi != d_lo else ''}, tree stops at md="
                  f"{hdr['md']:.0f}: cell {hdr['cm']:>9.2f} m (real"
                  f" {hdr['cm'] * REAL_CELL[0]:.2f}..{hdr['cm'] * REAL_CELL[1]:.2f})")
            continue
        c_hi = nom_cell(hdr, d_hi) * REAL_CELL[0]    # finest real cell of the range
        c_lo = nom_cell(hdr, d_lo) * REAL_CELL[1]    # coarsest
        print(f"     at {dist:>8.0f} m  -> depth {d_lo}"
              f"{'..' + str(d_hi) if d_hi != d_lo else ''} cell {c_hi:.2f}..{c_lo:.2f} m")

    return {"name": hdr["name"], "ovr": hdr["ovr"] or "(authored)",
            "mode": hdr["mode"], "step": step_m, "knee": knee_db(wl, p),
            "relief": relief, "H": H, "decades": decades, "reclen": reclen,
            "field": {alt: b for alt, _, _, b, _ in rows},
            "mesh": {alt: m for alt, _, _, _, m in rows}}


def compare(records):
    """Same body, two policies (or two dump windows): the table that answers 'yes, that's
    better'. Columns are what a pilot sees -- field, then what the mesh renders there.
    H belongs to (field, WINDOW), so the window travels with the row: an arc dump's H
    against a span dump's is two different questions wearing one name."""
    by_name = {}
    for rec in records:
        by_name.setdefault(rec["name"], []).append(rec)
    for name, recs in by_name.items():
        if len(recs) < 2:
            continue
        print(f"\n== A/B {name}: bumps a pilot sees [m], field / mesh")
        head = "".join(f"{alt:>15.0f} m" for alt in EYE_ALT)
        print(f"   policy {'':<20} knee [m]   relief   H  fit   window  step [m]{head}")
        for rec in recs:
            cells = "".join(
                (f"{rec['field'][alt]:>8.2f}/{rec['mesh'][alt]:<6.2f}"
                 if rec["field"][alt] is not None and rec["mesh"][alt] is not None
                 else f"{'-':>15}") for alt in EYE_ALT)
            h = f"{rec['H']:.2f}" if rec["H"] is not None else "  -"
            print(f"   {rec['ovr']:<20} {rec['knee']:>9.0f} {rec['relief']:>8.1f} {h:>4}"
                  f" {rec['decades']:>4.1f} {rec['reclen']:>9.0f} {rec['step']:>8.2f}{cells}")


def read_mesh(path):
    """M rows: one BAKED patch per cut at a billed depth -- the drawn surface's own
    spacing, band-limit and float anchor, which no analytic row can show. The header
    row opens each group; [(depth, cell_m, {cut: {i: h}})]."""
    out, cur = [], None
    with open(path, errors="replace") as f:
        for line in f:
            m = MHDR.match(line)
            if m:
                cur = (int(m.group("d")), float(m.group("cm")), {})
                out.append(cur)
                continue
            m = MSAMP.match(line)
            if m and cur is not None:
                cur[2].setdefault(int(m.group(1)), {})[int(m.group(2))] = float(m.group(3))
    return [c for c in out if c[2]]


def bridged_series(circles, keep=0.8):
    """One series per cut, holes interpolated. Same rule as the S rows: a cut that is
    mostly hole is refused, because bridging it invents most of the record."""
    rows = []
    for c in sorted(circles):
        row = circles[c]
        n = max(row) + 1
        arr = np.full(n, np.nan)
        for i, v in row.items():
            arr[i] = v
        good = np.isfinite(arr)
        if good.sum() < keep * n:
            continue
        rows.append(np.interp(np.arange(n), np.flatnonzero(good), arr[good]))
    return rows


def iid_noise(series):
    """[m] rms of the per-sample INDEPENDENT noise on a profile, from its second
    difference: var(x[i-1] - 2x[i] + x[i+1]) = 6*var(noise) when the noise is iid and
    the ground is smooth across a sample. Placement-robust, unlike a band rms: the
    drawn row and the field cut sample the same ground at different PHASES, so a single
    5 km realization can put 15% between their band estimates for no reason at all."""
    d2 = np.diff(series, n=2)
    return math.sqrt(float(np.mean(d2 ** 2)) / 6.0)


def shared_segment(rows, field, cell, step):
    """Trim both probes to the ground they share -- see mesh_bands."""
    n = min(len(r) for r in rows)
    seg = min((n - 1) * cell, len(field[0]) * step)
    j0 = (n - int(seg / cell)) // 2
    i0 = (len(field[0]) - int(seg / step)) // 2
    return ([r[j0:j0 + int(seg / cell)] for r in rows],
            [f[i0:i0 + int(seg / step)] for f in field])


def mesh_bands(rows, field, cell, step):
    """Drawn vs field, band by band, BOTH billed over the ground the two probes share.
    The M row is centred on the cut's midpoint and is often longer than the field span,
    so each side is trimmed to the overlap before any rms: a mesh series from a wider
    stretch of ground bills against terrain the field never sampled, which is how a
    band-limited copy once read 1.7x the field it was band-limited FROM (pinned below).
    Returns [(blo, bhi, drawn, field, billed_lo, billed_hi)] with None where either
    window cannot hold the wavelength."""
    mrows, frows = shared_segment(rows, field, cell, step)
    wl, p = spectrum(mrows, cell)
    fwl, fp = spectrum(frows, step)
    lo_m, hi_m = 2.0 * cell, (len(mrows[0]) - 1) * cell
    lo_f, hi_f = 2.0 * step, (len(frows[0]) - 1) * step
    out = []
    for blo, bhi in BANDS:
        a, b = max(blo, lo_m, lo_f), min(bhi, hi_m, hi_f)
        sel = (wl >= a) & (wl < b)
        fsel = (fwl >= a) & (fwl < b)
        if b <= a or not sel.any() or not fsel.any():
            out.append((blo, bhi, None, None, 0.0, 0.0))
            continue
        out.append((blo, bhi,
                    band_rms(p[sel].sum(), len(mrows) * len(mrows[0])),
                    band_rms(fp[fsel].sum(), len(frows) * len(frows[0])), a, b))
    return out


def mesh_noise(rows, field, cell, step):
    """(drawn, field) per-sample independent noise [m], both read at the COARSER of the
    two pitches -- the finest pitch both probes can agree on. A second difference is not
    scale-free: on real ground it reads the ground's curvature at whatever pitch you hand
    it, and curvature grows as the pitch does. Billing a mesh row at an 80 m cell against
    a field cut stepped at 5 m once priced 0.21 m of quantum out of a floor that was
    really 0.04 m of that same terrain. Whichever side is finer loses samples, so a cell
    finer than the field step decimates the MESH, not the field. Both windows are
    CENTRED, since the M row is centred on the cut."""
    pitch = max(cell, step)
    msrc = [r[::max(1, int(round(pitch / cell)))] for r in rows]
    fsrc = [f[::max(1, int(round(pitch / step)))] for f in field]
    n = min([len(r) for r in msrc] + [len(f) for f in fsrc])
    if n < 4:
        return float("nan"), float("nan")
    nz_m = math.sqrt(np.mean([iid_noise(r[(len(r) - n) // 2:][:n]) ** 2 for r in msrc]))
    nz_f = math.sqrt(np.mean([iid_noise(f[(len(f) - n) // 2:][:n]) ** 2 for f in fsrc]))
    return nz_m, nz_f


def mesh_report(path, hdr, stack):
    """Drawn vs field, band by band, and ONLY where both dumps can see the band."""
    mesh = read_mesh(path)
    if not mesh:
        return
    step, ncut = hdr["sm"], len(stack)
    field = [stack[k][:, 0] for k in range(ncut)]
    print("\n[drawn] the MESH's spectrum at the same sites (mesh=DEPTH in the dump)")
    for depth, cell, circles in mesh:
        rows = bridged_series(circles)
        if not rows:
            print(f"  md {depth}: every cut was holey, nothing to bill")
            continue
        bands = mesh_bands(rows, field, cell, step)
        nz_m, nz_f = mesh_noise(rows, field, cell, step)
        billed = [x for x in bands if x[2] is not None]
        if not billed:
            print(f"  md {depth}: no band fits both windows (mesh cell {cell:g} m, "
                  f"field step {step:g} m)")
            continue
        wide = max(billed, key=lambda x: x[5] - x[4])
        print(f"  md {depth}: mesh cell {cell:g} m, {len(rows)} cuts; both columns "
              f"billed over the same ground, {wide[4]:.0f}..{wide[5]:.0f} m here")
        print("    band [m]          drawn    field  drawn/field    billed [m]")
        for blo, bhi, d, f, a, b in bands:
            if d is None:
                print(f"    {blo:>8.0f}..{bhi:<9.0f}       --      --")
                continue
            part = " *" if (a > blo or b < bhi) else "  "
            ratio = f"{d / f:6.2f}" if f > 0.0 else ""
            print(f"    {blo:>8.0f}..{bhi:<9.0f} {d:8.3f} {f:7.3f} {ratio:>11}"
                  f"{part}[{a:.0f},{b:.0f})")
        print("    * = partial band: the instrument windows clip it, so the band's own "
              "share is not billed")
        # Where the drawn floor sits above the ground's own floor at the same pitch is
        # the storage quantum (#1567) -- but the bake band-limits, so a drawn floor BELOW
        # the field floor is normal and says nothing either way. Report the sign.
        pitch = max(cell, step)
        if not math.isfinite(nz_m):
            print("    noise: no window both probes can share at a common pitch")
        elif nz_m > nz_f:
            print(f"    independent noise at a {pitch:g} m pitch: drawn {nz_m:.3f} m, "
                  f"field {nz_f:.3f} m -> {math.sqrt(nz_m ** 2 - nz_f ** 2):.3f} m "
                  f"ADDED by the bake (#1567)")
        else:
            print(f"    independent noise at a {pitch:g} m pitch: drawn {nz_m:.3f} m, "
                  f"field {nz_f:.3f} m -> none added, but the bake band-limits here so "
                  f"this row cannot detect any")


def main():
    ap = argparse.ArgumentParser(description="read terrain probe rows")
    ap.add_argument("dumps", nargs="+")
    ap.add_argument("--viewport-h", type=int, default=1080)
    ap.add_argument("--fov", type=float, default=60.0)
    ap.add_argument("--terrain-px", type=int, default=512)
    a = ap.parse_args()

    records, unread = [], 0
    for path in a.dumps:
        hdr, stack, holes, dropped, bad_cuts = read_dump(path)
        if hdr is None or stack is None or len(stack) == 0:
            # Two different failures, and blaming the wrong one wastes the next hour.
            with open(path, errors="replace") as f:
                seen = next((ln.rstrip() for ln in f if "[ttrn] v1" in ln), None)
            if seen is None:
                why = "no [ttrn] v1 header: not a --terrain-transect dump?"
            elif stack is None or len(stack) == 0:
                why = "header read, but every cut was >5% holey (truncated pipe?)"
            else:
                why = "header fields this version does not recognize (older dump?)"
            print(f"{path}: {why}", file=sys.stderr)
            unread += 1
            continue
        rec = report(hdr, stack, holes, dropped, bad_cuts, a.viewport_h, a.fov,
                     a.terrain_px)
        mesh_report(path, hdr, stack)
        if rec:
            records.append(rec)
    compare(records)
    if unread:
        # A rig that shrugs at a file it could not read is how a wrong number ships.
        sys.exit(1)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""test_terrain_audit.py -- pin the estimators docs/terrain-quality.md §2 claims are
pinned. Run: python3 utils/test_terrain_audit.py   (numpy only; not a build gate).

Four facts, each the thing that would silently make the rig lie:
  band_rms  the sqrt(2 * energy / (cuts * samples)) normalization
  cuts      summing periodograms must not multiply the amplitude
  slope     H = (psd_slope - 1) / 2 for a 1-D profile of a self-affine surface
  window    a band the record cannot cover must refuse, not report small
Plus lod_ask, the one estimator that mirrors a game law rather than a statistic.
"""
import math
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit("/", 1)[0])
import terrain_audit as T          # noqa: E402


def white(nseed, n=16384, cuts=6, step=1.0, sigma=3.0):
    rng = np.random.default_rng(nseed)
    return rng.standard_normal((cuts, n)) * sigma


def test_band_rms_white():
    x = white(1)
    wl, p = T.spectrum([row for row in x], 1.0)
    got = T.band_rms(p.sum(), x.shape[0] * x.shape[1])
    want = float(x.std())
    assert abs(got - want) < 0.02 * want, f"white: got {got:.3f} want {want:.3f}"


def test_band_rms_sine():
    # Pins the CONVENTION: band_rms^2 is the band's contribution to the variance, so a
    # tone of amplitude A reads A/sqrt(2) (its rms), and bands add in quadrature to the
    # total -- which is what the white-noise test below checks at the other end.
    n, a, lam = 16384, 4.0, 16.0     # lam divides n, so the tone sits on one bin
    x = np.tile(a * np.sin(2 * np.pi * np.arange(n) * 1.0 / lam), (6, 1))
    wl, p = T.spectrum([row for row in x], 1.0)
    k = int(np.argmin(np.abs(wl - lam)))
    got = T.band_rms(p[k - 1:k + 2].sum(), 6 * n)
    want = a / math.sqrt(2.0)
    assert abs(got - want) < 0.02 * want, f"sine A={a}: got {got:.3f} want {want:.3f}"


def test_cuts_do_not_scale():
    x = white(2)
    wl, p1 = T.spectrum([row for row in x], 1.0)
    wl, p2 = T.spectrum([row for row in x] + [row for row in x], 1.0)
    a = T.band_rms(p1[10:200].sum(), x.shape[0] * x.shape[1])
    b = T.band_rms(p2[10:200].sum(), 2 * x.shape[0] * x.shape[1])
    assert abs(a - b) < 1e-9, f"duplicating cuts moved it: {a} vs {b}"


def test_slope_to_H():
    # |X| drawn exactly on the law: PSD per linear bin ~ f^-(2H+1)
    n = 16384
    f = np.fft.rfftfreq(n, d=1.0)
    for Htrue in (0.2, 0.5, 0.8):
        mag = np.where(f > 0, np.power(np.maximum(f, 1e-12),
                                       -(2 * Htrue + 1) / 2.0), 0.0)
        x = np.fft.irfft(mag, n=n)
        wl, p = T.spectrum([x], 1.0)
        H, dec = T.spectral_slope(wl, p, 1.0, n)
        assert H is not None and abs(H - Htrue) < 0.02, f"H {Htrue}: got {H}"
        assert dec >= 3.0, f"H {Htrue}: only {dec} decades fitted"


def test_partial_band_dashes():
    # A band running past the record length must dash (None), not report small.
    wl = np.array([1.0, 2.0, 5.0, 20.0, 100.0])
    p = np.ones(5)
    short = T.band_table(wl, p, 1.0, 5, 100.0)
    assert all(r[3] is None for r in short), f"nothing dashed: {short}"
    wl2 = np.array([200.0, 300.0, 500.0, 700.0, 900.0])   # all inside 100-1000
    wide = T.band_table(wl2, p, 1.0, 5, 1e5)
    live = [r for r in wide if r[3] is not None]
    assert live and abs(sum(r[2] for r in live) - 100.0) < 0.01, f"shares: {wide}"


def test_lod_ask_uses_real_width():
    # GeoPatch::Update tests the patch's REAL width_m, not the depth law's, so the ask
    # is a range by pose. Kerbin (r=6e5, cm=7.51, md=12), 1080 px tall, fov 60 gives
    # 935.31 px/rad; a depth-10 patch is 1442 m nominal, 1443..1847 m real.
    args = (600000.0, 7.51, 12, 512, 1080, 60.0)
    assert T.lod_ask(*args[:3], 2922.8, *args[3:]) == (10, 11), "budget 1600 m"
    assert T.lod_ask(*args[:3], 5000.0, *args[3:]) == (10, 10), "budget 2737 m"
    lo, hi = T.lod_ask(*args[:3], 100.0, *args[3:])
    assert lo > 12 and hi > 12, f"100 m should ask past md: {lo}..{hi}"


def hills(n, step, cuts, sigma=2.0, seed=5, nyq=None):
    """A 1-D self-affine profile: pink noise (power ~ 1/f^3), so bands differ by orders
    of magnitude and a band-limited copy is tellable from the original. nyq [m] zeroes
    wavelengths shorter than it, which is what the patch's fade does to a real mesh."""
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(cuts):
        w = np.fft.rfftfreq(n, d=step)
        ph = rng.standard_normal(len(w)) + 1j * rng.standard_normal(len(w))
        amp = np.zeros(len(w))
        amp[1:] = 1.0 / w[1:] ** 1.5
        if nyq is not None:
            amp[w > 0] = np.where(1.0 / w[1:] >= nyq, amp[1:], 0.0)
        x = np.fft.irfft(ph * amp, n)
        out.append(x * (sigma / x.std()))
    return out


def test_mesh_copy_bills_one():
    """A mesh row band-limited FROM the field's own ground bills 1.0. The M row is
    centred on the cut's midpoint and is usually LONGER than the field span, so any
    comparison that does not trim both sides to the shared segment is measuring
    different ground -- which is how a band-limited copy once read 1.7x."""
    field = hills(2048, 20.0, 6, nyq=160.0)      # 40.9 km span, 20 m step
    mesh = [x[::4] for x in field]               # the same ground at an 80 m mesh cell
    bands = T.mesh_bands(mesh, field, 80.0, 20.0)
    got = [b[2] / b[3] for b in bands if b[2] is not None and b[3] > 1e-9]
    assert got, "nothing billed"
    assert all(abs(r - 1.0) < 0.02 for r in got), f"copy ratios {['%.3f' % r for r in got]}"


def test_mesh_trims_to_the_field_span():
    """When the M row is longer than the field span, the ground billed is the SPAN:
    the union of the billed ranges must cover it, and none may exceed it."""
    field = hills(1024, 20.0, 6)                 # 20.4 km
    mesh = hills(4096, 20.0, 6)                  # 81.9 km of it, same cell
    bands = [b for b in T.mesh_bands(mesh, field, 20.0, 20.0) if b[2] is not None]
    assert bands, "nothing billed"
    lo, hi = min(b[4] for b in bands), max(b[5] for b in bands)
    span = 1023 * 20.0
    assert lo >= 0.0 and hi <= span + 20.0, f"billed [{lo:.0f},{hi:.0f}] outside span"
    assert abs((hi - lo) - span) < 45.0, f"billed {hi - lo:.0f} m vs span {span:.0f} m"


def test_mesh_noise_needs_the_same_pitch():
    """An EXACT decimated copy adds no noise. Read the field at its own finer step
    instead of the mesh pitch and the second difference bills the ground's curvature as
    a quantum: an 80 m cell once priced 0.21 m of #1567 out of a 0.04 m terrain floor."""
    field = hills(4096, 5.0, 6, sigma=2.0)
    cell, step = 40.0, 5.0
    mesh = [x[::8] for x in field]
    nz_m, nz_f = T.mesh_noise(mesh, field, cell, step)
    assert abs(nz_m - nz_f) < 0.15 * nz_m + 1e-9, f"copy added {nz_m:.4f} vs {nz_f:.4f}"
    naive = math.sqrt(np.mean([T.iid_noise(x) ** 2 for x in field]))
    assert nz_f > 2.0 * naive, f"no trap to pin: {nz_f:.4f} vs {naive:.4f}"


def test_mesh_quantum_reads_as_a_floor():
    """The height quantum a vertex stores is per-sample and INDEPENDENT, so it adds in
    quadrature at short wavelengths: 0.25 m of it must surface as ~0.25 m of excess
    where the real relief is smaller than it. That is the #1567 measurement."""
    field = hills(4096, 5.0, 6, sigma=0.04)      # Earth-like sub-100 m relief
    rng = np.random.default_rng(3)
    mesh = [x + rng.standard_normal(len(x)) * 0.25 for x in field]
    band = [b for b in T.mesh_bands(mesh, field, 5.0, 5.0)
            if b[2] is not None and b[0] == 0][0]
    excess = math.sqrt(max(0.0, band[2] ** 2 - band[3] ** 2))
    assert abs(excess - 0.25) < 0.05, f"floor reads {excess:.3f} m, want ~0.25"


def test_mesh_noise_decimates_the_FINER_side():
    """cap 16 on Earth: a 5 m mesh cell against a 10 m field step. The mesh is the finer
    probe, so it must be decimated; decimating the field (the old code's unconditional
    cell/step) leaves the two columns at different pitches and reads curvature as a
    quantum. An exact copy down to the common pitch must still add nothing."""
    field = hills(2048, 10.0, 6, sigma=2.0)
    cell, step = 5.0, 10.0
    mesh = [np.repeat(x, 2) for x in field]        # the same ground, at a 5 m pitch
    nz_m, nz_f = T.mesh_noise(mesh, field, cell, step)
    assert abs(nz_m - nz_f) < 0.15 * nz_m + 1e-9, f"copy added {nz_m:.4f} vs {nz_f:.4f}"


def test_measured_quantum_reads_the_ladder_and_its_removal():
    """The rig's quantum must come from the dump, not from ULP(radius): a 0.5 m ladder
    reads 0.5, and the same ground left smooth reads far below it. That difference is
    exactly what #1567 moved, and an asserted q would have missed it."""
    rng = np.random.default_rng(7)
    smooth = rng.standard_normal(4000) * 120.0
    laddered = np.round(smooth * 2.0) / 2.0        # 0.5 m steps, Earth's old q
    assert abs(T.measured_quantum(laddered) - 0.5) < 0.02
    # A continuous record is not zero: its floor is the gap between order statistics
    # (~sigma/n), so compare the two sides rather than assert an absolute floor.
    assert T.measured_quantum(smooth) < 0.2 * T.measured_quantum(laddered)
    assert T.measured_quantum(np.array([3.0, 3.0, 3.0])) == 0.0


def test_iid_noise_estimator():
    """The second-difference estimator must read the noise it is given, and read ~0 on
    smooth ground -- otherwise every quantum claim in the docs is invented."""
    rng = np.random.default_rng(11)
    t = np.arange(4096)
    smooth = 3.0 * np.sin(2 * np.pi * t / 900.0)
    for sigma in (0.1, 0.25, 0.5):
        noisy = smooth + rng.standard_normal(len(t)) * sigma
        got = T.iid_noise(noisy)
        assert abs(got - sigma) < 0.06 * sigma + 0.004, f"sigma {sigma}: got {got:.3f}"
    assert T.iid_noise(smooth) < 1e-3, "smooth ground read noise"


def test_base_level_reads_pin_and_dome():
    """Datum is datum in an S row: only the map column separates real sea from land a
    band pushed down to it, or a sea floor a band domed up through the water."""
    full = np.array([[0.0, 0.0, 5.0, 120.0]])
    mp = np.array([[50.0, 5.0, -10.0, 200.0]])
    got = T.base_level(full, mp)
    want = (3, 2, 1, 1, 0)      # land, pinned, sea, domed, unknown
    assert got == want, f"want {want}, got {got}"
    # A band capped at base level reads no pin and no dome.
    assert T.base_level(np.array([[50.0, 5.0, 0.0, 200.0]]), mp) == (3, 0, 1, 0, 0)
    # A sample the map leaves AT its floor, and a missing one, are neither land nor sea:
    # they cannot silently inflate the land count. unknown bills only the missing one;
    # the caller's "exactly at the datum" is what is left over.
    mp2 = np.array([[0.0, 40.0, np.nan]])
    assert T.base_level(np.array([[5.0, 30.0, 20.0]]), mp2) == (1, 0, 0, 0, 1)


def test_dump_wires_the_map_column():
    import os
    import tempfile
    hdr = ('[ttrn] v1 body="Test" r=600000 md=12 cell_ang=1.2 cell_m=79.78 '
           'fade_md=14.29 oct=6 freq=0.002 amp=5000 pers=0.5 sea=1 sea_m=-2.9e-05 '
           'mode=span circles=1 n=4 dtheta=1.3e-05 step_m=8.0 wrapped=0 q=0.06 '
           'depths=10,8\n')
    s = ["[ttrn] S circle i asl_full asl@depth...\n",
         "[ttrn] H circle i map_m  (the map alone: no bands, no sea clamp)\n"]
    rows = [(0.0, 0.0, 50.0), (0.0, 0.0, 5.0), (5.0, 4.0, -10.0), (120.0, 110.0, 200.0)]
    for i, (f, d, m) in enumerate(rows):
        s.append(f"[ttrn] S 0 {i} {f} {d} {d}\n")
        s.append(f"[ttrn] H 0 {i} {m}\n")
    with tempfile.TemporaryDirectory() as td:
        p = os.path.join(td, "d.txt")
        with open(p, "w") as fh:
            fh.write(hdr + "".join(s))
        h, stack, holes, dropped, bad = T.read_dump(p)
    assert h is not None and stack is not None, "dump refused"
    assert dropped == 0 and holes == 0 and bad == 0, (dropped, holes, bad)
    assert stack.shape == (1, 4, 4), f"3 sample cols + the map: got {stack.shape}"
    land, pinned, sea, domed, unk = T.base_level(stack[:, :, 0], stack[:, :, 3])
    assert (land, pinned, sea, domed, unk) == (3, 2, 1, 1, 0)
    # A sample the boot log spliced, so no H row: the spectrum may bridge it, the base
    # level bill may not. Interpolating the map column would invent a coastline.
    s2 = list(s) + ["[ttrn] S 0 2 6.0 5.0 5.0\n"]      # replaces i2's H row with none
    rows2 = [(0.0, 0.0, 50.0), (0.0, 0.0, 5.0), (6.0, 5.0, None), (120.0, 110.0, 200.0)]
    s2 = ["[ttrn] S circle i asl_full asl@depth...\n",
          "[ttrn] H circle i map_m  (the map alone: no bands, no sea clamp)\n"]
    for i, (f, d, mv) in enumerate(rows2):
        s2.append(f"[ttrn] S 0 {i} {f} {d} {d}\n")
        if mv is not None:
            s2.append(f"[ttrn] H 0 {i} {mv}\n")
    with tempfile.TemporaryDirectory() as td:
        p = os.path.join(td, "d.txt")
        with open(p, "w") as fh:
            fh.write(hdr + "".join(s2))
        h2, st2, holes2, dropped2, bad2 = T.read_dump(p)
    assert h2 is not None and st2 is not None, "dump with a missing H row refused"
    assert not np.isfinite(st2[0, 2, 3]), "the map column got bridged"
    assert T.base_level(st2[:, :, 0], st2[:, :, 3])[4] == 1, "the gap is not billed"
    assert T.base_level(st2[:, :, 0], st2[:, :, 3])[:4] == (3, 2, 0, 0)


if __name__ == "__main__":
    fails = 0
    for fn in [v for k, v in sorted(globals().items()) if k.startswith("test_")]:
        try:
            fn()
            print(f"ok   {fn.__name__}")
        except AssertionError as e:
            fails += 1
            print(f"FAIL {fn.__name__}: {e}")
    print("terrain_audit: " + ("OK" if fails == 0 else f"{fails} FAILED"))
    sys.exit(1 if fails else 0)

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

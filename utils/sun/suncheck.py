#!/usr/bin/env python3
"""suncheck.py -- sunrise/sunset at an Earth site, using the game's own geometry.

The game's Clock row prints UTC. A sunset you watch while standing at Cairo is
therefore at the SAME instant as a UTC sunset near 15:00, even though the local
clock in Cairo would say 17:00. This script separates those three clocks:

  * game  -- the instant the renderer's terminator crosses the site's geometric
             horizon (the game models no refraction and no solar disc);
  * solar -- local mean solar time, i.e. game UTC + lon/15 h;
  * local -- a civil offset you pass with --tz (DST is not modelled).

It also prints an independent NOAA/Meeus reference beside the game model, so a
future regression in res/systems/solar_system.json shows up as a time gap.

Read-only unless asked: this script only reads res/systems/*.json and
res/data/earth_*.json, and --against-game boots the game binary you name to weigh
its own printed elevation (#1486).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
from datetime import date, datetime, timedelta, timezone
from pathlib import Path

G = 6.674e-11                 # m^3 kg^-1 s^-2, the loader's constant (system.cpp)
AU_M = 1.495978707e11         # m, IAU 2012
TAU = 2.0 * math.pi
D2R = math.pi / 180.0
R2D = 180.0 / math.pi
SUN_GM_IAU = 1.32712440018e20  # m^3/s^2, IAU nominal solar mass parameter
STD_REFRACTION_DEG = -0.833    # center of sun 0.833 deg below horizon: disc + refraction


# ---------------------------------------------------------------------------
# small 3x3 helpers (row-major, standard column-vector maths)
# ---------------------------------------------------------------------------
def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def mat_vec(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def mat_t(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


def identity():
    return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def norm(v):
    return math.sqrt(dot(v, v))


def unit(v):
    n = norm(v)
    return [x / n for x in v]


# ---------------------------------------------------------------------------
# the loader's frame conventions (see src/orbit.h and src/system.cpp)
# ---------------------------------------------------------------------------
def rail_az(a):
    """railAz(): rotation by a about +Y in the rail convention (x -> (c,0,-s))."""
    c, s = math.cos(a), math.sin(a)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def rot_z(a):
    """The loader's Rz used to tilt the +Y spin axis toward +X."""
    c, s = math.cos(a), math.sin(a)
    return [[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]


def plane_orient(incl, raan):
    """planeOrient(): railAz(raan) * R_X(incl); +Y is the orbital normal."""
    ci, si = math.cos(incl), math.sin(incl)
    rx = [[1.0, 0.0, 0.0], [0.0, ci, -si], [0.0, si, ci]]
    return mat_mul(rail_az(raan), rx)


def equirect_dir(lon, lat):
    """src/equirect.h: lon 0 = +X, +pi/2 = -Z (east), north = +Y."""
    cl = math.cos(lat)
    return [cl * math.cos(lon), math.sin(lat), -cl * math.sin(lon)]


# ---------------------------------------------------------------------------
# system data
# ---------------------------------------------------------------------------
class Body:
    def __init__(self, doc, name):
        self.doc = doc
        self.name = name
        self.inertial = doc.get("inertial") or {}
        self.rotating = doc.get("rotating") or {}
        self.parent_name = doc.get("orbits", "")


class System:
    def __init__(self, path):
        self.path = Path(path)
        self.doc = json.loads(self.path.read_text())
        self.bodies = {b["name"]: Body(b, b["name"]) for b in self.doc["bodies"]}
        self.root = next((b for b in self.bodies.values()
                          if not b.parent_name), None)
        if self.root is None:
            raise SystemExit(f"{path}: no root body")

        epoch = self.doc.get("epoch_utc", "2000-01-01T00:00:00Z")
        self.epoch_utc = epoch
        date_part, _, time_part = epoch.partition("T")
        self.epoch_date = date.fromisoformat(date_part)
        self.epoch_sod = 0.0
        if time_part:
            hh, mm, ss = (int(x) for x in time_part.rstrip("Z").split(":"))
            self.epoch_sod = hh * 3600.0 + mm * 60.0 + ss

    def body(self, name):
        if name not in self.bodies:
            near = ", ".join(sorted(self.bodies))
            raise SystemExit(f"no body '{name}' in {self.path}; have: {near}")
        return self.bodies[name]

    def mu_of(self, body):
        parent = self.body(body.parent_name)
        return G * float(parent.doc["mass"])

    def a_of(self, body, mu=None):
        w = body.inertial.get("orb_ang_speed", 0.0)
        if w == 0.0:
            return 0.0
        mu = self.mu_of(body) if mu is None else mu
        return (mu / (w * w)) ** (1.0 / 3.0)

    def equator_orient(self, body):
        """Parent's tilt-only frame: railAz(tilt_azimuth) * Rz(axial_tilt).

        This is rot_frame->equator_orient in the loader; a moon authored with
        incl_ref "equator" hangs its rail under this, not under the orbital
        plane of its parent.
        """
        if not body.rotating:
            return identity()
        tilt = float(body.rotating.get("axial_tilt", 0.0))
        taz = float(body.rotating.get("tilt_azimuth", 0.0))
        return mat_mul(rail_az(taz), rot_z(tilt))

    def body_world_state(self, body, t):
        """(root_pos, inertial->root orient) for `body` at sim time t."""
        if not body.parent_name:
            return [0.0, 0.0, 0.0], identity()
        parent = self.body(body.parent_name)
        ppos, porient = self.body_world_state(parent, t)

        w = body.inertial.get("orb_ang_speed", 0.0)
        if w:
            e = float(body.inertial.get("ecc", 0.0))
            mu = G * float(parent.doc["mass"])
            a = (mu / (w * w)) ** (1.0 / 3.0)
            if not (0.0 <= e < 1.0):
                raise SystemExit(f"{body.name}: only elliptical orbits are supported "
                                 f"here (ecc={e})")
            argp = float(body.inertial.get("arg_peri", 0.0))
            nu0 = float(body.inertial.get("true_anomaly0", 0.0))
            e0 = 2.0 * math.atan2(math.sqrt(1.0 - e) * math.sin(nu0 / 2.0),
                                  math.sqrt(1.0 + e) * math.cos(nu0 / 2.0))
            m0 = e0 - e * math.sin(e0)
            m = (m0 + w * t) % TAU
            ecc_anom = m
            for _ in range(60):
                ecc_anom -= ((ecc_anom - e * math.sin(ecc_anom) - m)
                             / (1.0 - e * math.cos(ecc_anom)))
            nu = 2.0 * math.atan2(math.sqrt(1.0 + e) * math.sin(ecc_anom / 2.0),
                                  math.sqrt(1.0 - e) * math.cos(ecc_anom / 2.0))
            r = a * (1.0 - e * math.cos(ecc_anom))
            phi = argp + nu
            pos_rail = [r * math.cos(phi), 0.0, -r * math.sin(phi)]
            orient = plane_orient(float(body.inertial.get("orb_incl", 0.0)),
                                  float(body.inertial.get("lon_asc_node", 0.0)))
            if body.inertial.get("incl_ref") == "equator":
                orient = mat_mul(self.equator_orient(parent), orient)
        else:
            pos_rail = [0.0, 0.0, 0.0]
            orient = identity()

        pos_local = mat_vec(orient, pos_rail)
        pos = [ppos[i] + sum(porient[i][k] * pos_local[k] for k in range(3))
               for i in range(3)]
        return pos, mat_mul(porient, orient)

    def spin_matrix(self, body, t):
        """Rotating axes -> root axes, exactly Frame::UpdateOrbitRails' tree."""
        _pos, inertial_orient = self.body_world_state(body, t)
        if not body.rotating:
            return inertial_orient
        tilt = float(body.rotating.get("axial_tilt", 0.0))
        taz = float(body.rotating.get("tilt_azimuth", 0.0))
        phase0 = float(body.rotating.get("spin_phase0", 0.0))
        rate = float(body.rotating.get("rot_ang_speed", 0.0))

        initial = identity()
        if tilt or taz or phase0:
            initial = mat_mul(mat_mul(rail_az(taz), rot_z(tilt)), rail_az(phase0))
        spin = rail_az(rate * t)
        return mat_mul(mat_mul(inertial_orient, initial), spin)

    def sun_dir_rot(self, body_name, t):
        """Unit direction to the star, in the body's rotating frame."""
        body = self.body(body_name)
        if body is self.root:
            raise SystemExit(f"cannot stand on the star '{body.name}': "
                             "choose a planet or moon with --body")
        pos, _orient = self.body_world_state(body, t)
        star = self.root
        star_pos, _ = self.body_world_state(star, t)
        to_star = [star_pos[i] - pos[i] for i in range(3)]
        if norm(to_star) == 0.0:
            raise SystemExit(f"'{body.name}' is at the star's own position; "
                             "there is no direction to report")
        rot = self.spin_matrix(body, t)
        return unit(mat_vec(mat_t(rot), to_star))

    def subsolar(self, body_name, t):
        v = self.sun_dir_rot(body_name, t)
        lat = math.asin(max(-1.0, min(1.0, v[1])))
        lon = math.atan2(-v[2], v[0]) % TAU
        return lon, lat


# ---------------------------------------------------------------------------
# sun elevation, game model
# ---------------------------------------------------------------------------
def game_elevation(sys: System, body, t, lat_deg, lon_deg):
    v = sys.sun_dir_rot(body, t)
    up = equirect_dir(lon_deg * D2R, lat_deg * D2R)
    return math.degrees(math.asin(max(-1.0, min(1.0, dot(up, v)))))


# ---------------------------------------------------------------------------
# independent NOAA/Meeus reference (geocentric sun, mean equinox of date)
# ---------------------------------------------------------------------------
def days_from_civil(y, m, d):
    y -= (m <= 2)
    era = (y if y >= 0 else y - 399) // 400
    yoe = y - era * 400
    doy = (153 * (m + (-3 if m > 2 else 9)) + 2) // 5 + d - 1
    doe = yoe * 365 + yoe // 4 - yoe // 100 + doy
    return era * 146097 + doe - 719468


def jd_from_date(d: date) -> float:
    return 2440587.5 + days_from_civil(d.year, d.month, d.day)


def ref_elevation(jd, lat_deg, lon_deg):
    n = jd - 2451545.0
    L = math.radians((280.460 + 0.9856474 * n) % 360.0)
    g = math.radians((357.528 + 0.9856003 * n) % 360.0)
    lam = L + math.radians(1.915) * math.sin(g) + math.radians(0.020) * math.sin(2 * g)
    eps = math.radians(23.439 - 0.0000004 * n)
    ra = math.atan2(math.cos(eps) * math.sin(lam), math.cos(lam)) % TAU
    dec = math.asin(math.sin(eps) * math.sin(lam))
    gmst = math.radians((280.46061837 + 360.98564736629 * n) % 360.0)
    lat, lon = lat_deg * D2R, lon_deg * D2R
    hour_angle = gmst + lon - ra
    return math.degrees(math.asin(max(-1.0, min(1.0,
        math.sin(lat) * math.sin(dec)
        + math.cos(lat) * math.cos(dec) * math.cos(hour_angle)))))


# ---------------------------------------------------------------------------
# crossing finder
# ---------------------------------------------------------------------------
def cross_events(fn, t0, t1, step=60.0):
    """All sign changes of fn on [t0,t1], bisected to ~1e-9 s."""
    n = max(2, int(math.ceil((t1 - t0) / step)) + 1)
    ts = [t0 + (t1 - t0) * i / (n - 1) for i in range(n)]
    es = [fn(t) for t in ts]
    out = []
    for i in range(len(ts) - 1):
        if es[i] == 0.0:
            out.append((ts[i], "rise" if i > 0 and es[i - 1] < 0 else
                        ("set" if i + 1 < len(es) and es[i + 1] < 0 else "touch")))
            continue
        if es[i] * es[i + 1] < 0.0:
            a, b, fa = ts[i], ts[i + 1], es[i]
            for _ in range(60):
                m = 0.5 * (a + b)
                fm = fn(m)
                if fa * fm <= 0.0:
                    b = m
                else:
                    a, fa = m, fm
            out.append((0.5 * (a + b), "rise" if es[i] < 0.0 else "set"))
    return out


def fmt_hms(seconds):
    s = int(round(seconds)) % 86400
    return f"{s // 3600:02d}:{(s // 60) % 60:02d}:{s % 60:02d}"


def fmt_clock(t, base, shift=0.0):
    """HH:MM:SS with a +1d/-1d tag when the shifted clock leaves `base`'s day."""
    # Round before splitting the day, so 23:59:59.6 is 00:00:00 +1d, not 00:00:00.
    sec = int(round(t - base + shift))
    day = sec // 86400
    tag = "" if day == 0 else f" {day:+d}d"
    return fmt_hms(sec) + tag


def fmt_lat(deg):
    return f"{abs(deg):.4f}{'N' if deg >= 0.0 else 'S'}"


def fmt_lon(deg):
    d = ((deg + 180.0) % 360.0) - 180.0
    return f"{abs(d):.4f}{'E' if d >= 0.0 else 'W'}"


# ---------------------------------------------------------------------------
# site lookup
# ---------------------------------------------------------------------------
def load_sites(root: Path):
    sites = {}
    for fname in ("earth_launch_sites.json", "earth_airfields.json"):
        path = root / "res" / "data" / fname
        if not path.exists():
            continue
        doc = json.loads(path.read_text())
        for b in doc.get("world_buildings", []):
            sites[b["id"]] = b
    return sites


def find_site(sites, text):
    q = text.lower()
    for key, b in sites.items():
        if key.lower() == q or b.get("display_name", "").lower() == q:
            return b
    hits = [b for b in sites.values() if q in b["id"].lower()
            or q in b.get("display_name", "").lower()]
    if len(hits) == 1:
        return hits[0]
    if hits:
        names = ", ".join(b["id"] for b in hits)
        raise SystemExit(f"site '{text}' is ambiguous: {names}")
    raise SystemExit(f"no Earth site matching '{text}'")


# ---------------------------------------------------------------------------
# report
# ---------------------------------------------------------------------------
def local_window(sys, day, lon_deg):
    """[start, end] of the local mean-solar day, in sim seconds.

    `t0` is the sim instant at 00:00 UTC of `day`; a non-midnight epoch_utc
    shifts it because sim t=0 is the epoch instant, not necessarily midnight.
    """
    t0 = (day - sys.epoch_date).days * 86400.0 - sys.epoch_sod
    noon = t0 + (12.0 - lon_deg / 15.0) * 3600.0
    return noon - 43200.0, noon + 43200.0, t0


def ref_jd(sys, t):
    """Julian date at sim time t, including a non-midnight epoch."""
    return jd_from_date(sys.epoch_date) + (t + sys.epoch_sod) / 86400.0


def astral_events(sys, day, ta, tb, lat, lon):
    """Apparent sunrise/sunset from astral, if that package is installed."""
    try:
        from astral import Observer
        from astral.sun import sun
    except ImportError:
        return None
    observer = Observer(lat, lon, elevation=0.0)
    epoch_midnight = datetime(sys.epoch_date.year, sys.epoch_date.month,
                              sys.epoch_date.day, tzinfo=timezone.utc)
    found = []
    for d in (day - timedelta(days=1), day, day + timedelta(days=1)):
        try:
            s = sun(observer, d, tzinfo=timezone.utc)
        except ValueError:
            continue   # polar day/night: astral has no rise or set to return
        for kind in ("sunrise", "sunset"):
            t = (s[kind] - epoch_midnight).total_seconds() - sys.epoch_sod
            if ta <= t <= tb:
                found.append((t, kind))
    found.sort()
    by_kind = {kind: t for t, kind in found}
    return by_kind.get("sunrise"), by_kind.get("sunset")


def print_site_day(sys, body, site, day, tz_hours, horizon_deg, use_astral=False):
    lat, lon = float(site["lat_deg"]), float(site["lon_deg"])
    ta, tb, t0 = local_window(sys, day, lon)
    label = f"{site.get('display_name', site['id'])} ({site['id']})"
    print(f"{day.isoformat()} (local solar day)  {label}  "
          f"{fmt_lat(lat)} {fmt_lon(lon)}")

    def g(t):
        return game_elevation(sys, body, t, lat, lon) - horizon_deg

    def r(t):
        return ref_elevation(ref_jd(sys, t), lat, lon) - horizon_deg

    game = cross_events(g, ta, tb)
    ref = cross_events(r, ta, tb)
    ref_app = cross_events(lambda t: ref_elevation(ref_jd(sys, t), lat, lon)
                                  - STD_REFRACTION_DEG, ta, tb)

    def pair(events):
        d = {kind: t for t, kind in events if kind in ("rise", "set")}
        return d.get("rise"), d.get("set")

    gr, gs = pair(game)
    rr, rs = pair(ref)
    ar, as_ = pair(ref_app)

    def row(name, rise, set_, shift=0.0, suffix=""):
        def cell(t):
            if t is None:
                return "     -     "
            return fmt_clock(t, t0, shift)
        print(f"  {name:<28} rise {cell(rise):>9}   set {cell(set_):>9} {suffix}")

    row("game geometric (renderer)", gr, gs, 0.0, "UTC")
    row("local mean solar", gr, gs, lon / 15.0 * 3600.0, "(UTC + lon/15h)")
    row(f"local civil (UTC{tz_hours:+.2f})", gr, gs, tz_hours * 3600.0, "(DST not modelled)")
    row("reference geometric (NOAA)", rr, rs, 0.0, "UTC")
    row("reference apparent", ar, as_, 0.0, "UTC (disc + refraction)")
    if use_astral:
        ae = astral_events(sys, day, ta, tb, lat, lon)
        if ae is None:
            print("  reference astral            (not installed: pip install astral)")
        else:
            row("reference astral (apparent)", ae[0], ae[1], 0.0, "UTC")

    if all(x is not None for x in (gr, gs, rr, rs)):
        print(f"  game - reference geometric: rise {gr - rr:+.1f} s, "
              f"set {gs - rs:+.1f} s")
    if gr is not None and gs is not None:
        noon = 0.5 * (gr + gs)
        lon_ss, lat_ss = sys.subsolar(body, noon)
        print(f"  game horizon: {horizon_deg:+.3f} deg; "
              f"sub-solar at game noon: lon {fmt_lon(lon_ss * R2D)} "
              f"lat {fmt_lat(lat_ss * R2D)}")
    print(f"  note: the game Clock is UTC; local mean solar time is "
          f"UTC {lon / 15.0:+.2f} h at this longitude.")
    print()


LIVE_DAYS = (0, 6800)               # civil days after the epoch: midwinter and midsummer
LIVE_HOURS = (9.0, 15.0)            # local solar hours, where the sun runs ~0.003 deg/s
# [solar] prints elev at four significant figures, so 0.01 deg is the row's own step: the
# model band is two steps plus margin, and every real derivation slip (the CIVIL_SUN revert
# moves this instant by 3.2 deg) is 100x wider.
LIVE_MODEL_TOL = 0.02
LIVE_NOAA_TOL = 0.10                # deg: the same band --selftest holds its own model to


def game_solar_elev(sys_, game, body_name, site, t):
    """The elevation the RUNNING game prints for a hull parked at `site` at sim instant `t`.
    --time-accel 0 holds the instant still, so the row is the start instant's reading."""
    cmd = [game, "--system", str(sys_.path),
           "--startship", f"racer,res/ships/racer.json,{body_name},pad,site={site['id']}",
           "--start-time", f"{t:.0f}", "--time-accel", "0", "--solar-log", "--no-paint",
           "--timeout", "3"]
    try:
        p = subprocess.run(cmd, capture_output=True, text=True,
                           env=dict(os.environ, SDL_VIDEODRIVER="offscreen"), timeout=120)
    except OSError as e:
        raise SystemExit(f"--against-game: cannot run {game}: {e}")
    m = re.search(r"\[solar\] t=[\d.]+s[^\n]*elev=(-?[\d.]+) deg", p.stdout)
    if m is None:
        raise SystemExit(f"--against-game: {game} printed no [solar] elevation at "
                         f"t={t:.0f} s (exit {p.returncode})")
    return float(m.group(1))


def weigh_running(sys_, game, body_name, site):
    """Tie the running game to the reference at instants DERIVED from the site's longitude.

    Three numbers per instant: the game's own [solar] elev=, this file's model of the same
    system JSON, and the NOAA reference. (model, NOAA) is what --selftest already weighs, so
    this arm's own claim is (game, model): the shipped binary must derive the sky the way the
    data says it. Instants are never hand-found, so a re-sited pad or a moved epoch cannot
    strand this the way a pinned sunset instant can (#1486).
    """
    lat, lon = float(site["lat_deg"]), float(site["lon_deg"])
    day0 = sys_.epoch_date
    worst_model = worst_noaa = 0.0
    print(f"running game vs reference -- {body_name}/{site['id']} "
          f"({fmt_lat(lat)} {fmt_lon(lon)}), "
          f"{len(LIVE_DAYS) * len(LIVE_HOURS)} boots")
    for d in LIVE_DAYS:
        t0 = d * 86400.0 - sys_.epoch_sod
        for h in LIVE_HOURS:
            t = t0 + (h - lon / 15.0) * 3600.0
            when = datetime(day0.year, day0.month, day0.day,
                            tzinfo=timezone.utc) + timedelta(seconds=sys_.epoch_sod + t)
            elev = game_solar_elev(sys_, game, body_name, site, t)
            model = game_elevation(sys_, body_name, t, lat, lon)
            ref = ref_elevation(ref_jd(sys_, t), lat, lon)
            print(f"  {when:%Y-%m-%d %H:%M}  local {h:04.1f}h  game {elev:+.4f}  "
                  f"model {model:+.4f}  NOAA {ref:+.4f}  "
                  f"d(g,m) {elev - model:+.4f}  d(g,N) {elev - ref:+.4f}")
            worst_model = max(worst_model, abs(elev - model))
            worst_noaa = max(worst_noaa, abs(elev - ref))
    print(f"  worst game-vs-model {worst_model:.4f} deg (band {LIVE_MODEL_TOL}), "
          f"worst game-vs-NOAA {worst_noaa:.4f} deg (band {LIVE_NOAA_TOL})")
    if worst_model > LIVE_MODEL_TOL:
        raise SystemExit("--against-game FAILED: the running game reads a different sky "
                         "than this file's model of the same system JSON")
    if worst_noaa > LIVE_NOAA_TOL:
        raise SystemExit("--against-game FAILED: the running game disagrees with the NOAA "
                         "reference by more than --selftest's band")
    return 0


def print_stats(sys, body):
    b = sys.body(body)
    if b is sys.root:
        print(f"{body} is the star: it has no orbit or day to report.")
        return
    w = float(b.inertial.get("orb_ang_speed", 0.0))
    e = float(b.inertial.get("ecc", 0.0))
    argp = float(b.inertial.get("arg_peri", 0.0))
    raan = float(b.inertial.get("lon_asc_node", 0.0))
    mu = sys.mu_of(b)
    a = sys.a_of(b)
    period = TAU / w if w else 0.0
    spin = float(b.rotating.get("rot_ang_speed", 0.0))
    has_spin = bool(b.rotating) and spin > 0.0
    sidereal = TAU / spin if has_spin else None
    tilt = float(b.rotating.get("axial_tilt", 0.0)) if b.rotating else 0.0
    axis_tilt = axis_lon = None
    retrograde = False
    if has_spin:
        tilt_m = mat_mul(rail_az(float(b.rotating.get("tilt_azimuth", 0.0))),
                         rot_z(tilt))
        _pos0, inertial_orient = sys.body_world_state(b, 0.0)
        axis = mat_vec(mat_mul(inertial_orient, tilt_m), [0.0, 1.0, 0.0])
        axis_tilt = math.degrees(math.acos(max(-1.0, min(1.0, axis[1]))))
        axis_lon = math.degrees(math.atan2(-axis[2], axis[0]) % TAU)
        retrograde = axis[1] < 0.0
    peri_lon = math.degrees((argp + raan) % TAU)

    # The closed-form 2*pi/(spin-orb) is only valid for a prograde body in a
    # direct heliocentric orbit.  A retrograde spinner (axis[1] < 0, Venus)
    # adds the rates; a moon's solar day is set by its parent, not the star.
    heliocentric = b.parent_name == sys.root.name
    if heliocentric and has_spin:
        rate = spin + w if retrograde else spin - w
        solar_day = TAU / rate if rate > 0.0 else None
    else:
        solar_day = None

    print(f"Orbital / rotation stats for {body} from {sys.path}")
    print(f"  epoch                        "
          f"{sys.epoch_utc if 'epoch_utc' in sys.doc else 'none (no epoch_utc)'}")
    print(f"  semi-major axis              {a / 1e3:,.0f} km  "
          f"({a / AU_M:.9f} AU)")
    if heliocentric and sys.root.name == "Sun":
        print(f"    with IAU solar GM only     "
              f"{(SUN_GM_IAU / (w * w)) ** (1 / 3) / AU_M:.9f} AU  "
              f"(difference is the authored Sun mass)")
    print(f"  eccentricity                 {e:.8f}")
    print(f"  perihelion / aphelion        {a * (1 - e) / 1e3:,.0f} / "
          f"{a * (1 + e) / 1e3:,.0f} km")
    print(f"  orbital period               {period / 86400.0:.6f} days")
    print(f"  perihelion longitude         {peri_lon:+.3f} deg  "
          f"(rail frame; orbit-referred)")
    if has_spin:
        print(f"  axial tilt                   {axis_tilt:.5f} deg"
              f"{' (retrograde)' if retrograde else ''}")
        print(f"  pole ecliptic longitude      {axis_lon:.3f} deg")
        print(f"  sidereal day                 {sidereal:.3f} s")
    else:
        print("  rotation                     none authored (no spin, no clock)")
    if solar_day is None:
        if has_spin:
            print("  mean solar day               not computed here (needs a "
                  "prograde heliocentric spin; a moon's day is set by its parent)")
    else:
        print(f"  mean solar day               {solar_day:.3f} s")
    civil_home = bool(sys.doc.get("epoch_utc")) and sys.doc.get("home") == body
    if civil_home and solar_day is not None:
        print(f"  clock-day drift (86400 s)    {solar_day - 86400.0:+.3f} s/day")
        print(f"    after 10,000 days          "
              f"{(solar_day - 86400.0) * 10000.0 / 60.0:+.1f} min")
        print(f"  Gregorian-vs-orbit slip       "
              f"{(period / 86400.0 - 365.2425) * 86400.0:+.1f} s/year "
              f"(~{(period / 86400.0 - 365.2425) * 100.0:.2f} day/century)")
    elif has_spin and not civil_home:
        print("  clock                       derived calendar uses the measured "
              "solar day (no civil drift)")

    try:
        star = sys.body(sys.root.name)
        temp = float(star.doc.get("surface", {}).get("temperature", 0.0))
        radius = float(star.doc.get("radius", 0.0))
        pos, _ = sys.body_world_state(b, 0.0)
        dist = norm(pos)
        if temp > 0.0 and radius > 0.0 and dist > 0.0:
            sigma = 5.670374419e-8
            luminosity = 4.0 * math.pi * radius * radius * sigma * temp ** 4
            flux = luminosity / (4.0 * math.pi * dist * dist)
            flux_1au = luminosity / (4.0 * math.pi * AU_M * AU_M)
            print(f"  star flux at epoch           {flux:.1f} W/m^2 "
                  f"at {dist / AU_M:.6f} AU")
            print(f"  star flux at 1 AU            {flux_1au:.1f} W/m^2")
    except Exception as exc:  # noqa: BLE001 - stats are informational
        print(f"  (star flux not computed: {exc})")

    lon, lat = sys.subsolar(body, 0.0)
    print(f"  sub-solar point at epoch     lon {fmt_lon(lon * R2D)}  "
          f"lat {fmt_lat(lat * R2D)}")
    print()


# ---------------------------------------------------------------------------
def main(argv=None):
    here = Path(__file__).resolve().parent
    project = here.parent.parent

    ap = argparse.ArgumentParser(
        description="Sunrise/sunset using the game's Earth geometry, plus a NOAA check.")
    ap.add_argument("--system", default=str(project / "res/systems/solar_system.json"),
                    help="system JSON (default: res/systems/solar_system.json)")
    ap.add_argument("--body", default="Earth", help="body to stand on (default: Earth)")
    ap.add_argument("--site", default="cairo",
                    help="Earth site id/name from res/data/earth_*.json (default: cairo)")
    ap.add_argument("--lat", type=float, help="override latitude [deg]")
    ap.add_argument("--lon", type=float, help="override longitude [deg, east-positive]")
    ap.add_argument("--date", type=date.fromisoformat,
                    help="local mean-solar date YYYY-MM-DD "
                         "(default: the system's epoch date)")
    ap.add_argument("--days", type=int, default=1, help="number of consecutive days")
    ap.add_argument("--tz", type=float, default=0.0,
                    help="civil UTC offset for the local row, hours (default 0)")
    ap.add_argument("--horizon", type=float, default=0.0,
                    help="game's geometric horizon [deg] (default 0 = renderer)")
    ap.add_argument("--all-sites", action="store_true",
                    help="one compact line per Earth site")
    ap.add_argument("--stats", action="store_true",
                    help="print orbital/rotation stats and exit")
    ap.add_argument("--selftest", action="store_true",
                    help="weigh Cairo's sun against NOAA at the epoch and 26 years on")
    ap.add_argument("--against-game", metavar="PATH",
                    help="boot this game binary at instants derived from the site's clock, "
                         "and weigh what IT prints against this model and NOAA (#1486)")
    ap.add_argument("--astral", action="store_true",
                    help="also print astral's apparent sunrise/sunset, if installed")
    args = ap.parse_args(argv)

    sys_ = System(args.system)
    sys_.body(args.body)   # validate the name

    if args.stats:
        print_stats(sys_, args.body)
        return 0

    sites = load_sites(project)
    if args.selftest:
        if args.body != "Earth" or "epoch_utc" not in sys_.doc:
            raise SystemExit("--selftest is the shipped Earth case; "
                             "use the shipped solar_system.json")
        cairo = find_site(sites, "cairo")
        lat, lon = float(cairo["lat_deg"]), float(cairo["lon_deg"])
        # Two instants, 26 Julian years apart. At the epoch the sun is ~0.05 deg off NOAA
        # whatever the day length is (a 0.1 s/day error moves it 0.0002 deg), so the far
        # point is the arm that can weigh the civil day at all -- it sees 3 ms/day.
        worst = 0.0
        for t, why in ((54000.0, "spawn epoch"),
                       (54000.0 + 365.25 * 26 * 86400.0, "26 Julian years on")):
            elev = game_elevation(sys_, args.body, t, lat, lon)
            ref = ref_elevation(ref_jd(sys_, t), lat, lon)
            when = datetime(sys_.epoch_date.year, sys_.epoch_date.month,
                            sys_.epoch_date.day, tzinfo=timezone.utc) + timedelta(
                                seconds=sys_.epoch_sod + t)
            print(f"selftest: Cairo at t={t:.0f} s ({when:%Y-%m-%d %H:%M} UTC) [{why}]")
            print(f"  game model {elev:+.4f} deg   NOAA reference {ref:+.4f} deg   "
                  f"difference {elev - ref:+.4f} deg")
            worst = max(worst, abs(elev - ref))
        print("  the RUNNING game's own elevation is weighed by --against-game (wired "
              "into make e2e-all) and by e2e science/1356-b")
        if worst > 0.10:
            raise SystemExit("selftest FAILED: game and reference disagree by "
                             f"{worst:.4f} deg")
        return 0

    if args.against_game:
        if args.body != "Earth" or "epoch_utc" not in sys_.doc:
            raise SystemExit("--against-game is the shipped Earth case; use the shipped "
                             "solar_system.json")
        return weigh_running(sys_, args.against_game, args.body,
                             find_site(sites, args.site))

    if args.body == sys_.root.name:
        raise SystemExit("--body must be a planet or moon, not the star")
    if args.body != "Earth":
        raise SystemExit("sunrise/sunset here is Earth-only: res/data/earth_*.json "
                         "and the NOAA reference describe Earth. Use --stats for "
                         "another body's orbital/rotation data.")
    if args.lat is not None or args.lon is not None:
        if args.lat is None or args.lon is None:
            raise SystemExit("--lat and --lon must be given together")
        if not -90.0 <= args.lat <= 90.0:
            raise SystemExit("--lat must be in [-90, 90]")
        site = {"id": "custom", "display_name": "custom",
                "lat_deg": args.lat, "lon_deg": args.lon}
    else:
        site = find_site(sites, args.site)
    if args.all_sites and site["id"] == "custom":
        raise SystemExit("--all-sites cannot be combined with --lat/--lon")

    day0 = args.date or sys_.epoch_date
    if args.all_sites:
        print(f"{'date':<10} {'site':<18} {'rise UTC':>12} {'set UTC':>12} "
              f"{'rise solar':>10} {'set solar':>9}")
        for day in (day0 + timedelta(days=i) for i in range(args.days)):
            for b in sites.values():
                lat, lon = float(b["lat_deg"]), float(b["lon_deg"])
                ta, tb, t0 = local_window(sys_, day, lon)
                ev = cross_events(lambda t: game_elevation(sys_, args.body, t, lat, lon)
                                  - args.horizon, ta, tb)
                d = {k: t for t, k in ev if k in ("rise", "set")}
                r, s = d.get("rise"), d.get("set")
                shift = lon / 15.0 * 3600.0
                rr = fmt_clock(r, t0, shift) if r is not None else "    -   "
                ss = fmt_clock(s, t0, shift) if s is not None else "    -   "
                print(f"{day.isoformat():<10} {b['id']:<18} "
                      f"{fmt_clock(r, t0) if r is not None else '    -   ':>12} "
                      f"{fmt_clock(s, t0) if s is not None else '    -   ':>12} "
                      f"{rr:>10} {ss:>9}")
        return 0

    for day in (day0 + timedelta(days=i) for i in range(args.days)):
        print_site_day(sys_, args.body, site, day, args.tz, args.horizon,
                       args.astral)
    return 0


if __name__ == "__main__":
    sys.exit(main())

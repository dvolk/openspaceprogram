#!/usr/bin/env python3
# Generate res/systems/{old,ksp}_system.json; --check verifies no drift.
# Launch SITES are hand-authored fragments under res/data/ ("world_buildings_files");
# the script emits no pads -- it used to, and a regenerate silently dropped the
# hand-edits (#1063, #226). SOIs are NOT emitted: the loader derives them
# (src/bodylimits.h).
import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sci_dist import stamp_system, phase0
# Gas mixes are shared with make_solar_system.py: each generator only checks its OWN
# output, so a duplicated mix drifts with both --check green (#636). Mix names carry a
# suffix saying which system measured it -- they are not swappable.
from gas_mixes import DRY_AIR, CO2_HEAVY, H2_HE_CH4_KSP
# Layer tables are stated per GEOPOTENTIAL metre; resolve_layer_heights() is the only
# place that converts (an unmarked table is GEOMETRIC metres, which system files use).
from atmo_units import (resolve_layer_heights, anchor_sea_level_pressure,
                       check_anchor_conversion, check_scraped_gravity,
                        SIGMA_SB, semimajor_axis, star_temperature_from_flux,
                        blackbody_temperature, check_constants_match_src)
# #724: the surface-swing law, shared with make_solar_system.py (#636).
from ground_model import (fit_even_share, even_share_air_note, ground_anchor,
                          night_T, calibration_from_fitted, default_even_share,
                          SRC_PAIR_NIGHT, SRC_PAIR_DAY, SRC_PAIR_BOTH, SRC_PAIR_LEAST,
                          invent_missing_albedos, AIR_FOLLOW,
                          lag_phase, lag_effect, GAMMA_REGOLITH, LAG_AUTHOR_FLOOR,
                          LAG_BORROW_DAMP_FLOOR, SRC_LAG_THERMAL)
# #725: --check's diff output, shared with make_solar_system.py.
from sysdiff import diff_documents, report

TWOPI = 2.0 * math.pi
G = 6.674e-11
STAR_SOI = 1e18   # m; the root frame's inertial soi: the universe bound

ROOT = os.path.dirname(HERE)

def spd(period):
    if not period:
        return 0.0
    # Rates are magnitudes; retrograde lives in tilt/inclination (issue #139).
    # Fail at generation, not at game load (load_system rejects negatives).
    assert period > 0.0, "period must be positive; encode retrograde via tilt/inclination"
    return TWOPI / period

def true_anomaly_from_mean(M, e):
    """True anomaly at mean anomaly M (Newton-solve Kepler; e->0 gives nu=M)."""
    M = M % TWOPI
    E = M if e < 0.8 else math.pi
    for _ in range(30):
        step = (E - e * math.sin(E) - M) / (1.0 - e * math.cos(E))
        E -= step
        if abs(step) < 1e-13:
            break
    cosE, sinE = math.cos(E), math.sin(E)
    cosnu = (cosE - e) / (1.0 - e * cosE)
    sinnu = (math.sqrt(1.0 - e * e) * sinE) / (1.0 - e * cosE)
    return math.atan2(sinnu, cosnu) % TWOPI

def pos_at_longitude(lon, r):
    """inertial.pos for a body at rail LONGITUDE lon [rad], radius r [m].

    The loader reads an authored pos back as atan2(-z, x) (system.cpp, #146),
    which is why the z component carries the minus sign.
    """
    return [int(round(r * math.cos(lon))), 0, int(round(-r * math.sin(lon)))]

def load_wiki_orbits(csv_path):
    """Per-body orbital elements from ksp_bodies.csv."""
    import csv
    out = {}
    with open(csv_path) as f:
        for row in csv.DictReader(f):
            def num(key):
                v = (row.get(key) or "").strip()
                if v in ("", "nan", "inf", "-inf"):
                    return None
                return float(v)
            out[row["name"]] = {
                "e": num("eccentricity"),
                "i": math.radians(num("inclination_deg") or 0.0),
                "omega": math.radians(num("arg_periapsis_deg") or 0.0),
                "raan": math.radians(num("long_asc_node_deg") or 0.0),
                "M": num("mean_anomaly_rad"),
                "period": num("orbital_period_s"),
            }
    return out

WIKI_ORBITS = load_wiki_orbits(os.path.join(HERE, "ksp_bodies.csv"))


def load_wiki_thermal(csv_path):
    """The thermal columns ksp_bodies.csv carries: {name: (sma_m, T_lo_K, T_hi_K)}.
    For a PLANET that pair is a NIGHT/DAY extreme, not an average (Kerbin 186.95 -
    288.15 K); for the star it is a photosphere-to-corona range that no single surface
    reading satisfies (Kerbol 4014.95 - 9621.2 K). Both get printed against what this
    script authors, never quietly averaged down to one number (#687)."""
    import csv
    out = {}
    with open(csv_path) as f:
        for row in csv.DictReader(f):
            def num(key):
                v = (row.get(key) or "").strip()
                if v in ("", "nan", "inf", "-inf"):
                    return None
                return float(v)
            lo, hi = num("temperature_min_k"), num("temperature_max_k")
            if lo is None and hi is None:
                continue
            out[row["name"]] = (num("semi_major_axis_m"), lo, hi)
    return out

WIKI_THERMAL = load_wiki_thermal(os.path.join(HERE, "ksp_bodies.csv"))

def wiki_pair_note(name, T):
    """What utils/ksp_bodies.csv states as this body's night/day temperature pair, and a
    flag when the temperature the caller names sits outside it. The albedo pass flags an
    AIRLESS MEAN against the same pair; this flags the air a file AUTHORS, which is the
    number a player reads in a dossier and the one a temperature field has to answer to.
    #625 is why both are worth printing: Jool's air used to read 44.63 K under a 111 K
    mean -- 67 K colder than its own sunshine, which no greenhouse reading explains
    (#738) -- and its authored 151.43 K sits inside the pair's 120.01 - 225.07 K. Laythe
    stays flagged: 288.15 K of sea-level air over a 113 K airless mean asks 175 K of a
    0.6 atm sky, and the csv's own top row reads 277 K. A flag that still fires on a body
    whose every number was argued is the instrument asking the next question, not this
    pass failing the last one."""
    rng = WIKI_THERMAL.get(name)
    if not rng or rng[1] is None or rng[2] is None:
        return ""
    note = "  wiki night/day %7.2f - %7.2f K" % (rng[1], rng[2])
    if not (rng[1] <= T <= rng[2]):
        note += '  <-- the air this file authors is outside that pair (#738)'
    return note

EARTH_SOLAR_FLUX = 1361.0   # W/m^2, Earth's Bulk-parameters row in utils/rss/html/

# Air is authored by MOLE (#630); the loader resolves molar mass, gamma and oxidizer
# (src/atmo.h:resolveMix), so "molar_mass"/"gamma" are no longer authorable keys.
# Species names must exist in atmo.h:gasSpecies.


# Eerbon: legacy home + moon, frozen pre-refactor fixture. Deliberately WITHOUT
# spin_phase0/tilt_azimuth (#141) and without "belts" -- tests/test_belts.cpp
# uses it as the base for the optional-field and malformed-belt pins.
eerbon = {
    "home": "Eerbon",
    "soi_law": "patched_conic",
    "epoch_year": 1,   # fictional systems start at Year 1 (loader default; explicit)
    "skybox": "res/skybox/v1",   # a directory of skybox_{px,nx,py,ny,pz,nz}.png
    # Launch pads live in a hand-authored fragment the loader merges
    # (src/buildings.cpp); this script names the file and never writes it, and
    # the merged list's first VAB_LAUNCH_PAD is the game's default site, so
    # the order is deliberate.
    "world_buildings_files": ["res/data/old_launch_sites.json"],
    "bodies": [
        {
            "name": "Sun",
            "type": "star",
            "radius": 261600000,
            "mass": 1.757e28,
            "seed": 0,
            "has_sea": False,
            "inertial": {"soi": STAR_SOI, "pos": [0, 0, 0], "orb_ang_speed": 0.0},
        },
        {
            "name": "Eerbon",
            "type": "planet",
            "orbits": "Sun",
            "radius": 600000,
            "mass": 5.2915793e22,
            "seed": 0,
            "has_sea": True,
            "surface": {
                "atmosphere": {"color": [0.30, 0.50, 1.00], "thickness": 15000,
                               "power": 4.0, "intensity": 0.7},
            },
            "inertial": {
                "pos": [0, 0, -13599840260],
                "orb_ang_speed": 0.00000068269186570822291594437651,
            },
            "rotating": {
                "rot_ang_speed": 0.00029157090303706880702966723086,
                "axial_tilt": math.radians(23.4),
            },
        },
        {
            "name": "Moon",
            "type": "moon",
            "orbits": "Eerbon",
            "radius": 200000,
            "mass": 9.7600236e20,
            "seed": 0,
            "has_sea": False,
            "inertial": {
                "pos": [-12000000, 0, 0],
                "orb_ang_speed": 0.00004520797578987211820731369629,
                "orb_incl": math.radians(5.1),
            },
            "rotating": {
                "rot_ang_speed": 0.00004520785218583258404235991675,
                "axial_tilt": math.radians(6.7),
            },
        },
    ],
}

# KSP bodies leave sma/ecc/inc/orb_s as None (ksp_bodies.csv is source of truth).
# tilt_deg: axial tilt (0 = omit). phase_deg: non-KSP start angle (Shay=60 = L4).
# No soi column: the loader derives inertial SOIs with the patched_conic law
# (reproduces the wiki values within rounding) and near-body shells from the
# atmosphere -- see src/bodylimits.h.
K = [
    # name,     type,    orbits,  sma_m,        ecc,    mass_kg,  g_wiki, radius_m, inc_deg, orb_s,      rot_s,      tilt_deg, has_sea, seed [, phase_deg]
    # (g_wiki is a CHECK column, not emitted -- see ksp_body and #708)
    ("Kerbol", "star",   None,    None,         None,   1.757e28, 17.131, 261600000, None,    None,       432000,    7.25,     False, 0.1),
    ("Moho",   "planet", "Kerbol", None,        None,   2.526e21, 2.698,  250000,   None,    None,       1210000,   0.03,     False, 1),
    ("Eve",    "planet", "Kerbol", None,        None,   1.224e23, 16.677, 700000,   None,    None,       80500,     2.64,     False, 2),
    ("Gilly",  "moon",   "Eve",    None,        None,   1.242e17, 0.049,  13000,    None,    None,       28255,     1.2,      False, 3),
    ("Kerbin", "planet", "Kerbol", None,        None,   5.292e22, 9.81,   600000,   None,    None,       21549,     23.44,    True, 1),
    ("Mun",    "moon",   "Kerbin", None,        None,   9.760e20, 1.628,  200000,   None,    None,       138984,    6.68,     False, 5),
    ("Minmus", "moon",   "Kerbin", None,        None,   2.646e19, 0.491,  60000,    None,    None,       40400,     12.0,     False, 6),
    # Shay: Kerbin's L4 trojan (60 deg ahead). Period must match Kerbin's exactly.
    ("Shay",   "planet", "Kerbol", 13599840260, 0.0,    4.0762e22, 8.9933, 550000,   0.0,     9203544.6,  21549.425, 5.0,      True, 0, 60),
    ("Duna",   "planet", "Kerbol", None,        None,   4.515e21, 2.943,  320000,   None,    None,       65518,     25.19,    False, 7),
    ("Ike",    "moon",   "Duna",   None,        None,   2.782e20, 1.099,  130000,   None,    None,       65518,     1.76,     False, 8),
    ("Dres",   "planet", "Kerbol", None,        None,   3.219e20, 1.128,  138000,   None,    None,       34800,     4.0,      False, 9),
    ("Jool",   "planet", "Kerbol", None,        None,   4.233e24, 7.848,  6000000,  None,    None,       36000,     3.13,     False, 10),
    ("Laythe", "moon",   "Jool",   None,        None,   2.940e22, 7.848,  500000,   None,    None,       52981,     0.5,      True, 11),
    ("Vall",   "moon",   "Jool",   None,        None,   3.109e21, 2.305,  300000,   None,    None,       105962,    2.0,      False, 12),
    ("Tylo",   "moon",   "Jool",   None,        None,   4.233e22, 7.848,  600000,   None,    None,       211926,    0.2,      False, 13),
    ("Bop",    "moon",   "Jool",   None,        None,   3.726e19, 0.589,  65000,    None,    None,       544507,    25.0,     False, 14),
    ("Pol",    "moon",   "Jool",   None,        None,   1.081e19, 0.373,  44000,    None,    None,       901903,    10.0,     False, 15),
    ("Eeloo",  "planet", "Kerbol", None,        None,   1.115e21, 1.687,  210000,   None,    None,       19460,     122.5,    False, 16),
]

# Terrain feature blocks (craters, valleys, terrace, shelf, dunes, volcanoes,
# glacial) authored on top of SURFACES; kept separate so the surface table
# stays about colour and air. Merged into each body's surface in ksp_body().
TERRAIN_FEATURES = {
    "Moho": {
        "craters": {"count": 48000, "min_radius": 300, "max_radius": 12000,
                    "depth": 0.16, "rim": 0.22, "peak": 0.5},
        "volcanoes": {"count": 4, "radius": 8000, "height": 1000,
                      "caldera": 0.16, "caldera_depth": 0.4, "shape": 1.8},
    },
    "Gilly": {
        "craters": {"count": 24000, "min_radius": 25, "max_radius": 1100,
                    "depth": 0.2, "rim": 0.24, "peak": 0.4, "rim_width": 0.6},
    },
    "Kerbin": {
        "valleys": {"depth": 0.2, "levels": 4, "scale": 2, "width": 0.25},
        "shelf": {"height": 80, "strength": 1.0},
        "glacial": {"depth": 0.16, "levels": 2, "scale": 1.2, "width": 0.35,
                    "snowline": 1900},
    },
    "Mun": {
        "craters": {"count": 60000, "min_radius": 250, "max_radius": 14000,
                    "depth": 0.18, "rim": 0.22, "peak": 0.55},
    },
    "Minmus": {
        "craters": {"count": 5000, "min_radius": 180, "max_radius": 5000,
                    "depth": 0.14, "rim": 0.18, "peak": 0.4, "rim_width": 0.7},
    },
    "Shay": {
        "valleys": {"depth": 0.2, "levels": 4, "scale": 2, "width": 0.25},
        "shelf": {"height": 80, "strength": 1.0},
    },
    "Duna": {
        "terrace": {"step": 350, "strength": 0.7, "warp": 0.35},
        "dunes": {"height": 40, "wavelength": 350, "wind_lon": 100,
                  "wind_lat": -25},
        "volcanoes": {"count": 5, "radius": 18000, "height": 3500,
                      "caldera": 0.14, "caldera_depth": 0.4, "shape": 2.0},
    },
    "Ike": {
        "craters": {"count": 30000, "min_radius": 200, "max_radius": 8000,
                    "depth": 0.17},
    },
    "Dres": {
        "craters": {"count": 32000, "min_radius": 200, "max_radius": 9000,
                    "depth": 0.17},
    },
    "Laythe": {
        "valleys": {"depth": 0.2, "levels": 4, "scale": 2, "width": 0.25},
        "shelf": {"height": 80, "strength": 1.0},
    },
    "Vall": {
        "craters": {"count": 60000, "min_radius": 300, "max_radius": 14000,
                    "depth": 0.16},
        "glacial": {"depth": 0.18, "levels": 2, "scale": 1.0, "width": 0.4,
                    "snowline": 600},
    },
    "Tylo": {
        "craters": {"count": 120000, "min_radius": 400, "max_radius": 22000,
                    "depth": 0.15},
    },
    "Bop": {
        "craters": {"count": 34000, "min_radius": 90, "max_radius": 4000,
                    "depth": 0.22},
    },
    "Pol": {
        "craters": {"count": 27000, "min_radius": 70, "max_radius": 3000,
                    "depth": 0.22},
    },
    "Eeloo": {
        "craters": {"count": 47000, "min_radius": 250, "max_radius": 12000,
                    "depth": 0.16},
        "glacial": {"depth": 0.22, "levels": 2, "scale": 1.0, "width": 0.4,
                    "snowline": 1100},
    },
}

# Optional "surface" block: palette (elevation 0..1 -> color), sea_*/,
# ocean ("mesh" | "flat", default "mesh"), amplitude, bands/* for gas giants.
SURFACES = {
    "Kerbol": {
        "palette": [[0.0, [1.00, 0.80, 0.35]], [1.0, [1.00, 1.00, 0.75]]],
    },
    "Moho": {
        "amplitude": 800,
        "palette": [[0.0, [0.35, 0.22, 0.20]],
                    [0.6, [0.50, 0.32, 0.30]],
                    [1.0, [0.65, 0.45, 0.42]]],
    },
    "Eve": {
        "amplitude": 5000,
        "persistence": 0.6,
        "frequency": 1.1,
        "palette": [[0.0, [0.45, 0.08, 0.20]],
                    [0.5, [0.65, 0.15, 0.30]],
                    [1.0, [0.80, 0.40, 0.45]]],
        "atmosphere": {"color": [0.80, 0.85, 0.35], "thickness": 25000,
                       "power": 4.0, "intensity": 0.75,
                       # #625: the profile is authored in KSP_AIR below; the pressure
                       # stays what the old rho0 x H column weighed -- rung A is about
                       # TEMPERATURE, and moving datum and temperature in one diff makes
                       # neither reviewable. Wiki's 5 atm row stays unadopted (#702).
                       "sea_level_pressure": 198456.3,
                       "composition": CO2_HEAVY},
    },
    "Gilly": {
        "amplitude": 400,
        "palette": [[0.0, [0.20, 0.16, 0.32]],
                    [0.7, [0.40, 0.28, 0.45]],
                    [1.0, [0.60, 0.45, 0.50]]],
    },
    "Kerbin": {
        # #1509: surface-mode hub (ground-locked overlook of the launch area).
        # Empty = the default overlook; pose params land here when tuned.
        "hub_camera": {},
        "amplitude": 5000,
        "persistence": 0.6,
        "frequency": 1.1,
        "sea_color": [0.20, 0.45, 0.65],
        "sea_density": 1000,
        "palette": [[0.0, [0.13, 0.45, 0.13]],
                    [0.45, [0.45, 0.55, 0.20]],
                    [0.8, [0.55, 0.45, 0.35]],
                    [1.0, [1.00, 1.00, 1.00]]],
        # #687: the UPPER figure of ksp_bodies.csv's night/day pair. Other bodies are
        # left UNAUTHORED: a day-side maximum is not a mean, and inventing one is a
        # design call.
        "temperature": 288.15,
        # #686: a scale height IS a surface temperature (T = g H M / R), so the old
        # `scale_height: 5500` pinned Kerbin cold; a layer table pays warm datum AND
        # thin aloft. #682 set `height` 85000: shellEdge is max(100 km, 1.2 top), and
        # atmo.h refuses a table whose last level (71 km, resolving above 70 km
        # geometric here) sits at or above `height`.
        "atmosphere": {"color": [0.30, 0.50, 1.00], "thickness": 15000,
                       "power": 4.0, "intensity": 0.7,
                       # US76's sea-level row: 101,325 Pa at 288.15 K; rho0 is that
                       # pair's consequence, resolved by the loader (#739).
                       "sea_level_pressure": 101325.0,
                       "composition": DRY_AIR,
                       "height": 85000,
                       "heights": "geopotential",
                       "layers": [
                           {'alt': 0,     'T': 288.15, 'lapse': -0.0065},
                           {'alt': 11000, 'T': 216.65, 'lapse': 0.0},
                           {'alt': 20000, 'T': 216.65, 'lapse': 0.001},
                           {'alt': 32000, 'T': 228.65, 'lapse': 0.0028},
                           {'alt': 47000, 'T': 270.65, 'lapse': 0.0},
                           {'alt': 51000, 'T': 270.65, 'lapse': -0.0028},
                           {'alt': 71000, 'T': 214.65, 'lapse': -0.002}]},
        # Deck height is metres above the SEA-LEVEL datum (#719), not above the ground.
        "clouds": {"height": 7500, "coverage": 0.6, "freq": 10,
                   "drift": 0.00001},
    },
    "Mun": {
        "amplitude": 2500,
        "persistence": 0.7,
        "frequency": 1.2,
        "palette": [[0.0, [0.35, 0.35, 0.36]],
                    [1.0, [0.65, 0.65, 0.67]]],
    },
    "Minmus": {
        "amplitude": 2000,
        "palette": [[0.0, [0.28, 0.48, 0.55]],
                    [1.0, [0.70, 0.90, 0.90]]],
    },
    "Shay": {
        "amplitude": 3000,
        "persistence": 0.55,
        "frequency": 1.1,
        "sea_density": 1000,
        # A fully ocean world by design (#1495's subsea roadmap): the datum sits
        # above the tallest peak so the census reads 100% water, at Earth-like mean
        # depth; the glint/waves pair mirrors Earth's (#1585's authors).
        "sea_level": 3700,
        "sea_glint": 0.3,
        "sea_waves": 1.0,
        "atmosphere": {"color": [0.40, 0.65, 0.70], "thickness": 22000,
                       "power": 4.0, "intensity": 0.7,
                       # US76 datum pair, same as Kerbin (#700, #739).
                       "sea_level_pressure": 101325.0,
                       # #700 step 2: a sea world under a 188 K datum (the trio lock,
                       # #686) makes the sea a rock. Shay is Kerbin's L4 trojan --
                       # same sunlight -- so 288.15 K needs no climate guess; the
                       # layer table spends the warmth back aloft.
                       "composition": DRY_AIR,
                       # Forced first: the 71 km row resolves above 60 km geometric
                       # here and atmo.h refuses a table reaching `height`. 95 km is
                       # #682's band-gate call. Does NOT move the sky rim (#56).
                       "height": 95000,
                       "heights": "geopotential",
                       "layers": [
                           {'alt': 0,     'T': 288.15, 'lapse': -0.0065},
                           {'alt': 11000, 'T': 216.65, 'lapse': 0.0},
                           {'alt': 20000, 'T': 216.65, 'lapse': 0.001},
                           {'alt': 32000, 'T': 228.65, 'lapse': 0.0028},
                           {'alt': 47000, 'T': 270.65, 'lapse': 0.0},
                           {'alt': 51000, 'T': 270.65, 'lapse': -0.0028},
                           {'alt': 71000, 'T': 214.65, 'lapse': -0.002}]},
        "clouds": {"height": 6000, "coverage": 0.5, "freq": 10,   # datum m (#719)
                   "drift": 0.00001},
    },
    "Duna": {
        "palette": [[0.0, [0.55, 0.22, 0.08]],
                    [0.6, [0.70, 0.35, 0.15]],
                    [1.0, [0.85, 0.60, 0.40]]],
        "atmosphere": {"color": [0.80, 0.48, 0.30], "thickness": 8000,
                       "power": 4.0, "intensity": 0.55,
                       # The old H 13.6 km column's pressure, kept while #625
                       # re-weights the temperature; the wiki's 6.755 kPa is
                       # unadopted (#702).
                       "sea_level_pressure": 600.372,
                       # Duna wears Mars's air at Duna's gravity (#700 step 1). What
                       # it used to author read T0 61.6 K -- under the trio lock
                       # (#686) a 4 km scale height IS a surface temperature, and CO2
                       # precipitates as dry ice below ~148 K. This mix at H 13.6 km
                       # reads T0 209.4 K, datum 600 Pa: Mars's own figures.
                       "composition": CO2_HEAVY},
    },
    "Ike": {
        "amplitude": 1000,
        "palette": [[0.0, [0.45, 0.35, 0.30]],
                    [1.0, [0.70, 0.55, 0.45]]],
    },
    "Dres": {
        "amplitude": 2000,
        "palette": [[0.0, [0.40, 0.15, 0.10]],
                    [1.0, [0.65, 0.35, 0.25]]],
    },
    "Jool": {
        "bands": True,
        "band_count": 9,
        "palette": [[0.0, [0.30, 0.42, 0.45]],
                    [1.0, [0.80, 0.87, 0.83]]],
        "atmosphere": {"color": [0.75, 0.85, 0.85], "thickness": 90000,
                       "power": 3.0, "intensity": 0.6,
                       # A giant's datum is the 1 bar level: the reference file states
                       # every giant row "at 1 bar" (#697), and a body with no ground
                       # has no other non-arbitrary one. (What this used to author --
                       # 2.0 kg/m3 on H 20 km -- weighed 313.9 kPa and read 44.63 K,
                       # 67 K colder than its own sunlight: #738.)
                       "sea_level_pressure": 100000.0,
                       # H2/He with a methane crown: the most fuel-rich air in the
                       # system, 0% oxidizer. KSP's Jool mix, not Uranus's (#636).
                       "composition": H2_HE_CH4_KSP},
    },
    "Laythe": {
        "amplitude": 5000,
        "octaves": 10,
        "persistence": 0.55,
        "frequency": 1.1,
        "sea_color": [0.00, 0.40, 0.45],
        "sea_density": 1000,
        "palette": [[0.0, [0.25, 0.55, 0.25]],
                    [0.7, [0.50, 0.60, 0.35]],
                    [1.0, [1.00, 1.00, 1.00]]],
        "atmosphere": {"color": [0.30, 0.55, 0.90], "thickness": 12000,
                       "power": 4.0, "intensity": 0.7,
                       # US76 datum pair, same as Kerbin (#700, #739).
                       "sea_level_pressure": 101325.0,
                       # #700 step 2, Laythe's half: the world whose whole pitch is a
                       # sea read 150.4 K -- the number that made src/drag.h open the
                       # trio lock. Same US76 rows, converted against its 500 km
                       # radius; the datum must stay above 273 K. Why a Jool moon gets
                       # 288 K is a #687 question.
                       "composition": DRY_AIR,
                       # Forced first: the 71 km row lands at 82,750.6 m geometric on
                       # a 500 km world, so the old 50 km top refuses this table.
                       # 105 km is #682's band rule. At 70 km a circular orbit already
                       # feels 2.36 kPa of q -- drag-heavy well before the edge
                       # (#553/#554).
                       "height": 105000,
                       "heights": "geopotential",
                       "layers": [
                           {'alt': 0,     'T': 288.15, 'lapse': -0.0065},
                           {'alt': 11000, 'T': 216.65, 'lapse': 0.0},
                           {'alt': 20000, 'T': 216.65, 'lapse': 0.001},
                           {'alt': 32000, 'T': 228.65, 'lapse': 0.0028},
                           {'alt': 47000, 'T': 270.65, 'lapse': 0.0},
                           {'alt': 51000, 'T': 270.65, 'lapse': -0.0028},
                           {'alt': 71000, 'T': 214.65, 'lapse': -0.002}]},
        "clouds": {"height": 7000, "coverage": 0.55, "freq": 10,  # datum m (#719)
                   "drift": 0.00001},
    },
    "Vall": {
        "amplitude": 2000,
        "palette": [[0.0, [0.60, 0.20, 0.25]],
                    [1.0, [0.85, 0.70, 0.70]]],
    },
    "Tylo": {
        "palette": [[0.0, [0.45, 0.35, 0.25]],
                    [1.0, [0.75, 0.65, 0.50]]],
    },
    "Bop": {
        "amplitude": 800,
        "palette": [[0.0, [0.30, 0.30, 0.50]],
                    [1.0, [0.60, 0.60, 0.75]]],
    },
    "Pol": {
        "amplitude": 600,
        "palette": [[0.0, [0.30, 0.45, 0.55]],
                    [1.0, [0.70, 0.80, 0.85]]],
    },
    "Eeloo": {
        "amplitude": 5000,
        "palette": [[0.0, [0.60, 0.30, 0.20]],
                    [1.0, [0.80, 0.50, 0.45]]],
    },
}


def ksp_body(name, typ, orbits, sma, ecc, mass, g_wiki, radius, inc_deg, orb_s, rot_s, tilt_deg, has_sea, seed, phase_deg=0):
    """`g_wiki` is NOT emitted (#708): a system file states gravity once, as mass and
    radius, and the loader derives g from them. The wiki's gravity column stays in K as
    the page's independent statement, weighed against that arithmetic in main() -- a
    mistyped mass would otherwise set a body's surface gravity with nothing left to
    disagree.

    The `ps` column is gone with the `power_scaler` key it fed -- a terrain exponent
    that dd2f5c65's height-model rewrite retired. The loader refuses the key; the
    comment in src/system.cpp has the history."""
    b = {
        "name": name,
        "type": typ,
    }
    if orbits:
        b["orbits"] = orbits
    b["radius"] = radius
    b["mass"] = mass
    b["seed"] = seed
    b["has_sea"] = has_sea
    if name in SURFACES:
        # #690: honour the unit marker if a surface table carries one, against the datum
        # radius this body's altitudes will be measured from.
        b["surface"] = resolve_layer_heights(SURFACES[name], radius)
        if name in TERRAIN_FEATURES:
            b["surface"].update(TERRAIN_FEATURES[name])
        # #739: the datum anchor the FILE states is a pressure; the densities authored
        # in SURFACES below are sheet/wiki rows and are converted here. Weigh them in the
        # g the LOADER will use -- G*mass/radius^2 (#708) -- not the wiki column, which
        # is a check figure only.
        anchor_sea_level_pressure(b["surface"], radius, G * mass / (radius * radius))

    if typ == "star":
        b["inertial"] = {"soi": STAR_SOI, "pos": [0, 0, 0], "orb_ang_speed": 0.0}
    else:
        wiki = WIKI_ORBITS.get(name)
        if wiki and wiki.get("period") and orbits in MASS:
            # KSP body: start at the real wiki epoch position (e, i, omega,
            # raan, M). load_system derives a from orb_ang_speed via Kepler III.
            e = wiki["e"] or 0.0
            i = wiki["i"] or 0.0
            omega = wiki["omega"] or 0.0
            raan = wiki["raan"] or 0.0
            M = wiki["M"] or 0.0
            w = spd(wiki["period"])
            nu = true_anomaly_from_mean(M, e)
            inertial = {
                "orb_ang_speed": w,
                "arg_peri": omega,
                "true_anomaly0": nu,
            }
            if i:
                inertial["orb_incl"] = i
            if raan:
                inertial["lon_asc_node"] = raan
            if e:
                inertial["ecc"] = e
            b["inertial"] = inertial
        else:
            # Non-wiki body (Shay): Kerbin's L4 trojan, phase_deg AHEAD of
            # Kerbin along its direction of motion (increasing longitude).
            kb = WIKI_ORBITS.get("Kerbin")
            if phase_deg and kb and kb.get("period"):
                kb_lon = (kb["raan"] or 0.0) + (kb["omega"] or 0.0) \
                    + true_anomaly_from_mean(kb["M"] or 0.0, kb["e"] or 0.0)
                pos = pos_at_longitude(kb_lon + math.radians(phase_deg), sma)
            elif phase_deg:
                pos = pos_at_longitude(math.radians(phase_deg), sma)
            elif typ == "planet":
                pos = [0, 0, -sma]              # longitude +90 deg
            else:
                pos = [-sma, 0, 0]              # longitude 180 deg
            inertial = {
                "pos": pos,
                "orb_ang_speed": spd(orb_s),
            }
            if inc_deg:
                inertial["orb_incl"] = math.radians(inc_deg)
            b["inertial"] = inertial
        rotating = {
            "rot_ang_speed": spd(rot_s),
            # #141: seeded-random epoch spin phase (see make_solar_system.py);
            # tilt_azimuth frees the obliquity node from the ascending node.
            "spin_phase0": phase0(name, "spin"),
        }
        # Axial tilt: lean the spin axis from the orbital normal (0 = omit).
        if tilt_deg:
            rotating["axial_tilt"] = math.radians(tilt_deg)
            rotating["tilt_azimuth"] = phase0(name, "tilt")
        b["rotating"] = rotating
    return b

# Parent masses for the eccentric-orbit fit in ksp_body (Kepler's third law).
MASS = {row[0]: row[5] for row in K}

ksp = {
    "home": "Kerbin",
    "soi_law": "patched_conic",
    "epoch_year": 1,   # fictional systems start at Year 1 (loader default; explicit)
    "skybox": "res/skybox/v1",   # a directory of skybox_{px,nx,py,ny,pz,nz}.png
    # Debris belts (root "belts", src/system.cpp): radii [m] from Kerbol, placed
    # against THIS system's planets -- a naive AU scaling lands the Kuiper band
    # 4.5x beyond Eeloo, where nothing is. The asteroid belt is the Duna..Dres
    # gap; the Kuiper belt grazes Eeloo's apoapsis, pinned by
    # tests/test_belts.cpp.
    "belts": [
        {"name": "asteroid belt", "inner": 2.4e10, "outer": 3.3e10},
        {"name": "Kuiper belt", "inner": 1.08e11, "outer": 1.8e11},
    ],
    # Launch pads: same split as eerbon above. The Kerbol table spans three
    # bodies (Kerbin, Moho, Duna), so it is named for the system, while
    # res/data/earth_launch_sites.json is named for the one body it serves.
    "world_buildings_files": ["res/data/ksp_launch_sites.json"],
    # No inline pads here (#1063); the CLI's site= and the VAB dropdown pick a
    # pad. The zero-velocity polar state e2e wanted is authored by
    # e2e/fixtures/systems/870-kerbin-polar-pad.json now.
    "bodies": [
        ksp_body(*row) for row in K
    ],
}
# Science fields at creation (sci_dist.annotate remains for the CLI).
stamp_system(eerbon)
stamp_system(ksp)

# The committed JSON is generated output: overrides go HERE, not by editing it.
# Shay: co-orbital drift computes 1.3, but design intent is a Duna-class
# interplanetary destination (#128).
KSP_SCIENCE_MULT_OVERRIDES = {"Shay": 1.4}
for _name, _m in KSP_SCIENCE_MULT_OVERRIDES.items():
    _b = next(b for b in ksp["bodies"] if b["name"] == _name)
    _b["science_mult"] = _m

def render(obj):
    import json as _json
    return _json.dumps(obj, indent=2) + "\n"

def write(obj, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(render(obj))
    print("wrote", path)

def check(obj, path):
    import json as _json
    if not os.path.exists(path):
        print(f"MISSING {path}")
        return False
    with open(path) as f:
        committed = _json.load(f)
    # A reference to a missing fragment throws at load, so catch the typo here
    # where the message names the key rather than as a failed system load.
    missing = [f"world_buildings_files: '{name}' not found under {ROOT}"
               for name in obj.get("world_buildings_files", [])
               if not os.path.exists(os.path.join(ROOT, name))]
    # This script is the source of truth for EVERY root key -- the old whitelist
    # is why the hand-edited pads went unnoticed (#226).
    return report(path, diff_documents(committed, obj) + missing)

def author_star_temperature(obj):
    """#687: a star's output is ONE authored number (surface.temperature) that every
    body's insolation derives from, so nothing internal can catch it being wrong --
    the #684/#686 meta-law again. Both these systems author it the same way: the home
    world receives Earth's sun, inverted through solar.h's L = 4 pi R^2 sigma T^4 at
    that world's own rail -- the same reason its air authors 101.3 kPa of dry air, its
    sea is fresh water and its tilt 23.44 deg.

    The wiki's star row states a temperature RANGE instead (Kerbol 4014.95 - 9621.2 K,
    which is a photosphere-to-corona pair, not a surface) and even its LOW end would put
    5,451 W/m^2 on a world built like Earth. It is printed as a disagreement, not used:
    which statement to honour is a design call, not a scrape. Both lines print whether or
    not anything agrees (#685's rule)."""
    star = next(b for b in obj["bodies"] if b["type"] == "star")
    home = next(b for b in obj["bodies"] if b["name"] == obj["home"])
    w = (home.get("inertial") or {}).get("orb_ang_speed")
    assert w, home["name"] + ": no orbital speed to size the star by"
    a = semimajor_axis(G * star["mass"], w)
    T = star_temperature_from_flux(EARTH_SOLAR_FLUX, a, star["radius"])
    star.setdefault("surface", {})["temperature"] = round(T, 2)
    print('  star      %-8s T %9.2f K -> %7.1f W/m2 at %s (%.6g m), from'
          ' "%s receives Earth\'s sun"'
          % (star["name"], T, EARTH_SOLAR_FLUX, home["name"], a, home["name"]))
    rng = WIKI_THERMAL.get(star["name"])
    # Both ends or neither: load_wiki_thermal allows a lone min or max, and printing
    # '%9.2f' of None here would crash the generator over a cosmetic CSV gap.
    if rng and rng[1] is not None and rng[2] is not None:
        lo, hi = rng[1], rng[2]
        flux_lo = SIGMA_SB * lo ** 4 * (star["radius"] / a) ** 2
        print('  wiki      %-8s states %9.2f - %9.2f K, which would put %7.1f W/m2'
              ' there instead -- named, not resolved (#687)'
              % (star["name"], lo, hi, flux_lo))


# #735: albedos authored BY ANALOGY (KSP_ANALOGUE below), read from
# res/systems/solar_system.json rather than retyped -- two files each holding their
# own copy of Earth's albedo drift apart in silence (#636). BOND, never geometrical:
# the sheets state both and they differ (Jupiter 0.538 vs 0.343), and Bond is the
# column the (1-A)S/4 law wants.
KSP_ANALOGUE = {
    # One analogue table for both albedo and swing (#707); values are names in
    # solar_system.json.
    "Moho":   "Mercury",    # hot, airless, grey
    "Eve":    "Venus",      # thick CO2 sky over a hot rock
    "Kerbin": "Earth",      # Earth-shaped by construction
    "Mun":    "Moon",       # airless rock
    "Minmus": "Enceladus",  # bright ice, and the brightest thing the corpus prices
    "Shay":   "Earth",      # authored air, sea and clouds: an Earth-shaped moon
    "Duna":   "Mars",
    "Ike":    "Moon",
    "Dres":   "Moon",       # belt dwarf, same bare-rock bucket
    "Jool":   "Jupiter",    # its ALBEDO is Jupiter's; its temperature still dashes, for the
                            # other reason: a gas giant has no ground to price (#738)
    "Laythe": "Earth",      # air and sea, on 53 W/m2: its wiki temperatures do not fit (#738)
    "Vall":   "Europa",     # cracked ice shell over water, with a thin air of its own
    "Tylo":   "Moon",
    "Bop":    "Phobos",     # dark captured rock
    "Pol":    "Callisto",   # small, dark, outer
    "Gilly":  "Phobos",     # a potato with no shape to speak of
    "Eeloo":  "Pluto",      # dwarf of bright ices; inherits Pluto's self-contradicting sheet too
}
def solar_reference_albedos():
    """{name: (authored Bond albedo, how that file obtained it)} from the reference system
    file. The second half rides along so a borrowed figure cannot lose the fact that it was
    converted there before it was borrowed here: Minmus's albedo is Enceladus's, and
    Enceladus's is a geometric reading times a factor (#687)."""
    import json as _json
    path = os.path.join(ROOT, "res", "systems", "solar_system.json")
    with open(path) as f:
        obj = _json.load(f)
    out = {}
    for b in obj["bodies"]:
        surf = b.get("surface") or {}
        a = surf.get("albedo")
        if a is not None:
            out[b["name"]] = (a, surf.get("albedo_src") or "")
    return out

def solar_reference_even_shares():
    """({name: even share}, {name: how it was priced}, {name: sea-level Pa}) from the reference
    system file. Read rather than retyped: Earth's 0.9323 is fitted from a stated pair by
    make_solar_system.py, and a second copy of that number here is #636's one-constant law and
    a drift waiting to happen. The provenance string rides along so this file can REPEAT that
    file's calibration instead of copying its answers, and the pressures so the air-mass rule
    can be applied to a borrowed body's own air."""
    import json as _json
    path = os.path.join(ROOT, "res", "systems", "solar_system.json")
    with open(path) as f:
        obj = _json.load(f)
    # EVERY body is a key, with None for the ones the corpus refused. A dict of only the
    # priced bodies would make a mistyped analogue name indistinguishable from a refusal --
    # and this table's whole claim is that refusals are visible (#742).
    val, src, p = {}, {}, {}
    for b in obj["bodies"]:
        surf = b.get("surface") or {}
        val[b["name"]] = surf.get("even_share")
        src[b["name"]] = surf.get("even_share_src")
        p[b["name"]] = (surf.get("atmosphere") or {}).get("sea_level_pressure") or 0.0
    return val, src, p


def star_orbiting_descendant(body, by_name):
    """The body on this chain that ORBITS THE STAR directly -- for a moon, its planet. Spelled
    once because two passes need the same walk and the walk is the part that decides a moon reads
    its PLANET's sky, not its own month: the Sun's apparent rate over a moon's horizon is the
    planet's year rate (the Moon turns once in 27.3 days and its sun moves once in 29.5), and a
    moon locked to its planet still has a day."""
    cur = body
    while cur.get("orbits"):
        par = by_name.get(cur["orbits"])
        assert par, "body %s orbits %r, which this system does not have" % (
            cur["name"], cur["orbits"])
        if par.get("type") == "star":
            return cur
        cur = par
    return None


def mean_orbit_to_star(body, by_name):
    """The MEAN orbit of the nearest ancestor of `body` that orbits the star, the way
    atlasDossier() picks it: a moon reads its PLANET's rail, because its own distance to
    the sun swings over its month and no single figure there is honest."""
    cur = star_orbiting_descendant(body, by_name)
    if cur is None:
        return None, None
    par = by_name[cur["orbits"]]
    n = (cur.get("inertial") or {}).get("orb_ang_speed") or 0.0
    if n <= 0.0 or par.get("mass", 0.0) <= 0.0:
        return None, None
    return semimajor_axis(G * par["mass"], n), cur["name"]

def author_ksp_albedos(obj):
    """#735: put a Bond albedo on the shipped bodies, and print what it costs them.

    The print is the reviewable half. bb_T is what the star's own light and this albedo
    imply -- an airless global mean, NOT this body's ground -- so against the wiki's
    stated night/day temperature pair it says whether the two authored halves of this
    world agree about its sun. Where they do not, the line NAMES the disagreement and
    nothing resolves it, exactly as author_star_temperature() does for the star: Laythe's
    airless mean sits 86 K below the mildest reading its own wiki row states, which is a
    fact about the file and not a bug in the arithmetic, so it is filed as one."""
    by_name = {b["name"]: b for b in obj["bodies"]}
    star = next(b for b in obj["bodies"] if b.get("type") == "star")
    sT = (star.get("surface") or {}).get("temperature") or 0.0
    assert sT > 0.0, "author_ksp_albedos() must run after author_star_temperature()"
    lum = 4.0 * math.pi * star["radius"] ** 2 * SIGMA_SB * sT ** 4
    ref = solar_reference_albedos()
    # Every non-star body is either priced or named. A body added to the system and left
    # out of this table would silently regain the hole #735 just filled -- and the shipped
    # file is the one place the atlas' dash is a player-facing thing.
    named = {b["name"] for b in obj["bodies"] if b.get("type") != "star"}
    assert named == set(KSP_ANALOGUE), (
        "KSP_ANALOGUE and this system disagree: only in the system %s, only in the table %s"
        % (sorted(named - set(KSP_ANALOGUE)), sorted(set(KSP_ANALOGUE) - named)))
    for name, spec in KSP_ANALOGUE.items():
        body = by_name.get(name)
        assert body, "KSP_ANALOGUE names a body this system does not have: " + name
        a_star, rail = mean_orbit_to_star(body, by_name)
        flux = (lum / (4.0 * math.pi * a_star * a_star)) if a_star else 0.0
        analogue = spec
        assert analogue, "KSP_ANALOGUE names %s with no analogue: say why in the table" % name
        ref_pair = ref.get(analogue)
        a = ref_pair[0] if ref_pair else None
        # No nested brackets: this lands inside the dossier's own "(...)" around the number.
        src = "via %s%s" % (analogue,
                       ", converted" if ref_pair and ref_pair[1] else "")
        assert a is not None, ('no authored albedo for %r in solar_system.json for %s: the '
                               'reference file must price an analogue this system borrows'
                               % (analogue, name))
        assert 0.0 <= a < 1.0, "%s: albedo %g is not a Bond albedo" % (name, a)
        body.setdefault("surface", {})["albedo"] = a
        body["surface"]["albedo_src"] = src
        if not a_star:
            print('  albedo    %-8s %5.3f  %s' % (name, a, src))
            continue
        bb = blackbody_temperature(flux, a)
        # The CSV pair is a NIGHT/DAY extreme, never averaged into an authored number
        # (#687). An airless mean landing OUTSIDE the pair means the body's two
        # authored halves disagree about its sun (#735's sanity check; #738).
        # DELIBERATELY the one-end fitter, not make_solar_system.py's three-rung
        # fit_even_share_pair: wiki rows are often (record low, average) and a
        # least-squares rung would price those -- Duna's wiki 150-233 K straddles its
        # air datum and passes the anchor gate when it should not (#742). Pinned by
        # e2e/science/735 (Duna: via Mars).
        rng = WIKI_THERMAL.get(name)
        note = ''
        if rng and rng[1] is not None and rng[2] is not None:
            lo, hi = rng[1], rng[2]
            note = ('  wiki night/day %9.2f - %9.2f K against an airless mean of %9.2f K%s'
                    % (lo, hi, bb,
                       '' if lo <= bb <= hi else '  <-- OUTSIDE the pair, filed'))
        print('  albedo    %-8s %5.3f  %7.1f W/m2 at %s -> %7.1f K  %s%s'
              % (name, a, flux, rail, bb, src, note))


# #625 (rung A): datum temperature is AUTHORED:
#     T = airless mean at the body's Bond albedo (#735) + an authored gap.
# Gaps are claims (Eve +65 CO2 column; Duna +5 Mars's; Jool +40 internal heat).
# Lapses are convective limits (g/cp); the lid sits where the column would freeze
# its own air out. `top` is chosen by the band gate (check_atmo_band.py, in `make
# test`): published tops are NOT adoptable (Eve's 90 km leaves 1e-9 Pa).
KSP_AIR = {
    "Eve":    {"gap": 65.0, "via": "CO2 greenhouse",
               "lapse": -0.0090, "trop": 9000.0, "top": 31000.0},
    "Duna":   {"gap": 5.0, "via": "CO2 greenhouse (Martian)",
               "lapse": -0.0035, "trop": 18000.0, "top": 50000.0},
    "Jool":   {"gap": 40.0, "via": "internal heat, no ground",
               "lapse": -0.00066, "trop": 60000.0, "top": 600000.0},
    # Nothing is emitted for these; the pass prints their gap so the row is
    # reviewed the same way.
    "Kerbin": {"table": "US76, datum 288.15 K"},
    "Shay":   {"table": "Kerbin's table, 550 km moon (#700)"},
    "Laythe": {"table": "Kerbin's table, sea world (#700); +175 K is Jool's tides, #738"},
}

def author_ksp_air_thermal(obj):
    """#625: emit the three exponential airs as authored layer tables, and print every
    air body's datum beside the light it is built on. Print first, refuse second: a pass
    that says nothing is indistinguishable from one that checked nothing (#685)."""
    by_name = {b["name"]: b for b in obj["bodies"]}
    star = next(b for b in obj["bodies"] if b.get("type") == "star")
    sT = (star.get("surface") or {}).get("temperature") or 0.0
    assert sT > 0.0, "author_ksp_air_thermal() must run after author_star_temperature()"
    lum = 4.0 * math.pi * star["radius"] ** 2 * SIGMA_SB * sT ** 4
    air = {b["name"] for b in obj["bodies"]
           if (b.get("surface") or {}).get("atmosphere")}
    # Same coverage discipline as KSP_ALBEDOS: a new air body left out of this table
    # would silently regain a scale-height thermometer, and the atlas would print its
    # temperature as fact.
    assert air == set(KSP_AIR), (
        "KSP_AIR and this system's airs disagree: only in the system %s, only in the "
        "table %s" % (sorted(air - set(KSP_AIR)), sorted(set(KSP_AIR) - air)))
    for name, spec in KSP_AIR.items():
        b = by_name[name]
        at = b["surface"]["atmosphere"]
        a = (b.get("surface") or {}).get("albedo")
        assert a is not None, ("%s has air but no albedo: its datum temperature is built "
                               "on the light, so the two halves must both exist (#735)"
                               % name)
        a_star, rail = mean_orbit_to_star(b, by_name)
        assert a_star, "%s has air but no rail to the star to read its light from" % name
        flux = lum / (4.0 * math.pi * a_star * a_star)
        bb = blackbody_temperature(flux, a)
        pair = wiki_pair_note(name, at["layers"][0]["T"]) if "table" in spec else ""
        if "table" in spec:
            T0 = at["layers"][0]["T"]
            print('  air T     %-8s %7.1f K of light + %6.1f K  -> %7.2f K datum, '
                  '%d levels: %s%s' % (name, bb, T0 - bb, T0, len(at["layers"]),
                                       spec["table"], pair))
            continue
        assert "scale_height" not in at and "layers" not in at and "height" not in at, (
            "%s: KSP_AIR owns this body's profile, so the surface block must not also "
            "state one (two sources, one of them silent)" % name)
        T0 = round(bb + spec["gap"], 2)
        trop_T = round(T0 + spec["lapse"] * spec["trop"], 2)
        assert 0.0 < spec["trop"] < spec["top"], "%s: tropopause above the ceiling" % name
        assert trop_T > 0.5 * T0, (
            "%s: a lapse of %.5f K/m leaves %.2f K at %.0f m -- the lid is colder than "
            "half the datum, which is not a troposphere" % (
                name, spec["lapse"], trop_T, spec["trop"]))
        at["layers"] = [{"alt": 0.0, "T": T0, "lapse": spec["lapse"]},
                        {"alt": spec["trop"], "T": trop_T, "lapse": 0.0}]
        at["height"] = spec["top"]
        pair = wiki_pair_note(name, T0)
        print('  air T     %-8s %7.1f K of light + %6.1f K (%s) -> %7.2f K datum, '
              'lapse %5.2f K/km to %.0f km, lid %7.2f K, top %.0f km%s'
              % (name, bb, spec["gap"], spec["via"], T0, -1000.0 * spec["lapse"],
                 spec["trop"] / 1000.0, trop_T, spec["top"] / 1000.0, pair))

def author_ksp_diurnal(obj):
    """#724 rung C: the ground's SWING, from the wiki's night/day pair, through the same
    one-knob law make_solar_system.py fits -- utils/ground_model.py holds the law so the two
    generators cannot each invent one (#636).

    The law has ONE number (the even share f: how much of the surface's own emission the air
    and the spin spread evenly), so a stated pair over-determines it: fit on the night end,
    predict the day end, and the residual is the finding. For this catalogue the residuals
    are large and that is worth reading. The wiki's `max` for Kerbin IS its average
    temperature (288.15 K), so the pair states a night extreme with no day extreme, and the
    model's day end lands 105 K above it; Duna and Laythe are the same shape. Eve is the one
    body whose pair is a genuine night/day pair around this file's anchor, and its swing is
    authored. Nothing here edits a wiki: a pair that will not fit is printed and left
    unauthored, and the dossier dashes the row (#727)."""
    by_name = {b["name"]: b for b in obj["bodies"]}
    star = next(b for b in obj["bodies"] if b.get("type") == "star")
    sT = (star.get("surface") or {}).get("temperature") or 0.0
    assert sT > 0.0, "author_ksp_diurnal() must run after author_star_temperature()"
    lum = 4.0 * math.pi * star["radius"] ** 2 * SIGMA_SB * sT ** 4
    rows, unpaired, n_authored = [], [], 0
    for body in obj["bodies"]:
        name = body["name"]
        if body.get("type") == "star":
            continue          # its pair is a photosphere-to-corona range, not a surface
        rng = WIKI_THERMAL.get(name)
        if not rng or rng[1] is None or rng[2] is None:
            unpaired.append(name)
            continue
        lo, hi = rng[1], rng[2]
        a_star, rail = mean_orbit_to_star(body, by_name)
        flux = (lum / (4.0 * math.pi * a_star * a_star)) if a_star else None
        albedo = (body.get("surface") or {}).get("albedo")
        # ground_anchor() is the ONE anchor rule, shared with make_solar_system.py and
        # spelled again (identically) in src/groundtemp.h for the game. The derived
        # black-body goes in as an argument: this generator already has a pinned spelling
        # of that law, and a module minting a fourth is #636's complaint.
        derived = (blackbody_temperature(flux, albedo)
                   if (flux and albedo is not None) else 0.0)
        T0, why = ground_anchor(body, derived)
        if T0 is None:
            rows.append('  diurnal   %-8s pair %8.2f - %8.2f K, but %s'
                        % (name, lo, hi, why))
            continue
        f, note = fit_even_share(T0, lo, hi)
        if f is None:
            rows.append('  diurnal   %-8s dash  anchor %7.2f K (%s)\n%20s%s'
                        % (name, T0, why, '', note))
            continue
        surf = body.setdefault("surface", {})
        surf["even_share"] = f
        # fit_even_share() fits the NIGHT end, which is the end this law guarantees; the
        # dossier prints that beside the two ends so the wiki's own pair can be read against
        # the model's (#687).
        surf["even_share_src"] = SRC_PAIR_NIGHT
        n_authored += 1
        at = (body.get("surface") or {}).get("atmosphere") or {}
        air_note = even_share_air_note(name, f, at.get("sea_level_pressure"),
                                       night_K=lo, anchor_K=T0, anchor_why=why)
        rows.append('  diurnal   %-8s f=%.4f  anchor %7.2f K (%s)\n%20s%s%s'
                    % (name, f, T0, why, '', note,
                       ('\n%20s%s' % ('', air_note)) if air_note else ''))
    for r in rows:
        print(r)
    # Every body in this system reaches a knob one way or the other: a fitted pair, or the
    # defaults pass below (analogue, then the air-mass rule). "Refused" here is a pair the law
    # cannot meet -- Jool, whose wiki max is 19% above what its own air datum implies -- and
    # it is printed rather than swallowed, not a hole in the file.
    print('  diurnal   %d bodies state a wiki temperature pair: %d authored a swing from it, '
          '%d refused it and take the defaults pass; %d state none and take it too'
          % (len(rows), n_authored, len(rows) - n_authored, len(unpaired)))


def author_ksp_air_follow(obj):
    """#724 rung D: put the air-follow knob on the bodies KSP_AIR_FOLLOW names, and say so.
    The value is INVENTED (no source states how far an air follows its ground), and the
    print says INVENTED rather than dressing a named analogy over it. A body left out of the
    table keeps kFollowUnauthored in C++ and its air profile exactly as authored."""
    for name, k in KSP_AIR_FOLLOW.items():
        body = next((b for b in obj["bodies"] if b["name"] == name), None)
        assert body, "KSP_AIR_FOLLOW names a body this system does not have: " + name
        at = (body.get("surface") or {}).get("atmosphere")
        assert at, "%s has no air to couple to its ground" % name
        assert (body.get("surface") or {}).get("even_share") is not None, (
            "%s: an air-follow knob with no ground swing is a knob with nothing to follow"
            % name)
        at["air_follow"] = k
        print('  air follow %-7s %.3f  INVENTED: no source states how far an air follows '
              'its ground' % (name, k))


# #742/#749: the wiki's "night/day" pair for Kerbin/Duna/Laythe is really (record
# low, average), so there is no pair to fit (#742). Two rules fill the gap, both read
# rather than typed (#636): borrow the analogue's knob through KSP_ANALOGUE, or
# default to the air-mass rule and say DEFAULT in the dossier.
KSP_DIURNAL_FITTED = {"Eve"}   # the one body whose wiki pair is a genuine night/day extreme

# #738, settled: a banded world's ground IS the authored 1 bar level (#689), so the
# anchor chain reading an air's base temperature as a ground is the only anchor Jool
# has. Jool's own wiki pair is refused by the fit, so it lands on the DEFAULT rule
# like the other four banded worlds.

# #724 rung D: which airs may feel their ground. Named, not blanket -- only the two
# Earth-like worlds. Lives HERE, not make_solar_system.py: invented analogies belong
# in the shipped file (#735, #742).
KSP_AIR_FOLLOW = {"Kerbin": AIR_FOLLOW, "Laythe": AIR_FOLLOW}

# v1 wind: INVENTED rows -- the print says INVENTED and check_fact_wind's waiver
# table (for CITED figures) must not be bent to cover these. wind_gen "rhines"
# expands every air (#1546): Ro 0.11-0.55 is the jet regime (docs/aero.md), and
# the equatorial belt keeps amplitude 1, so the fastest wind is the anchor's own.
# q/Mach figures came from the game (--atlas-dump), not a fourth aero law.
KSP_WIND = {
    # Earth's authored column: same mix and profile as Kerbin, so it transfers row
    # for row. 60 m/s on Eve costs 1.11 kPa (densest air in the catalogue);
    # anything livelier wants #716's cap, not a bigger number here.
    "Kerbin": [(0.0, 5.0), ("trop", 40.0)],
    "Shay": [(0.0, 5.0), ("trop", 40.0)],
    "Laythe": [(0.0, 5.0), ("trop", 40.0)],
    "Eve": [(0.0, 10.0), (5000.0, 60.0)],
    # One row: at 0.015 kg/m3 even a 30 m/s jet costs 3 Pa.
    "Duna": [(0.0, 10.0)],
    # Subsonic by a factor of three at the fastest row.
    "Jool": [(0.0, 120.0), (30000.0, 300.0)],
}


def author_ksp_wind(obj):
    """Give every Kerbal air a wind column expanded into Rhines belts, and refuse a hole.

    Coverage is checked the way KSP_AIR's is: a body added to this system with air and no row
    here would regain a silently calm sky, which is the one outcome an author never notices
    (src/system.cpp made a missing wind key a load error for the same reason). The file
    carries the anchors plus wind_gen; the loader expands them (atmo.h:windGenerate), the
    same spelling Uranus/Neptune use in the catalogue. `alt` is metres GEOMETRIC ("trop"
    reads the converted tropopause)."""
    air = {b["name"] for b in obj["bodies"]
           if (b.get("surface") or {}).get("atmosphere")}
    assert air == set(KSP_WIND), (
        "KSP_WIND and this system's airs disagree: only in the system %s, only in the table %s"
        % (sorted(air - set(KSP_WIND)), sorted(set(KSP_WIND) - air)))
    for name, rows in KSP_WIND.items():
        body = next(b for b in obj["bodies"] if b["name"] == name)
        at = body["surface"]["atmosphere"]
        assert "wind" not in at, (
            "%s: KSP_WIND owns this body's wind, so the surface block must not also state one "
            "(two sources, one of them silent)" % name)
        out, prev = [], -1.0
        for alt, speed in rows:
            if alt == "trop":
                assert len(at.get("layers", [])) > 1, (
                    "%s: no tropopause to put a jet at" % name)
                alt = at["layers"][1]["alt"]
            assert alt > prev, "%s: wind rows must rise with altitude" % name
            assert 0.0 <= alt < at["height"], (
                "%s: wind row at %.0f m is not inside the air (top %.0f m)"
                % (name, alt, at["height"]))
            prev = alt
            out.append({"alt": alt, "east": speed, "north": 0.0})
        at["wind"] = out
        at["wind_gen"] = "rhines"
        print('  air wind  %-7s %s  INVENTED [rhines] (analogue: %s)'
              % (name, ", ".join("%.0f m/s at %.0f m" % (r["east"], r["alt"]) for r in out),
                 KSP_ANALOGUE.get(name, "?")))


def author_ksp_diurnal_defaults(obj):
    """#742/#749: price the swing for every shipped body, by analogy first and by the air-mass
    rule second.

    Guards: a body already priced by the fitted pass is never overwritten; a body marked
    FITTED must have been priced; and a body with no anchor -- no stated ground, no air datum,
    no albedo to derive a black-body from -- is refused exactly as the fitted pass refuses it,
    because a knob with no anchor is a shape with no size. The calibration (the air pressure at
    which a world's day and night meet, and the airless floor) is MEASURED from the reference
    file's own fits and pressures, which is only possible because that file carries
    even_share_src: provenance in a file is what lets a second file reuse its arithmetic
    instead of retyping its answers."""
    by_name = {b["name"]: b for b in obj["bodies"]}
    star = next(b for b in obj["bodies"] if b.get("type") == "star")
    sT = (star.get("surface") or {}).get("temperature") or 0.0
    lum = 4.0 * math.pi * star["radius"] ** 2 * SIGMA_SB * sT ** 4
    ref, ref_src, ref_p = solar_reference_even_shares()
    named = {b["name"] for b in obj["bodies"] if b.get("type") != "star"}
    assert named == set(KSP_ANALOGUE), (
        "KSP_ANALOGUE and this system disagree: only in the system %s, only in the table %s"
        % (sorted(named - set(KSP_ANALOGUE)), sorted(set(KSP_ANALOGUE) - named)))
    # The reference file's calibration, measured from its own gate-passing fits. Earth is the
    # air case, the Moon the airless floor; Venus (a stated ~0 range, not a fit) and Mars (a
    # pair its own mean denies) are excluded by the src strings, exactly as they are there.
    fits = {n: f for n, f in ref.items()
            if f is not None and ref_src.get(n) in (SRC_PAIR_NIGHT, SRC_PAIR_DAY,
                                                    SRC_PAIR_BOTH)}
    p_ref, floor, cal = calibration_from_fitted(fits, ref_p)
    print('  diurnal   %s' % cal)
    for name, analogue in KSP_ANALOGUE.items():
        body = by_name[name]
        surf = body.setdefault("surface", {})
        if name in KSP_DIURNAL_FITTED:
            assert surf.get("even_share") is not None, (
                "%s is in KSP_DIURNAL_FITTED but author_ksp_diurnal() authored no swing" % name)
            continue
        assert analogue in ref, (
            "KSP_ANALOGUE borrows %s from %r, which solar_system.json has no body named -- a "
            "typo here would otherwise read as that body's refusal" % (name, analogue))
        f = ref[analogue]
        how = "by analogy to %s" % analogue
        # A borrowed figure keeps the hop it came from, the way the albedo path does: 0.0153
        # on Moho is Mercury's, and Mercury's is OUR airless floor, so "via Mercury"
        # alone would stop one link short of the rule that actually priced it (#687). A
        # borrowed FIT needs no marker -- a fit is the strongest kind of number we have.
        borrowed_src = "via %s" % analogue
        if f is not None and (ref_src.get(analogue) or "").startswith("DEFAULT"):
            borrowed_src += ", defaulted"
        if f is None:
            p = (surf.get("atmosphere") or {}).get("sea_level_pressure") or 0.0
            f, dsrc = default_even_share(p, p_ref, floor)
            how = ('%s at %g Pa, where %s states no swing either'
                   % (dsrc, p, analogue))
        assert 0.0 <= f <= 1.0, "%s: even share %g is not in [0,1]" % (name, f)
        a_star, rail = mean_orbit_to_star(body, by_name)
        flux = (lum / (4.0 * math.pi * a_star * a_star)) if a_star else 0.0
        albedo = surf.get("albedo")
        derived = (blackbody_temperature(flux, albedo)
                   if (flux and albedo is not None) else 0.0)
        T0, why = ground_anchor(body, derived)
        if T0 is None:
            print('  diurnal   %-8s dash  (%s says f=%.4f but %s: nothing to anchor on)'
                  % (name, how, f, why))
            continue
        assert surf.get("even_share") is None, (
            "%s: the fitted pass already authored a swing; the defaults pass must not "
            "overwrite it" % name)
        surf["even_share"] = f
        surf["even_share_src"] = borrowed_src if f is not None and ref[analogue] is not None \
            else dsrc
        at = surf.get("atmosphere") or {}
        note = even_share_air_note(name, f, at.get("sea_level_pressure"),
                                   night_K=night_T(T0, f), anchor_K=T0, anchor_why=why)
        print('  diurnal   %-8s f=%.4f  anchor %7.2f K (%s)  %s%s'
              % (name, f, T0, why, how,
                 ('\n%20s%s' % ('', note)) if note else ''))


# #794 step 5: the ground's PHASE LAG, priced by ground_model.py:lag_phase.
# Airless bodies only: under a sky the column, not the surface, sets the ground's day,
# and this corpus prices columns with even_share/air_follow. One Gamma (lunar
# regolith) applied everywhere; below LAG_AUTHOR_FLOOR a body is printed, not kept.
# RULE: no lag beside a share that was FITTED or solved on a world this formula
# calls slow -- a lag also DAMPS the swing, and that damping may already be paid
# for in the share (double charge). Shares from the DEFAULT airless floor are safe
# (the floor is calibrated from the Moon's solved pair, whose damping is ~1); Eeloo
# via Pluto is the refusal this catches, and it is derived, not a name on a list.
def reference_ground_lags():
    """{name: (tau, damping)} for the REFERENCE corpus, priced by the same formula this file
    applies to KSP. Read rather than authored -- solar_system.json keeps its unlagged ground and
    this pass does not touch it -- because the question being asked is about a number that file
    already owns: how much of a borrowed even share is diurnal damping, which depends on how fast
    the world it was fitted on turns. Loading and pricing the whole catalogue costs milliseconds
    and keeps the judgement derived instead of retyped (#636/#687)."""
    import json as _json
    path = os.path.join(ROOT, "res", "systems", "solar_system.json")
    with open(path) as f:
        obj = _json.load(f)
    by_name = {b["name"]: b for b in obj["bodies"]}
    star = next(b for b in obj["bodies"] if b.get("type") == "star")
    sT = (star.get("surface") or {}).get("temperature") or 0.0
    assert sT > 0.0, "the reference star states no surface temperature; there is no light to price against"
    lum = 4.0 * math.pi * star["radius"] ** 2 * SIGMA_SB * sT ** 4
    out = {}
    for b in obj["bodies"]:
        if b.get("type") == "star":
            continue
        priced = price_ground_lag(b, by_name, lum)
        if priced is not None:
            tau, _T0, _ws, _why = priced
            out[b["name"]] = (tau, lag_effect(tau)[0])
    return out


def share_lag_conflict(name, surf, ref_lag):
    """Why this body's even share may already be paying for the flattening a phase lag would buy,
    or None when it plainly is not. Keyed on the share's own provenance string, because that is
    the only place the file says whether the number is a measurement or a rule:
      * fitted HERE (SRC_PAIR_*): the pair is that world's own stated day and night, whatever
        physics brought them together, so a lag on top is the same flattening billed twice;
      * borrowed from an analogue whose fit was used ("via X", not "via X, defaulted"): judge the
        analogue -- if this formula leaves it damped below LAG_BORROW_DAMP_FLOOR, its pair cannot
        be a bare rock's rotation, so the share carries a claim this body would then repeat;
      * a DEFAULT rule (the airless floor, the air-mass rule) or a borrow that DEFAULTED: no
        measurement of a slow world in it, so no double count. Note the airless floor IS a
        measurement -- of the Moon, a world at tau 0.023 -- which is exactly why it is safe."""
    src = surf.get("even_share_src") or ""
    share = surf.get("even_share")
    if share is None:
        return None
    if src in (SRC_PAIR_NIGHT, SRC_PAIR_DAY, SRC_PAIR_BOTH, SRC_PAIR_LEAST):
        return ("its even share %.4f was fitted from THIS body's stated pair (%s), which is the "
                "real world's day and night whatever brought them together; a lag laid on top "
                "bills the same flattening twice" % (share, src))
    if src.startswith("via ") and not src.endswith(", defaulted"):
        analogue = src[4:]
        rl = ref_lag.get(analogue)
        if rl is None:
            return None
        tau_a, damp_a = rl
        if damp_a >= LAG_BORROW_DAMP_FLOOR:
            return None
        return ("its even share %.4f is %s's SOLVED pair, and this same formula puts %s at tau "
                "%.1f (damping %.3f) -- a bare skin that slow keeps no diurnal cycle at all, so "
                "that share is doing an atmosphere's spreading, not a rock's rotation. A tau of "
                "this body's own on top bills the flattening twice; the fix is to re-solve this "
                "swing or borrow an analogue the formula leaves undamped"
                % (share, analogue, analogue, tau_a, damp_a))
    return None


def price_ground_lag(body, by_name, lum):
    """(tau [phase rad], anchor_K, omega_solar [rad/s], why) for one body, or None when it has no
    spin and no orbit to make a day. Shared by the KSP pass and the reference corpus so the two
    cannot drift apart -- the refusal rule below judges an analogue by the same arithmetic it uses
    on a body it is about to author.

    omega_solar is the STAR's apparent rate over this horizon, which is the rate a phase lag is
    measured against and is NOT the body's own orbital rate when the body is a moon: the Moon turns
    once in 27.3 days and its sun moves once in 29.5, because the pair orbits the star (see
    star_orbiting_descendant). Reading a moon's own rate instead would say "synchronous, tau 0" and
    leave every Jool moon with an instantaneous map.
    Both spin and orbit are scalars in these files, so |rot - w_year| is the PROGRADE reading. Past
    90 deg of tilt the orbit term adds instead of subtracting -- Venus spins retrograde and its sun
    closes in 116.75 d, SHORTER than its 243 d sidereal day -- and Eeloo's 2.14 rad tilt is that
    side of the line. The correction is negligible here (w_year is 1.2e-4 of the spin, so tau moves
    0.01 %), and obliquity itself does not enter the MEAN solar rate at all: a tilted world's sun
    still walks its longitude at rot -/+ w_year; what tilt changes is the declination and therefore
    which latitudes have a day at all, and the row answers those with its polar branches. Filed
    separately as the open question it is: one tau per body on a world whose seasons are its latitude.
    """
    rot = (body.get("rotating") or {}).get("rot_ang_speed")
    kid = star_orbiting_descendant(body, by_name)
    if rot is None or kid is None:
        return None
    w_year = (kid.get("inertial") or {}).get("orb_ang_speed") or 0.0
    ws = abs(rot - w_year)
    if ws <= 0.0:
        return None, None, None, "star-synchronous: the sun stands still in this sky"
    a_star, _rail = mean_orbit_to_star(body, by_name)
    flux = (lum / (4.0 * math.pi * a_star * a_star)) if a_star else 0.0
    albedo = (body.get("surface") or {}).get("albedo")
    derived = (blackbody_temperature(flux, albedo)
               if (flux and albedo is not None) else 0.0)
    T0, why = ground_anchor(body, derived)
    if T0 is None:
        return None, None, None, "no anchor: the swing row already dashes here"
    return lag_phase(GAMMA_REGOLITH, ws, T0), T0, ws, why


def author_ksp_ground_lag(obj):
    """#794 step 5: write surface.lag_tau (and its provenance) on the airless bodies whose
    thermal parameter clears the floor, and print the sweep for the ones that do not."""
    by_name = {b["name"]: b for b in obj["bodies"]}
    star = next(b for b in obj["bodies"] if b.get("type") == "star")
    sT = (star.get("surface") or {}).get("temperature") or 0.0
    assert sT > 0.0, "author_ksp_ground_lag() must run after author_star_temperature()"
    lum = 4.0 * math.pi * star["radius"] ** 2 * SIGMA_SB * sT ** 4
    ref_lag = reference_ground_lags()
    authored = declined = 0
    for body in obj["bodies"]:
        if body.get("type") == "star":
            continue
        name = body["name"]
        surf = body.get("surface") or {}
        assert surf.get("lag_tau") is None, (
            "%s: something already authored a phase lag; this pass owns the knob" % name)
        priced = price_ground_lag(body, by_name, lum)
        if priced is None:
            print('  lag       %-8s none  (no spin, or nothing to orbit)' % name)
            continue
        tau, T0, ws, why = priced
        if tau is None:
            print('  lag       %-8s none  (%s)' % (name, why))
            continue
        damp, peak = lag_effect(tau)
        day = TWOPI / ws
        if surf.get("atmosphere"):
            print('  lag       %-8s skip  (air: this is a bare radiating skin, not a surface '
                  'under a column; tau would be %.2f)' % (name, tau))
            continue
        if tau < LAG_AUTHOR_FLOOR:
            print('  lag       %-8s below floor  (tau %.3f: peak up to %+.1f deg after noon -- '
                  'atan(tau), so a polar-day figure; damping %.3f, solar day %.2f h at %.1f K)'
                  % (name, tau, peak, damp, day / 3600.0, T0))
            continue
        conflict = share_lag_conflict(name, surf, ref_lag)
        if conflict:
            declined += 1
            print('  lag       %-8s DECLINED  (tau %.2f) -- %s' % (name, tau, conflict))
            continue
        surf["lag_tau"] = tau
        surf["lag_tau_src"] = SRC_LAG_THERMAL
        authored += 1
        print('  lag       %-8s tau %.6f  (peak up to %+.1f deg after noon -- that is '
              'atan(tau), exact for a polar-day row and an upper bound elsewhere; damping '
              '%.3f, solar day %.2f h, anchor %.1f K)'
              % (name, tau, peak, damp, day / 3600.0, T0))
    print('  lag       %d authored, %d declined by provenance, floor %.2f rad of phase'
          % (authored, declined, LAG_AUTHOR_FLOOR))


def main():
    ap = argparse.ArgumentParser(
        description="Generate res/systems/{old,ksp}_system.json, or --check "
                    "that the committed files match this script.")
    ap.add_argument("--check", action="store_true",
                    help="verify the committed JSONs still match, without "
                         "writing anything; exit non-zero on any drift")
    args = ap.parse_args()
    targets = [
        (eerbon, os.path.join(ROOT, "res", "systems", "old_system.json")),
        (ksp, os.path.join(ROOT, "res", "systems", "ksp_system.json")),
    ]
    # These bodies are hand-typed from wiki figures: mass and radius state g's inputs
    # (#708), so the wiki's gravity column is weighed here as a CHECK -- a mass a
    # digit off would set every derived figure wrong the same way, agreeing with itself.
    bad = []
    # Both generators size a star with sigma and weigh an air column with G, and both
    # spell those constants as COPIES of the loader's. Check that first: a generator
    # that has drifted from src/ produces files that pass every other check here and
    # describe a different universe in play (#687/#707).
    cbad = check_constants_match_src(verbose=True)
    if cbad:
        for m in cbad:
            print('DRIFT   constants: ' + m)
        raise SystemExit('utils/ and src/ disagree about a physical constant')
    # Not a per-file question: this one checks the CONVERSION every file's air was
    # written with, on synthetic bodies no generator emits (#739). Its own refusal
    # message, because the tally below prints 'body gravity' and would mislabel it.
    abad = check_anchor_conversion(verbose=True)
    if abad:
        for m in abad:
            print('DRIFT   anchor conversion: ' + m)
        raise SystemExit('utils/atmo_units.py cannot convert an authored density '
                         'into the datum pressure the loader inverts')
    for obj, _path in targets:
        author_star_temperature(obj)
    bad += check_scraped_gravity({row[0]: {'g': row[6], 'mass_kg': row[5],
                                          'radius_m': row[7]} for row in K},
                                 verbose=True)
    # #735, and only for the shipped system: the legacy Eerbon file stays unauthored on
    # purpose. It is a frozen fixture (tests/test_belts.cpp builds on it), not a showcase,
    # and leaving it dashed keeps the absent-reading path loaded by a file the tests use.
    author_ksp_albedos(ksp)
    # The same invention layer the catalogue runs, wired here as a roster check: every KSP
    # body's albedo comes from KSP_ANALOGUE above, so this prints "nothing invented" -- and if
    # an analogue is ever dropped, it prints the INVENTED row instead of letting a body lose
    # its anchor and its ground temperature in silence.
    invent_missing_albedos(ksp["bodies"])
    # #625 after #735 on purpose: an authored air temperature is built on the light, so
    # the albedos have to be in the object before the airs are.
    author_ksp_air_thermal(ksp)
    # ... and the ground's swing, which reads the airs the line above just authored.
    author_ksp_diurnal(ksp)
    author_ksp_diurnal_defaults(ksp)
    # #794 step 5 after the swings: this pass reads the anchor the passes above settled and
    # refuses to author a phase lag onto a swing that already carries one (KSP_LAG_DECLINED).
    author_ksp_ground_lag(ksp)
    author_ksp_air_follow(ksp)
    # Last of the air passes: a wind column is authored on top of a profile the passes above
    # have already settled, and "trop" reads that profile's own tropopause.
    author_ksp_wind(ksp)
    if bad:
        for m in bad:
            print('DRIFT   wiki gravity: ' + m)
        raise SystemExit('%d KSP wiki gravity rows disagree with the same table\'s own'
                         ' mass and radius' % len(bad))
    if args.check:
        ok = True
        for obj, path in targets:
            ok = check(obj, path) and ok
        raise SystemExit(0 if ok else 1)
    for obj, path in targets:
        write(obj, path)

main()

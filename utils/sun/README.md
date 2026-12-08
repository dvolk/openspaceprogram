# Sun check

`suncheck.py` reproduces the game's Earth sun direction from
`res/systems/solar_system.json` and finds sunrise/sunset at any Earth pad or
runway in `res/data/earth_*.json`. It reads only those JSON files.

## The Cairo result

Cairo, 2000-01-01:

```
game geometric (renderer)    rise 04:54:44   set 15:00:27 UTC
local mean solar             rise 07:00:41   set 17:06:24   (UTC + lon/15h)
local civil (UTC+2)          rise 06:54:44   set 17:00:27
reference geometric (NOAA)   rise 04:54:30   set 15:00:12 UTC
reference apparent           rise 04:50:11   set 15:04:31 UTC
```

The clock in the game is explicitly UTC, so `15:00:27 UTC` is `17:00` in Cairo.
The `Solar:` row prints time at **lon 0**, which at this instant is `14:56`, so
both on-screen clocks look like 15:00 while the local time is 17:00. The game
also models no refraction and no solar disc, so its geometric sunset is ~4 min
earlier than the apparent sunset you would see outside.

The engine agrees: `./osp --solar-log` at 15:00 UTC prints `elev=0.08..0.09 deg`.

## Long-term drift

Fixed (#1356). Earth's spin is now authored so the **solar** day is exactly the
civil 86400 s: `spin = 2*pi/86400 + orb_ang_speed`, under `CIVIL_SUN` in
`utils/make_solar_system.py`. It used to come from the fact sheet's rounded
sidereal `rot_s = 86164.2 s`, which measured a solar day of 86400.101 s and
walked Cairo's sunset 16 min late by 2026, 31 min by 2050.

`--stats` confirms the shipped JSON carries the rule:

```
$ python3 utils/sun/suncheck.py --stats --body Earth
  sidereal day                 86164.099 s
  mean solar day               86400.000 s
  clock-day drift (86400 s)    +0.000 s/day     # was 86400.101 / +0.101
```

On its own that proves little: `--stats` computes `2*pi/(spin - orb_ang_speed)`
from the very JSON the rule wrote. The witnesses are `--site` against NOAA, and
the engine's own `--solar-log`. Since #1486 the NOAA half runs unattended -- see
*What CI weighs* below.

Game geometric sunset minus NOAA geometric sunset at Cairo:

| date       | before  | after  |
|------------|--------:|-------:|
| 2000-01-01 | +14.9 s | +14.9 s |
| 2010-06-21 | +397.6 s | +11 s |
| 2020-01-01 | +745.1 s | +6 s |
| 2026-01-01 | +964.1 s | +3 s |
| 2040-09-23 | +1553.4 s | +50 s |
| 2050-01-01 | +1840.1 s | -8 s |

What is left is not the clock slipping -- `clock-day drift` is exactly zero and
the residuals do not grow with elapsed time. Two separate things remain:

- **Seasons (#202, #145).** The sim's year is 365.256 d under a 365.2425
  calendar, so its equinoxes slide off the calendar's. Through this script's own
  frame model the September equinox lands 3,878 s *early* at the epoch and
  44,342 s = 0.513 d *late* by 2040. Carrying that epoch offset forward at the
  `+1166.4 s/year` this script's `--stats` prints predicts 42,778 s, so the two
  agree to 1,565 s in 40 years -- the leftover 39 s/yr is the reference series'
  own year length, not a second bug. Sub-solar declination is then +0.200 deg
  off the reference's, and a 0.200 deg declination error lengthens a geometric
  Cairo day by 55.7 s, which is most of that +50 s.
- **Noon.** On top of it the sim's solar noon sits ~22 s late at that date: rise
  and set come out -5.4 s / +50.3 s, while a symmetric 55.7 s longer day would
  split -27.9 s / +27.9 s. Unattributed -- equation-of-time differences between
  one fixed Kepler rail and the reference's series, probably.

Sun times inside ~50 s at any date means settling the season slip, which is
separate from #1356.

The sidereal day became 86164.0994 s, 9 ms from the real 86164.0905 s: the
rounded fact-sheet figure this replaced was 110 ms off, so the lock is closer to
reality than what it replaced.

Still open and separate: the ~19 min/year **season** drift against Gregorian
dates (#202, #145) — a 365.256 d year under a 365.2425 calendar.

## What CI weighs (#1486)

`make test-gen` runs `--selftest`. It weighs Cairo's sun against the NOAA series
at two instants and reddens past 0.10 deg on either:

| arm                       | game − NOAA | reddens at a day error of |
|---------------------------|------------:|--------------------------:|
| spawn epoch, t=54,000 s   | +0.0478 deg | ~50 s/day                 |
| 26 Julian years on, t=820,551,600 s | −0.0398 deg | ~0.003 s/day     |

Those last numbers are measured, not assumed: at the epoch a spin error that
makes the civil day 8.66 s long moves the sun 0.0174 deg, and the same error at
the far arm moves it 2.87 deg. So the epoch arm alone could never have caught
#1356 -- a 0.1 s/day slip is 0.0002 deg there. Reverting Earth's spin to the
pre-#1356 value reddens the far arm by 3.4073 deg (exit 1) while the epoch arm
stays green at +0.0480. Which arm is sharp depends on where the sun sits in its
diurnal arc, so a future arm should be chosen for its lever, not its date.

Both arms weigh **this script's model** of the sky, not the renderer's; the
engine's own elevation is tied to it by `e2e science/1356-b`. Settling the season
slip (#202, #145) will move these residuals -- 0.10 deg is ~2.5x the current
worst, so re-measure the table rather than loosening the number.

## Run it

```sh
python3 utils/sun/suncheck.py --site cairo --tz 2
python3 utils/sun/suncheck.py --site cairo --date 2026-01-01 --tz 2 --astral
python3 utils/sun/suncheck.py --all-sites --date 2000-01-01
python3 utils/sun/suncheck.py --stats
python3 utils/sun/suncheck.py --selftest
```

Site mode is Earth-only (the site table and NOAA reference are Earth data).
`--body` other than Earth is accepted only with `--stats`.

`--astral` needs the optional astral module, which the repo env carries
(`middleware/py_env/requirements.txt`, #1359); every other mode runs on bare python3:

```sh
middleware/py_env/venv/bin/python utils/sun/suncheck.py --site cairo --tz 2 --astral
```

`--date` is the local mean-solar date. UTC times outside that local day are
tagged `-1d`/`+1d`.

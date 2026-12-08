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

The clock day is exactly 86400 s, but the authored Earth data measures a solar
day of 86400.101 s. Sunset therefore walks late by `0.101 s/day`: ~16 min by
2026, ~31 min by 2050. This is recorded as issue **#1356** with fix options.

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

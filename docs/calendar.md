# Calendar: two clocks, one sun, and the stamps they print

Reference for agents getting oriented in the calendar system. Like
docs/terrain.md and docs/science.md, this is a map of what the code does TODAY,
not a spec: dated decisions live here with their reasons, and a law that changes
must change its sentence here in the same commit.

Companion docs: docs/science.md §7 names the Lab's stamps -- THIS doc owns
their spelling. docs/save.md §3 owns the sim-second timestamps the save carries;
the calendar itself is never saved (section 5). The solar geometry the debug
window's Solar row reads lives in src/insolation.h (starFromBody,
subsolarLonLat, solarSecOfDay), not here.

## 1 · Where everything lives

| Piece | Where | Notes |
|---|---|---|
| The whole law | `src/calendar.h` | header-only: `Calendar`, `CalTime`, the two `make`s, `at`, the four formatters, `cal_day_index`, `fmt_cal_eta`. |
| The builder | `src/system.cpp` | `measureSolarDay` (:101), the per-body calendar block + `epoch_utc` parse (:3135-3180). |
| The solar row | `src/insolation.h` | `starFromBody`/`subsolarLonLat`/`solarSecOfDay` -- the debug window's geometric solar time (#741). |
| The stamps | `src/gameui.cpp` (HUD clock :450, debug rows :1957-1995, planner departure :812), `src/gameui_menus.cpp` (hub bar :220, Flight Summary :422-471), `src/gameui_instruments.cpp` (HSI ETA :944-947), `src/science.h` (Lab rows :405/412), `src/game.cpp` (Summary duration + event stamps :2810-2817), `src/gameui_atlas.cpp` (Lab rebuild :63, day-length row :200) | Every stamp reads the HOME calendar, except the debug Local row. |
| The data | system JSONs | `epoch_year` (solar systems author 2000), `epoch_utc` (the solar family authors 2000-01-01T00:00:00Z). |
| Unit test | `tests/test_calendar.cpp` | 296 lines; the derived/civil/eta laws all pinned. |
| e2e | flight/1347-b, science/1356-b, ui/741, ui/1356-a | Listed in section 6. |

## 2 · Two calendars, one authorship

**The derived home-planet calendar (#201).** The day unit D is the SOLAR day,
measured by `measureSolarDay` -- never `2*pi/spin_rate`: sidereal slides off the
sun and is wrong for Venus / Triton / a tidally locked Moon. The measurement
probes the subsolar longitude over the HELIOCENTRIC year (a moon's local orbit
does not close the sun, so its own period wobbles with epoch), sweeps the
wrapped longitude deltas (|sweep| = 2pi * solar days per probe), and is NOT the
first sun-return at t=0 either -- that walks the equation of time. A body locked
to the sun (|sweep| < 1e-6) falls back to its sidereal day.

The year is the true orbital period Y = 2pi/orb_ang_speed, snapped to
round(Y/D) WHOLE days so the boundaries fall on local midnight. Twelve months:
round(N/12) preferred, floor-split fallback so every month gets >= 1 day. A year
shorter than 12 days gets just a day count (`has_year()` false -- the
tidally-locked Moon's "day" is its orbit, so no months).

**The civil calendar (#202).** A system JSON may author `epoch_utc`
(`YYYY-MM-DD` or `YYYY-MM-DDTHH:MM:SSZ`, parsed strictly -- month/day counts
checked against `civil_month_days`). The system's t=0 IS that civil epoch, and
the HOME body's clock becomes proleptic-Gregorian: fixed 86400 s days (NEVER
the solar day), `days_per_year = 365` (an approximation only -- it splits
`fmt_cal_duration`'s "1y .."), and the epoch's seconds-of-day so a non-midnight
`epoch_utc` works. Every OTHER body keeps its own derived day: civil is the
home clock only.

**`epoch_year`** is the year number displayed at t=0: solar systems author 2000
(J2000-referenced phases), fictional systems start at Year 1 (the default).
**Stars** get no spin, so an invalid calendar: every formatter answers false
with an empty buffer, and the UI degrades to raw seconds.

## 3 · The dial: `at()` and the 24-hour mapping

The clock's hours are a 24-dial over the day: 1 hour = `day_seconds/24` -- on
the 6-hour home day, "1 sim s = ~4 dial s" (the test's own words). Both arms of
`at(t)` floor the day count and map the remainder through `lround`; the rounded
seconds can hit 86400, so both clamp to 86399 -- the civil arm's clamp ROLLS
the date forward, and `cal_day_index` must agree with that bump (section 4).

The civil arm runs from the civil epoch instant (`epoch_sod + t`), the derived
arm from t=0 in the body's own day. **Not a bug**: the game year is sidereal
and Gregorian is tropical, so seasons drift against calendar dates --
`year_seconds` is the seasonal handle, kept true even though the clock snaps.

Earth's escape from that drift is authorship, not arithmetic (#1356): Earth's
spin comes from its SOLAR day (CIVIL_SUN in the generator, a9dcc304), so the
measured solar day equals the civil 86400 s and the clock stays true to the sun
-- before that lock the clock day was 0.1 s short and the sunset had drifted
16 minutes by 2026.

## 4 · The formatters: zero-alloc, false with no line

All four write into a caller buffer and return false (buffer emptied) when
there is no calendar line -- a star, or `t < 0`:

- `fmt_cal_time` -- the long stamp: civil `%04d-%02d-%02d %02d:%02d UTC`,
  derived `Year %04d Day %d/%d %02d:%02d` (day-of-year via `cal_day_of_year`),
  no-year `Day %d %02d:%02d`.
- `fmt_cal_compact` -- the event-list stamp: `Yr %04d Day %d %02d:%02d`, civil
  without the UTC word. The Lab rows and the Flight Summary's event lists use
  it; a 0 calendar degrades to name-only (science.md §7).
- `fmt_cal_duration` -- elapsed time as a home-calendar span: the
  `1y 2d 3h 04m` ladder, trimming to the largest two units; an invalid clock
  degrades to whole seconds (`%.0fs`).
- `cal_day_index` + `fmt_cal_eta` (#1347) -- an arrival said as a CLOCK time:
  `07:21`, or `07:21+1` when it lands tomorrow. `kEtaMaxClockDays` = 7: past a
  week the time describes a date the suffix cannot carry, and "printing it to
  the minute claims a precision a range-over-speed estimate never had". The
  finiteness check runs on the ARRIVAL, not the estimate: one check covers a
  NaN eta and a pair of finite doubles that overflowed alike, and `(long)` of
  either is undefined rather than a date. `cal_day_index` exposes the split
  `at()` makes internally ("is it still today?"), civil arm carrying `at()`'s
  rounding bump so the card and the test cannot disagree.

`cal_day_of_year` splits by mode: civil months are leap-aware
(`civil_month_days`: /4, not /100, unless /400), derived months are the
`month_days` table.

## 5 · Who stamps what -- and the calendar is never saved

Every player-facing stamp reads `sys.home->cal`: the HUD clock line, the hub's
top bar, the Flight Summary (duration + event stamps), the transfer planner's
departure line, the HSI's ETA corner, the Lab's provenance stamps. Two read
another body: the debug window's **Local** row (the ship's current body, when
not home) and the debug **Solar** row -- geometric solar time at surface lon 0
(#741: the one UI number that reads the sun; `solarSecOfDay` of the subsolar
point, east-positive longitude per #200; geometric, NOT a mean-time table;
painted with `uiText` so `--ui-list` can read it, which is what the case pins).
The atlas's day-length row prints `solar_day_seconds` -- for a civil home that
is the MEASURED solar day beside the 86400 s clock (#1356-a pins the home
world's day row reading as one whole civil day).

**The calendar is not saved.** A save carries sim seconds (the science rows'
`ran_at`/`recovered_at`, save.md §3); the Lab re-stamps them through the
INCOMING system's home calendar on load -- the same seconds can print a
different stamp in a different system, which is correct: the stamp is a
view, the second is the fact.

## 6 · Re-derive, do not quote

- **Unit**: `tests/test_calendar.cpp` -- the Eerbon/KSP-Kerbin rates
  (D = 21600.0 s, the canonical 6 h solar; the sidereal 21549 s is NOT what
  the clock uses), Y = 9,203,545 s -> 426 days = 11 x 36 + a 30-day twelfth,
  epoch 4724; midnight rollovers at day/month/year; the 23:59:59 clamp; the
  locked Moon's day-count; the star's invalid calendar; civil round-trips
  (1970/2000 pins), the leap rules, the solstice pin `2000-06-21 01:38 UTC`
  (day-of-year 173), a non-midnight epoch; and #1347's spellings (`07:21`,
  `23:59`, `07:20+1`, `08:20+2`, `07:20+7`, eight days -> false).
- **e2e**: flight/1347-b (the ETA's +1-day suffix appears and drops as the
  estimate tightens), science/1356-b (26 years in, the sun stands on the
  horizon at the civil clock time), ui/741 (the debug Solar row is wired to
  the sim's own sun and day), ui/1356-a (the atlas day row reads the civil
  day).
- **Data**: `epoch_utc`/`epoch_year` in the system JSONs; the solar family
  authors 2000-01-01T00:00:00Z.
- **History**: `git log --oneline -- src/calendar.h` plus the calendar block
  of `src/system.cpp` is the dated-decisions quarry.

## 7 · Dated decisions

Harvested from the real history; SHAs are commit abbreviations, dates are
author dates. Revocable on purpose — disagree with the reason, not with the file.

- `c28838dd` 2026-08-23 — the home-planet clock: months, the year-4724 epoch,
  local time. The calendar is a view of the sim clock, never a second clock.
- `93c4b97a` 2026-09-28 — journal SoI events + Flight Summary stats: the event
  lists arrive, and with them the compact stamp.
- `6824c139` 2026-10-04 — `epoch_year` is authored in the JSON; the solar
  systems start at 2000, their phases J2000-referenced.
- `78a6e73d` 2026-10-04 — fictional systems start at Year 1; the default is 1.
- `d76d8c89` 2026-10-08 — the day is sized from the GEOMETRIC solar day
  (#201): the HUD's time-of-day had been sliding 3m56s per solar day off the
  sun, because a sidereal day is not a solar day.
- `92fe12d9` + `718cafe0` 2026-10-08 — the optional proleptic-Gregorian civil
  calendar via `epoch_utc` (#202): the generator teaches it, and the parse
  takes a time-of-day, so a non-midnight epoch works.
- `c85cc2df` 2026-12-02 — the HSI card's other corner answers "when do I get
  there" (#1347): an arrival as a clock time, not a span.
- `4c980567` 2026-12-02 — the HSI corner's guards earn their keep (#1347): the
  week cutoff, the arrival-side finiteness check, the day-index agreement.
- `a9dcc304` 2026-12-08 — Earth's spin comes from its solar day, not the fact
  sheet (#1356): CIVIL_SUN in the generator, so the civil clock stays true to
  the sun instead of drifting its sunset 16 minutes by 2026.

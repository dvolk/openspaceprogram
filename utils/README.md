# utils/

Tooling, not shipped code -- nothing here compiles into the game. The exceptions are
`doc/`, whose licence record and per-library notice texts are copied verbatim into every
release artifact, and `aero_faceprobe.cpp`, which compiles into a tool binary under `build/`
(see "Measuring an aero anchor"). The coupling points the other
way: comments in `src/` and `tests/` name these scripts as the second spelling of a number or a
law (`atmo.h` / `atmo_units.py`, `groundtemp.h` / `ground_model.py`, `constants.h` /
`check_atmo_band.py`) -- 48 such mentions in `src/` and `tests/` alone, 101 across the repo
outside `reports/`. Renaming or moving a script breaks seam documentation, not just a path.

## Gates

- `make lint` -- `ci_lint.py --self-test`, then `ci_lint.py` (hygiene, file size, JSON
  parseability, secret shapes), then a byte-compile pass over `utils` and `e2e`. `HYGIENE_SKIP`
  inside `ci_lint.py` is hygiene-only: the size gate and the secret scan still see every tracked
  file.
- `make test-gen` -- `lint`, then the pins that need only stdlib: `audit_cli_dials
  --check`, `sci_phase`, `sci_dist --self-test` and `--check res/systems/*.json`,
  `sysdiff`, `gen_systems --check`, `make_solar_system --check`, `ground_model
  --self-test`, `check_atmo_band` x2, `check_ship_skin` x2, `e2e/index.py --check`,
  `e2e/run.py --self-test`.
- `make test-py` -- `test-gen`, then the four that import third-party modules: `art/gen_parts
  --check`, `art/check_mesh_pins.py`, `heightmaps/gen_earth_hm.py --verify`, `skybox/make_skybox.py
  --verify --out res/skybox/dsm_1024_g3_ds2`. Without trimesh/numpy/PIL they are reported as
  skipped, never silently vanished (#220).
- `make test-parts` -- `art/gen_parts.py --check` on its own, same skip guard.

`make test` runs `test-gen` and `test-parts` alongside the unit tests, and the CI job
(`.gitea/workflows/lint.yml`) runs exactly `make test-gen` -- so a gate that fails CI is a gate
you can reproduce here. Packaging: `make appimage` / `make deb`, which build first and then call
`make_appimage.sh`, `make_deb.sh` and `debian/`.

Two scripts are reports you read rather than gates that stop you: `fixture_drift.py`
(how far the frozen e2e world trails `res/systems`, and `e2e/run.py` prints its count
once per run) and `audit_cli_dials.py --dump` (every numeric dial with its validator
and its shipped default).

## Trimming comments by hand

`comment_editor.py` is a local Flask workbench for the second comment pass: the file
with its comments highlighted, an editor that splices just the comment text back into
the source (Save / Delete / one-level Undo), and a prompt box that sends one comment to
a llama.cpp server (`--llm-url`, default `http://localhost:8080`) for a lazy trim.
Comment spans come from the pre-commit gate's own lexer (shebangs excepted), so the
tool and the gate agree on language and spans. Run `python3 utils/comment_editor.py`
and open http://127.0.0.1:5000; needs flask and pygments (`--self-test` needs only
pygments). Writes are atomic and refused when the file changed on disk since loading;
reports/, e2e/fixtures/, docs/ and vendored trees are read-only.

## Measuring an aero anchor (#1214)

`aero_faceprobe.cpp` is the Newtonian face integral over a shipped hull mesh: the
measurement the `drag_*_sup` anchors in `res/data/parts.json` were authored from (#635), and
therefore the source of a Cd figure that tests pin. It compiles into a tool, not into the
game -- `make aero-faceprobe`, then run the path it prints, from the repo root. `--part
<name>` resolves that part's mesh through parts.json and prints the probe's Cd beside the
authored anchor and what the ship bills with it (x the global `drag_cd` 1.2), which is exactly
the pair #635's authoring error confused: authoring the probe's 1.331 straight into
`drag_side_sup` bills 1.597, 20% over its own source. The tool sat in gitignored `tmp/n1099/`
while its numbers were pinned in tests, which is what #1214 is about.

## Regenerating an asset

`make_solar_system.py`, `gen_systems.py` and `art/gen_parts.py` write their own file with no
arguments and weigh the committed file against themselves with `--check`. That `--check` is the
drift pin: #186 was a Kuiper radius sitting 1.5x out for two days because nothing regenerated it.

- `res/systems/*.json` -- run `make_solar_system.py` **first**, then `gen_systems.py`, always in
  that order. `gen_systems.py` reads the committed `solar_system.json` and re-derives the air-mass
  calibration from it (#749), so regenerating ksp first silently bakes the old calibration in.
  `--check` catches a stale pair; it cannot catch a wrong order. Between them they own
  `solar_system{,_measured,_named,_full}.json`, `ksp_system.json` and `old_system.json`;
  `lag_playground.json` and `wind_playground.json` are hand-authored and no generator owns them.
- `res/data/parts.json` -- `art/gen_parts.py`. Its part sizes come from whatever meshes ship in
  `res/meshes`, only some of which have a generator here. `check_ship_skin.py` is a separate
  thing and stays at this level: it weighs `surface` attach points against their parent's skin,
  for round parents only (a plate's contact lands on the face by construction), with 28 of 83
  shipped rows waived at the value each was measured at.
- `heightmaps/gen_earth_hm.py` and `skybox/make_skybox.py` carry `--verify`/`--check` but read
  untracked sources under `staging/**/data` (GeoTIFFs, EXRs), so they do not run on a fresh clone.
  `make_skybox.py` also writes into `staging/skybox/bakes/` unless you name `--out`, which is why
  the gate passes `--out res/skybox/dsm_1024_g3_ds2`.
- The mesh and texture generators live in `art/` (see `utils/art/README.md`), and have no
  `--check` of their own; `art/check_mesh_pins.py` is the gate instead (#1051). It regenerates
  each pinned asset into a temp tree and weighs the bytes -- 42 assets from 13 generators, 3.3 s
  -- and fails if a `res/meshes/*.obj` CLAIMS to be generated (`# generated by gen_x.py ...`)
  without being pinned or excused with a reason. Six of them -- `gen_gear.py`, `gen_kerbal.py`,
  `gen_ladder.py`, `gen_leg.py`, `gen_platform.py`, `gen_station.py` -- name their own output
  instead of taking a destination path, so they take `--out ROOT` and refuse to replace a file
  that already exists unless you pass `--force` (both from `art/gen_out.py`). Before that,
  `python3 utils/art/gen_gear.py --help` -- gen_gear has no argparse -- simply rewrote
  `res/meshes/gear.obj`, and nothing would have noticed.

## Data that lives here

- `rss/` -- scraped NASA NSSDC / JPL sheets plus the WGCC rotation standard: 297 tracked files,
  9.8 MB. `rss/html` (19 files, 223 KB) is a **build dependency** -- `make_solar_system.py --check`
  parses it on every commit -- so it stays tracked.
- `rss/asteroids/raw/` is mostly **tracked** (266 files: SBDB JSONs, the extracted LCDB column
  reference, the by-size and TNO lists). Only `lc_*.csv`, `lcdb_pds_readme.pdf` and `mpcorb/` are
  gitignored; `mpcorb/` is 175 MB of that and stays out on purpose (983 MB as text, reissued
  daily). Do not clean this directory wholesale.
- `ksp_bodies.csv` -- tracked, read by `gen_systems.py` (orbits and thermal columns);
  `gen_ksp_csv.py` rebuilds it from the wiki, merging axial tilt from `ksp_system.csv`, which is
  the older hand-maintained table and is gitignored.
- `parts_wiki/` -- `gen_parts_wiki.py` output, gitignored; re-run to refresh.

## Conventions

- Sibling data is `os.path.join(HERE, ...)`, with `HERE = os.path.dirname(os.path.abspath(__file__))`.
  The repo root is two `dirname()`s up at the top level and three inside `art/`, `heightmaps/` and
  `skybox/`. Move a script deeper without fixing that and it writes into `utils/res/`: the checked
  generators fail loudly, and the six that name their own output fail on the spot
  (`gen_out.ship()` refuses to replace a file that exists). In `art/` nobody re-derives it -- they
  import `REPO_ROOT` from `gen_out.py`.
- A module opens by saying what it generates and where its source of truth is. 13 of the 18
  scripts at this level use a docstring and 5 a `#` header; all 21 under `art/` use a docstring.
  Either is fine, having neither is not.
- `art/check_mesh.py` inspects one mesh; `art/rescale_obj.py` rewrites one. No gate runs either.

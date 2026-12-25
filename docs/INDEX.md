# INDEX.md — the docs map

One page per area, and this page is the map of pages. Every doc here is a map
of what the code does TODAY, not a spec: dated decisions live inside with their
reasons, quoted numbers are snapshots to re-derive (each doc's last section
says how), and a law that changes must change its sentence in the same commit.
Start from the area you are touching; the "Companion docs" line at the top of
each page names the neighbours.

## World and ground

| Doc | Owns |
|---|---|
| `terrain.md` | the ground: heights, the patch tree, collision, colour, the sea, the shells on top |
| `terrain-quality.md` | how to JUDGE the ground: the probes, the analyzer, the corpus baseline, a symptom rubric |
| `water.md` | water physics |
| `aero.md` | the air: atmosphere density, drag, wind — and what the aero model does with it |
| `sites.md` | Kerbin's launch-site roster: what is authored, where it moved, what a parked hull reads |
| `buildings.md` | the laws that turn a building JSON row into a placed, driven, frame-carrying place |
| `survey.md` | the `--survey` site-sweep mode (tests/test_buildings) |
| `calendar.md` | the two clocks (derived solar-day, civil Gregorian) and the stamps they print |

## Vehicle and flight

| Doc | Owns |
|---|---|
| `parts.md` | what a part IS, and what it is allowed to do |
| `staging.md` | the press, the drain, and the book |
| `ground-contact.md` | who holds up a hull that is standing on the ground |
| `guidance.md` | ascent guidance: the law, the driver, and what v1 does not do |
| `eva.md` | the EVA kerbal, the roster, and the laws a suit runs |
| `vab.md` | the VAB editor: placement, snap, the node tree |

## Career and data

| Doc | Owns |
|---|---|
| `save.md` | saving and loading a career: the format, the version gate, the load transaction |
| `state-classification.md` | which fields are WORLD / DERIVED / PRESENTATION -- the P2 field-ownership rule and the canonical hash principles |
| `science.md` | families, keys, storage, recovery, and the Atlas/Lab |
| `audio.md` | one device, three voices, and silence everywhere |

## Presentation and shape

| Doc | Owns |
|---|---|
| `camera.md` | the camera, its frames, and the per-frame pass order |
| `render.md` | shaders: slots, names, and what is still positional |
| `perf.md` | where the time and the allocations go |
| `architecture.md` | DRAFT: the shape of the code and what we are shaping it toward |

Filed from whole-game review area 20 (#1760); the nine area docs it asked for
(save, vab, staging, eva, guidance, science, buildings, audio, calendar) landed
2026-12-23. The UI layer's missing doc is #1742, still open.

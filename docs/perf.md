# perf.md — where the time and the allocations go

Reference, not a spec. Numbers are **snapshots** of one build on one box: re-derive with
the recipe at the bottom rather than quoting them. This file exists so measured history
lives once here instead of being copied into code comments (QWEN.md).

## Profiles are renderer-relative

heaptrack counts the driver's allocations too, and the driver depends on how the game was
started. Measured on the same source, 2026-09:

| | 09-23 (Xvfb + llvmpipe) | 09-28 (SDL offscreen + EGL) |
|---|---|---|
| allocations / 30 s | 2,150,646 | 158,466 |
| temporary % | 68% | 4.3% |

llvmpipe inflates driver-side counts ~13x. So: compare a capture only against one taken
on the same box with the same `SDL_VIDEODRIVER`, and read **our own symbols** rather than
totals. Under EGL on this box (Radeon 780M / radeonsi) the driver still contributes ~63%
of the frames' allocation *calls* through `ImGui_ImplOpenGL3_RenderDrawData`; those
stacks bottom out in unsymbolized `libgallium` addresses.

The "leaked at exit" figure is not a leak list: it is SDL texture surfaces, the streamed
music buffer and Bullet's collision config — lifetime allocations that outlive `main`.

## The 2026-12-21 pass (#1684)

First run since 09-28. Rig: a full autopilot ascent from the pad to a 150 km orbit
(both the atmospheric and the vacuum leg), 42,000 frames / 1,166.65 s of sim.

| rig | before | after | delta |
|---|---|---|---|
| ascent, allocations | 1,389,764 | 1,108,595 | −20.2% |
| ascent, temporary | 221,950 | 66,497 | −70.0% |
| 09-28's 30 s racer rig, same box | 266,607 | 212,341 | −20.4% |
| 09-28 rig, temporary | 74,780 | 22,583 | −69.8% |

Per-frame for the ascent: 33.1 → 26.4 allocations.

### What was wrong

Both fixes are the same mistake — a container rebuilt from scratch inside a per-tick loop:

| site | before | after | what it was |
|---|---|---|---|
| `PhysicsEngine::tick` | 250,069 | 307 | `std::unordered_map<const btCollisionObject *, PrevVel>` cleared, reserved and emplaced on **every substep**: one node allocation per body per tick. Now a sorted vector refilled in place; the two per-manifold asks are `std::lower_bound` + equality. The 307 that remain are Bullet's own `btAllocDefault` inside `stepSimulation`. |
| `Vehicle::droppedPartsAtStage` | 31,115 | 6 | returned a fresh `std::vector<Part *>` per call, and `stageIsDue()` calls it every logic tick an ascent law is armed. It now fills the member `dropOut_` and hands it back by reference. |

Behaviour was unchanged: the 58 printed sim rows of the ascent capture are byte-identical
before and after, and `e2e 1487 1553 928 38 960` gives 23/24 with one pre-existing
known-red.

### What the capture still names

- **Not ours: ~250k allocations inside SDL per frame** (2.00 `SDL_GetWindowSizeInPixels`
  + 2.00 `SDL_GetDisplayForWindow` + 1.00 `SDL_SetNumberProperty` + 1.00 `strdup`),
  reached from `ImGui_ImplSDL3_NewFrame`. 18% of the post-fix total. Filed as **#1686**;
  both files are submodules, so the fix is a bump or an upstream question, not a patch.
- **`Vehicle::applyAeroForce` 12,074.** These are `SilhouetteMemo`'s per-node partition
  columns (#1090/#947/#1106): each filled node owns six small vectors, so the allocation
  *is* the cached data, not scratch — ~2,400 node fills over the ascent. Cutting it means
  flattening the columns to a strided buffer, which is a data-layout decision, not an
  allocation fix.
- **Terrain streaming: `GeoPatch::requestSubdivide` 4,032 + `JobRunner::poll` 3,762**,
  and `Mesh::FromData` 16,213 — mostly boot, some in-flight as patches subdivide. The
  09-28 `reserve()` fixes there still hold; the residual is per-mesh upload buffers.
- **Boot, not hot path:** `load_parts_catalog` 15,267, `Game::mintCrewPool` 11,251,
  Assimp ~13,200, `CheckShader` 3,355, CLI parse 2,771.

### Knobs left in the two fixed sites

`PhysicsEngine::tick` now pays a per-substep `std::sort` over `sizeof(PrevEntry) == 80`
elements instead of hashing. At ~300 bodies that is cheap and `Bullet`'s body order is
near-stable between ticks, but if it ever shows up in a *time* profile: sort a 16-byte
`(ptr, index)` key array rather than the payload, or exploit the near-sorted input.

## The 2026-12-24 pass (#1685 session, A/B-decomposed)

Re-ran the ascent rig after the #1685 kernel-extraction session (Sink seams, clock
seams, observation flags, world-extraction steps 1-3, M2a/M2b fleet hash). Raw totals
moved vs the 12-21 after (+7.7% allocations, +73% temporary), but that comparison spans
content commits, so an A/B at `876baccd` -- the commit before the session's 22 --
decomposes the delta:

| rig | #1684 after (12-21) | 876baccd (pre-session) | bb377e8b (post-session) |
|---|---|---|---|
| ascent, allocations | 1,108,595 | 1,196,439 | 1,193,852 |
| ascent, temporary | 66,497 | 116,200 | 115,178 |
| ascent, leaked | 28,634 | 29,599 | 29,254 |

- **Session delta (876baccd -> bb377e8b): allocations -2,587 (-0.2%), temporary -1,022
  (-0.9%), leaked -345.** Net negative -- the session's 22 commits added no hot-path
  allocation. The leaked drop is the physics debug-drawer leak the headless kernel test
  fixed (8a1a9822).
- **Content delta (#1684 after -> 876baccd): +87,844 allocations, +49,703 temporary** --
  the ocean wave/mirror rendering work (#1706, landed 12-22, *after* the 12-21 capture),
  kerbal v1's crew pool (`mintCrewPool` boot +60%), baked albedo/skins (#1774), matte
  paint. The temporary rise is driver-side: the top temporary stacks are libgallium in
  both captures (75,410 vs 66,153 on the main driver stack); our own symbols are flat
  (`PhysicsEngine` 75 vs 68 temporary, `Vehicle::` 700 vs 743).
- **Determinism:** two bare runs of the ascent rig (RUNS-filtered) are line-for-line
  identical (0-line diff) at bb377e8b -- the rig exercises staging, culling and SoI
  transitions, broader coverage than the rcs_box_pair bed (flight/1685-b). The cull-order
  differences vs the 12-21 capture are content drift (atmosphere column shifted 2 m),
  not nondeterminism.

Artifacts: `tmp/1685/perf-post/{ascend,ab_ascend}.zst` + the 12-21 `tmp/night21/ht/after.zst`.

## Reproducing

```bash
# the ascent rig (both flight legs); ~2 min under heaptrack
mkdir -p tmp/heaptrack/data
SDL_VIDEODRIVER=offscreen DISPLAY= heaptrack -o tmp/heaptrack/ascend ./osp \
  --startship mars_explorer_mk1,res/ships/mars_explorer_mk1.json,Kerbin,pad \
  --ascent 150e3 --time-accel 10 --timeout 900 --sim-steps 42000 \
  --data-dir tmp/heaptrack/data

# the 09-28 rig, for a number comparable with the tables above
SDL_VIDEODRIVER=offscreen DISPLAY= heaptrack -o tmp/heaptrack/rig0928 ./osp \
  --timeout 30 --startship racer,res/ships/racer.json,Kerbin,rot-orbit \
  --time-accel 10 --data-dir tmp/heaptrack/data \
  --sim-press 500,500,R --sim-press 1500,3000,T
```

Then, per capture: `heaptrack_print -f <prefix>.zst -a -n 25 -m 1` for the allocator
table (`-a` is on/off — the count goes to `-n`), `-T` for temporaries, and
`-F <file> --flamegraph-cost-type allocations` for stacks to attribute onto our own
symbols. `nm -C --defined-only build/.../osp` gives the symbol set to filter by; the
release build carries no debug info, so inlined frames are invisible and one-symbol
attribution is a floor, not a ceiling.

Artifacts from the 2026-12-21 pass: `tmp/night21/ht/{ascend,after,rig0928,rig0928after}.zst`
plus their `_stdout.log` and `*_stacks.txt`.

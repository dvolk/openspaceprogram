# Audio: one device, three voices, and silence everywhere

Reference for agents getting oriented in the audio module. Like
docs/terrain.md and docs/science.md, this is a map of what the code does TODAY,
not a spec: dated decisions live here with their reasons, and a law that changes
must change its sentence here in the same commit.

Companion docs: docs/save.md does not touch audio (volumes ride settings.json,
not the save); settings.h owns the `sfx_volume`/`music_volume` keys. Two issues
are open against this module and named below: #439 (the malloc storm) and
#1756 (the playback path has no committed test).

## 1 · Where everything lives

| Piece | Where | Notes |
|---|---|---|
| The module | `src/audio.h`, `src/audio.cpp` | `Audio`: init/shutdown, `playOnce`, `setLoop`, `setMusic`/`stopMusic`, volumes, `update`. |
| The driver | `src/main.cpp` | Music starts at boot (:1090); the engine-hum hook runs per frame in the main loop (:2172-2207). |
| The one-shot | `src/game.cpp` | The decoupler slam on every successful decoupler extract (:2645). |
| The volumes | `src/game.cpp` (apply at boot), `src/gameui.cpp` (Settings sliders, live) | settings.json keys, defaults 1.0 / 0.5. |
| The assets | `res/audio/` | SFX in git; the music OGG is local-only (.gitignore `res/audio/*.ogg`). |
| Unit test | `tests/test_audio.cpp` | Pins `listenerRelative` only (50 checks) — "without a mixer". |
| e2e | none | Zero cases reference audio; #1756 owns the gap. |

## 2 · The contract: everything degrades to silence

No device, no mixer, or no asset means that sound NEVER happens — never a
crash, never a retry storm:

- `init()` false -> the game runs silent forever (one boot line names the reason).
- A failed load is REMEMBERED: `loadAudio` caches a nullptr entry, so a missing
  asset prints `audio: cannot load` exactly once and stays quiet — the engine
  loop queries per frame, and a retry must not re-print (ba2f7dad).
  `shutdown()` skips the remembered failures (a nullptr entry is not audio).
- The cache keys on the RESOLVED path (`resdir::path`), so "res/x" and "./res/x"
  cannot double-load.
- Full level, no positional audio — "no air in space". `listenerRelative` (the
  one positional helper, the mixer's listener frame) is pure and test-pinned but
  has no caller today; `stopMusic()` likewise (the music plays from title to
  shutdown). Both are levers nobody pulls — #1763, not load-bearing.
- The device buffer hint is 8192 frames: the ALSA backend is not forgiving of a
  briefly delayed callback (the "crack" when the engine track starts mixing).
- No stderr-mute in the audio path: a box with no sound card runs a PulseAudio
  null sink instead (cd5c4ba4), so the ALSA spew harness/01-smoke's
  `FORBID error:` never happens, and the last POSIX syscall left the module.

## 3 · The three voices

### One-shots

`playOnce(path, balance)`: predecoded, capped at `MAX_ONESHOTS` 8 (the ninth is
dropped, not queued), reaped in `update()` when its track stops playing.
`balance` trims a hot one-shot relative to the SFX master. The game's only
one-shot is the decoupler slam at balance 0.4 — "a transient reads louder than
a steady loop", so it sits with the engine hum (game.cpp:2645). The asset keeps
its own name (`qubodup-crash.wav`); what it plays is a staging slam.

### The engine loop

`setLoop(path, active, gain)`, called every frame from the main loop, pilot
scenes only:

- **Firing is the engine armed THIS tick** (`armedThrust > 0`), NOT
  `producedThrust()` — the potential at the current throttle, which would hum
  at the default 100% with the thrust key never touched. Gain is the throttle.
- **The stop fade is 150 ms and armed exactly once per ignition cycle**:
  `loopStopping_` gates the arm on `MIX_TrackPlaying(loop_)`. Before 7de52045
  the two halves conspired — `update()` clearing `loopStopping_` let the next
  frame's coast re-arm the fade on an already-silent track, forever (272
  STOP/fade-done pairs in ~4 s of coasting).
- **Re-ignition during a stop-fade** discards the track and starts fresh —
  the fade is cancelled cleanly rather than fought.
- **The track stays warm**: after a fade lands, `update()` clears
  `loopStopping_` and KEEPS the track. A freshly created track grows its mix
  buffers (`SDL_realloc`) on its first real-time callback — the "crack on a
  tap" — so `primeTrack` warms new tracks with a brief play/stop on the MAIN
  thread before they join the mixer.
- **`loops = -1` is explicit**: `MIX_PlayTrack` with no options resets the loop
  count, and the engine would cut out after one 6 s pass (8e8eebf8's third
  cause). A fresh track must also start at its gain set in the same call — a
  fade-in reads as a click.
- **The asset is rate-matched, picked once** via `deviceRate()`: 48 kHz
  original (`rocket_engine.001.wav`) or the pre-converted 44.1 kHz copy
  (`rocket_engine_44k.wav`). Pulse/PipeWire negotiates a 48 kHz device, ALSA
  takes the hardware's 44.1 kHz, and a rate-mismatched loop is resampled every
  period INSIDE the real-time audio callback.
- **A failed swap leaves no dangling track**: the old track is retired AND
  `loop_`/`loopPath_` cleared before the new file loads or the new track is
  created — a use-after-free on the next `MIX_TrackPlaying` is what ba2f7dad
  closed (a throwaway bed on SDL's dummy driver segfaults on the old code).

### The music

`setMusic(path)` STREAMS (`predecode` false), loops, and fades in over 500 ms;
a path swap re-arms the track (`musicPath_` keeps the "already playing" guard
honest). `stopMusic()` exists; nothing calls it.

The predecode split is measured, not vibes: SFX are tiny WAVs (already PCM),
predecode is free, and SDL3_mixer serves in-memory audio in fixed 256-byte
chunks that measure free (~580 of them per second from the hum). Predecoding
the music is NOT: `ville_seppanen-1_g.ogg` is 600 s of 44.1 kHz stereo F32,
~212 MB, and it rides the SAME RAW-chunk path — more allocation and more RAM,
not less (7de52045's numbers, found investigating #439). #439 stays open: the
storm it measured is the hum's chunks, and the fix ideas are priced above.

## 4 · Volumes and settings

`sfxVol_` and `musicVol_` clamp to [0,1] on the way in. `setSfxVolume` re-gains
a playing loop (`loopGain_ * sfxVol_` — the throttle survives the master);
`setMusicVolume` re-gains the music track. The Settings window drives them live
and "Save" persists them; settings.json keys `sfx_volume`/`music_volume`,
defaults 1.0 / 0.5 (settings.h), applied at boot through `Game::load_settings()`
(-> `apply_settings_game`) — a no-op while audio is disabled.

## 5 · The real-time thread's discipline

Every mixer call happens on the MAIN thread; the audio callback only reads
buffers. The two traps that taught this are both in 8e8eebf8: a cold track's
first `SDL_realloc` (-> `primeTrack`) and a rate mismatch resampling per period
(-> the rate-matched asset). The 8192-frame hint is the third: slack for a
briefly delayed callback, which is also what keeps streaming music from
underrunning ("choppy at moments") inside the generous buffer.

`update()` per frame does two jobs: reap finished one-shots (destroy the track;
the cap frees its seat) and clear `loopStopping_` when the fade lands (keep the
track warm).

## 6 · Re-derive, do not quote

- **Unit**: `tests/test_audio.cpp` — 50 checks on `listenerRelative` only (the
  convention is backend-independent, like test_drag/test_orbit). The playback
  path has NO unit bed and NO e2e case: #1756 owns that gap.
- **Log**: the `[aud]` rows are the oracle — `--audio-log` (or `AUDIO_DEBUG=1`,
  ORed in at init): init names the driver, negotiated rate, format and mixer
  gain; then load / playOnce / setLoop / STOP / reap rows. `--audio-log` must
  be set BEFORE init, where the trace prints.
- **Assets**: SFX are in git; the music is local-only — a fresh clone is silent
  for the music arm by design (`.gitignore`).
- **History**: `git log --oneline -- src/audio.cpp src/audio.h` is the
  dated-decisions quarry; #439's comments carry the heaptrack numbers.

## 7 · Dated decisions

Harvested from the real history; SHAs are commit abbreviations, dates are
author dates. Revocable on purpose — disagree with the reason, not with the file.

- `33536aaa` 2026-09-21 — the SDL_mixer foundation + ambient music: one device,
  full level, and everything degrades to silence.
- `61e05168` 2026-09-21 — the engine hum + decoupler pop: armed only while
  actually thrusting, gain tracks the throttle, the stop fade arms once.
- `8e8eebf8` 2026-09-21 — kill the engine crack, three causes in one afternoon:
  rate mismatch (Pulse 48k vs ALSA 44.1k), cold tracks (the first realloc on
  the audio thread), and the latent loops bug (PlayTrack with no options
  resets the loop count). Buffer hint 4096 -> 8192; the AUDIO_DEBUG boot line
  names the driver and rate, which is how the rate split was spotted.
- `cd5c4ba4` 2026-09-21 — drop the stderr-mute (a dup2 window that swallowed
  real errors too): the dev/CI box runs a PulseAudio null sink instead, and the
  last POSIX syscall leaves the audio path.
- `36155cc6` 2026-09-22 — predecode becomes a per-family parameter: SFX
  predecode (tiny WAVs, free), music STREAMS (a full decode was ~200 MB of RAM
  and ~1 s of CPU that dominated startup). The title says "for music"; what
  landed is the reverse — search the body, not the subject.
- `8b2d6d44` 2026-10-12 — `--audio-log`: every audio event traced as an `[aud]`
  row, the module's text face.
- `7de52045` 2026-10-26 — the stop-fade stopped re-arming on its own silent
  track (272 pairs in ~4 s of coasting). Found while measuring #439: the music
  predecode is ~212 MB, not "a few MB", and the hum's ~580 256-byte chunks/s
  measure free — so #439's storm is the hum, and predecoding music would be
  worse, not better.
- `ba2f7dad` 2026-12-23 — area 16's review pass: a failed loop swap left
  `loop_` pointing at freed memory (a use-after-free on the next
  `MIX_TrackPlaying`), and a missing asset re-printed its load line every
  query. Both closed: clear before you swap, remember the failure.

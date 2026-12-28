---
name: Textura Engines
description: Physical sound engines of Textura (engines/). Use when creating or editing tx_eng_* engines or tx_core_* physics cores, fixing txtest failures, checking the CPU budget or render baselines, or wiring a finished engine into the FM-1 app.
---

# Working with Textura's physical engines

An engine is a physical model rendered from the keys as a cloud of events: integers only, all state in one struct, exact digital zero when idle. The rules below are enforced by `bench/txtest.c` (which CI runs). Read `AGENTS.md` (the operating manual) and `CLAUDE.md` first; where this skill and the code disagree, the code wins.

## Architecture in 30 seconds

- `engines/tx_engine.h` — the API: a `tx_engine_t` descriptor plus five callbacks (`init`, `key`, `param`, `render`, `stats`). The registry is `engines/tx_engines.c`.
- `tx_eng_<name>.c` (36 of them) — the engines; each file is one physical mechanism played from the FM-1's 27 keys (notes 53..79).
- `tx_core_*.h/.c` (~38 of them) — reusable physics blocks: event organization (`cloud`, `cluster`, `grains`, `gen`, `place`, `life`, `lin`), sound sources (`bubble`, `modal`, `noise`, `pulse`, `insect`, `bird`, `thunder`, `wind`, ...), bus stages (`comp`, `mix`, `limit`, `ms`, `ring`, `gov`, `chamber`).
- A classic engine's pipeline:
  keys -> `tx_cloud` (a burst on press, a Poisson stream while held, power-law sizes) -> the hero pool (the `PARTICLES` limit, steals the quietest) -> the engine's own voices -> `tx_vary` (no two presses alike) -> `tx_trim` (the engine's Q12 gain, LUFS-calibrated) -> the DC blocker -> the mono Q23 mix.
- Two archetypes: the **event engine** (drip, spring, rainwater: keys -> events -> hero voices) and the **scene engine** (storm: hosts other engines through the public API plus its own state machines). `source` is the meta-engine with 35 presets that the FM-1 app mostly plays; a classic engine is not styled after it.

## Hard rules (breaking one fails the build or CI)

1. **Integers only in `engines/`.** No `float`/`double` types or floating-point literals in code (txtest greps the sources; comments and strings are stripped first). No 64-bit `/` or `%` (no libgcc on the chip). 64-bit multiply: event/control rate only; per-sample loops use 32-bit products (a register-corruption fault is documented on this chip with a 64-bit multiply next to a 16-bit load). `make tx-libcalls` assembles each engine file for armv7m and fails on forbidden libcalls.
2. **No mutable globals.** All state in the instance struct (the caller's arena, at most `TX_STATE_MAX` = 16384 bytes). Two instances interleaved block by block must render bit-identical to each alone (the txtest "instance" check). const tables are shared.
3. **Idle = exact digital zero.** A fresh instance outputs exact zero for 2 s with `quiet == 1`; after a tap the engine must reach `quiet` and stay exact zero for a second; a tap under every own parameter at 0/64/90/127 (two seeds) must go quiet within 20 s. The fixes are patterned everywhere: decay steps get `+1` toward zero, filters reset their state when their envelope is zero, and states that would round-crawl are explicitly zeroed.
4. **Heroes <= 32** (`TX_POOL_MAX`, `particles_max <= 32`), checked in the state check and at compile time.
5. **Determinism + baselines.** Same seed = bit-identical renders. The standard scenes (`idle tap hold chord cap max`) are sha256'd against `bench/baselines/renders.sha256`. PRNG state lives in the instance only; no `time()`, no libc `rand()`.
6. **The CPU pool.** 256 frames at 44.1 kHz = 5805 us per block; the whole interrupt on the FM-1 stays under the 4500 us gate (target 4200). The sources share one pool (~1700 us planned on the host, ~2500 us on the device); the governor hands it out by cost. A lane alone must stay inside the planned pool over 8 blocks and below half of it (~870 us) in a single block (a spike passes the governor).

## Creating a new engine (the project's own procedure, AGENTS.md section 4)

1. **Physics first**: a private research note `.private/research/notes/<name>.md` with the model and the numbers measured from reference recordings (recordings never committed — numbers only; public files name the physics, not the notes).
2. **A core, if needed**: a genuinely new physical mechanism goes into `engines/tx_core_<name>.h/.c` (header comment: the physics, the integer layout, ops/sample, all state in the struct). If an existing core covers the mechanism, compose it — do not write a second one.
3. **The engine** `engines/tx_eng_<name>.c` following the skeleton (`references/anatomy.md`; clean examples: `tx_eng_drip.c`, `tx_eng_spring.c`, `tx_eng_test.c`).
4. **Register it** in `engines/tx_engines.c` (the `extern` plus the array entry). The engine lands on the device like every other: the FM-1's layout is Textura's own (2026-12-28), the PRCT runs to 0xF0000 and the app slot held ~37 % free (store.h, tools/fm1pkg_make.py). A sound is **host-only** only on the user's say-so (not because of the flash): then register it under `#ifndef TX_APP` (the device's link defines `TX_APP`, tools/fm1_bench.py --app; the host tools, the player and the web emulator do not) and mark its FAMILIES entry in `audition/app.js` with the third element -1 (`["name", "#engine", -1]` = HOST ONLY) — see "The web emulator" below.
5. **`make tx-test`** — `check_engine` runs the new engine automatically. Its baseline line fails with "no baseline: make tx-baseline"; that is expected until the sound is approved.
6. **Listen**: `make tx-render ENGINE=<name>` (WAVs in `build/wav/<name>-<scene>.wav`) and `make tx-player` (the browser player in `build/audition/`, served with `python3 -m http.server`; the engine appears in the selector automatically, sliders come from PARAMS). A host-only engine is heard "on the device" in the web emulator too: `make fw-web` (below). The user plays it and decides keep / tune / drop.
7. **After the sound is approved**: `make tx-baseline` records its standard-scene hashes.
8. **CPU**: `make tx-bench` (worst case) and `make tx-budget`; `SCENE_MAX` must really be the worst case (all keys held, max density, the costliest settings).
9. **Commit** one piece per commit; the message says what changed and what was tested (and what was not); run `tools/guard.sh` first. Never push `.private/`.
10. **The FM-1 app stage** (once the engine is approved): the SOUND-page cards in `firmware/src/sound_cards.h` (at most 8 cards, names at most 8 chars), the family in `firmware/src/landscapes.h`, the presets, and a section in `docs/MANUAL.md` with a screenshot of its SOUND page (`docs/manual/img/eng-<name>.png`). Details in `references/checks.md`. A host-only engine does not take this stage (no cards, no device family, no presets): its "device" presence is the web emulator ("The web emulator" above).

## Editing an existing engine

- **Do not move the sound of a path you did not change.** A changed render breaks its baseline line in CI. If the sound change is deliberate: the user approves it by listening (numbers alone never justify "better", AGENTS.md section 5), then `make tx-baseline`. If it is not deliberate: something moved — the classic cause is a new path drawing from a shared PRNG; new sound paths get their own `tx_rng_t` (seeded `seed ^ 0x...`).
- Re-run `make tx-test`, then `make tx-bench` / `make tx-budget` if the cost moved, then `make tx-render ENGINE=<name>` and listen.
- The quiet sweep catches resonators that round-stall: every component that can hold energy needs an explicit path to exact zero (see the storm's INSIDE poles, `references/patterns.md`).
- A parameter's help line and `SCENE_MAX` may need updating with the change.
- The commit message says what was tested and what was not.

## The web emulator (the firmware in a browser)

The web emulator is the firmware itself (firmware/src/textura.c + the engines) compiled to WebAssembly with Emscripten (`make fw-web` -> `build/web/`), shown as the real device: the 240x240 screen, the 27 keys, the buttons, the encoders (web/app.js is only the panel around it). It is built **without** `TX_APP`, so its registry holds every engine - including "test", which the device's link keeps out - and its `LS[]` table (`firmware/src/landscapes.h`, generated from `audition/app.js`'s FAMILIES) keeps every sound. A FAMILIES entry's third element -1 (HOST ONLY) would keep a sound out of the device's `#ifdef TX_APP` table and out of the device's registry (engines/tx_engines.c under `#ifndef TX_APP`), so it is reachable in the emulator's own UI exactly like a device sound (its landscape's sound browser, the dice, scenes) while the device's build keeps no trace of it. As of 2026-12-28 no sound is host-only (the FM static and the fluorescent lamp moved onto the device with the exclusive flash layout), so the two tables are alike; if a sound ever takes the -1 marker again, `make fm1-app` after the wiring must give the same `textura-app.fwsc` sha256 as before the change (the device image must not carry its `LS[]` row - the first wiring failed exactly that, fluor, 2026-12-28: `tools/fm1_bench.py --app` passed `-DTX_APP` to `engines/*.c` but not to the app's TU (`firmware/src/textura.c`), and the image's hash showed it).

So **after adding or changing an engine the user should hear "on the device", rebuild the emulator** (`make fw-web`): the engine's code and its FAMILIES entry (audition/app.js) are the whole wiring, and the WASM build links every engine. The server on port 8001 serves `build/web/` statically from disk per request: **no restart after a rebuild, just reload the page** (press **Start sound** again; the emulator page is http://localhost:8001). The host sim (`make fw-host` / `fw-test`) is the device's app, so it is built **with** `TX_APP` (Makefile CFLAGS_FW): a host sim that behaved like the emulator would roll host-only sounds in its dice and drift from the device's deterministic host scripts (tests/scripts/dice.txt).

In the emulator the engine is played as the device plays it: pick its landscape (ALGORITHM), its sound (the sound browser, SEQ), start it (HOW MANY / HOW ACTIVE keys), and in **PLAY** mode the keys play its lane pitched. `make fw-web-check` (headless Chromium at desktop and phone width) is the CI check for the panel itself.

## Commands

| Command | What it does |
| --- | --- |
| `make tx-test` | txbintest (the mix's HEADPHONES checks) + txtest: the no-float source check, every per-engine check, variation, chamber, layers, fx, comp, M/S, gen, governor, switches |
| `make tx-render ENGINE=<name>` | renders the engine's standard scenes to `build/wav/<name>-<scene>.wav` (no ENGINE: all engines) |
| `make tx-player` | builds the browser player into `build/audition/` |
| `make tx-bench` | CPU cost of each engine's worst-case scene |
| `make tx-budget` | the whole interrupt's CPU budget report (`build/bench/budget.txt`) |
| `make tx-baseline` | rewrites `bench/baselines/renders.sha256` with the current renders |
| `make tx-libcalls` | ARM assembly scan of engines/ for forbidden libcalls |
| `make tx-calib` | builds Frodhes' pinned calibration target (host times scale to the FM-1 with +-30 %) |
| `make fw-web` | the web emulator (the firmware in a browser) into `build/web/`; served on port 8001 — rebuild it after any engine change the user should hear "on the device" |
| `make fw-web-check` | the emulator panel in headless Chromium (desktop and phone width) |
| `make fw-landscapes` | rewrites `firmware/src/landscapes.h` from `audition/app.js` (FAMILIES: a sound's third element -1 = HOST ONLY, in the host/emulator table only); `make fw-test` keeps it in agreement |

## References (read when needed)

- `references/anatomy.md` — the engine-file skeleton, field by field, with code excerpts.
- `references/cores.md` — the catalog of physics cores: what each does, its API, its cost, when to take it.
- `references/patterns.md` — two full worked examples: `drip` (the event engine) and `storm` (the scene engine that hosts other engines), plus `wind` (the continuous-texture engine).
- `references/fm1-places.md` — Q formats, SRAM/RAM placement macros (`TX_AUDIO_CODE`, `TX_RAM`, `TX_C1`), PRNG discipline, events on their own sample.
- `references/checks.md` — every txtest check explained, typical failures and their fixes, the CPU budget rules, the FM-1 wiring stage.

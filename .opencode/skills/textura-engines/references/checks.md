# The checks, the baselines, the CPU budget, the FM-1 stage

## What `make tx-test` runs

First `bench/txbintest` (the mix's HEADPHONES/binaural mode checks, host-only, computed in double — a bench tool, not an engine), then `bench/txtest`, which in order does:

1. **The no-float source check** over `engines/` (`check_sources`): `float`/`double` type tokens and floating-point literals in code, comments and strings stripped first.
2. **The per-engine checks** (`check_engine`, every engine in the registry):
   - **state** — `state_bytes <= TX_STATE_MAX` (16384), `1 <= particles_def <= particles_max <= 32`.
   - **idle** — a fresh instance, no events, 2 s (345 blocks): exact digital zero and `quiet == 1`.
   - **tail** — a tap (note 60, vel 127 at block 0, released after 150 ms): the engine must report `quiet` within 30 s, and one more second (172 blocks) after the quiet moment the output must be exact zeros.
   - **quiet sweep** — every own parameter at 0/64/90/127 (the others at default), two seeds (vel 100 at seed 3, vel 127 at seed 7), a tap each time: quiet within 20 s in every corner. This is the check that catches states that never reach exact zero in non-default corners — a resonator frozen by rounding is the classic failure.
   - **overflow** — the max scene (`SCENE_MAX`) at seeds 1..8: peak < 1<<27 (= +12 dBFS raw). The output limiter is a safety net, not the design; samples over full scale are reported as information.
   - **cap** — particles <= limit at every block of the max scene.
   - **level** — the chord scene at the default level: raw peak <= +12 dBFS, after the output limiter < full scale.
   - **limiter** (informational) — how often and how deep the output limiter acts at the defaults over tap/hold/chord; it should rarely act.
   - **cap scene** — PARTICLES moved 32 -> 4 -> 1 -> 32 -> 8 while the cloud is full: the count must follow at every block (stealing and declicks working).
   - **instance** — two instances, max and chord interleaved block by block, must hash exactly as each rendered alone. Fails on any shared mutable state.
   - **determinism + baseline** — each standard scene rendered twice must match bit for bit, and its sha256 must equal the entry `<sha256>  <engine>-<scene>` in `bench/baselines/renders.sha256`. A new engine has no baseline: the check fails with "(no baseline: make tx-baseline)" until one is recorded.
3. **The rest**: `check_hosts` (the hosted-engine checks, e.g. storm's rain fitting its arena), `check_variation` per engine (no two presses alike: the press levels and tilts must actually spread over their strata, measured on the renders), the CHAMBER checks, the four-layer mix checks (`check_layers`, true peak, baselines), the fx suite (grain delay, mfilter, drive, reverb coherence), `check_noise_core`, `check_comp`, `check_ms`, `check_truepeak`, and (skipped in `--update` mode) `check_gen`, `check_gen_drift`, `check_gov`, `check_switch`, `check_keyrange`, `check_rockfall_dist`, `check_grid`.

`txtest --update` rewrites the baseline file; `txtest --src DIR` runs only the no-float check on DIR; `txtest --grid` the block-grid check alone.

## Typical failures and their fixes

- **idle or tail not zero** — a component holds energy: check every filter state, envelope, declick, delay line, DC-blocker states. The fix is always an explicit path to exact zero (zero the states when the driving signal is gone).
- **quiet sweep fails at one corner** — a resonator's rounding floor at that setting: add the `+1`-toward-zero decay step, or an explicit zero condition when the step is under the rounding floor (the storm's INSIDE poles).
- **overflow** — the max-scene corner is too hot: lower OUT_TRIM (and record the new measured loudness in its comment), lower the voice amplitudes, or use `tx_headroom` for the loud corner.
- **cap** — the engine starts more heroes than the limit allows: `tx_pool_take` is the only entry; anything that bypasses the pool breaks the cap.
- **instance** — find the global or file-static you wrote.
- **baseline mismatch on an engine you did not change** — you moved a path's draws. The classic cause: a new sound path drawing from a shared PRNG. Give the new path its own `tx_rng_t`.
- **baseline mismatch on an engine you did change** — deliberate: the user approves the sound by listening, then `make tx-baseline`. Never commit a baseline update the user has not heard.
- **no-float** — you wrote a float literal or type in code; rewrite it in the Q domain.
- **libcalls** — a 64-bit divide/modulo or a float conversion slipped in; rewrite it (reciprocals, `tx_exp2`/`tx_neglog2_q12`, fixed-point tricks like storm's soft knee).

## The standard scenes (`bench/scenes/*.txt`, txrender script language)

Times in ms, one event per line, applied at the start of the 256-frame block containing the time (5.8 ms resolution, as the device's block-rate event ring):

- `idle.txt` — nothing played: the output must be exact digital zero (2 s).
- `tap.txt` — one key at velocity 100 (C4), released after 150 ms: a burst, then the tail rings out.
- `hold.txt` — one key held 3 s (continuous emission at the engine's defaults), then released.
- `chord.txt` — four keys across the FM-1's range (F3 vel 90, C4 vel 110, G4 vel 80, C5 vel 127) held 2 s at mixed velocities.
- `cap.txt` — the PARTICLES limit moved while the cloud is full (32 -> 4 -> 1 -> 32 -> 8).
- `max` — not a file: the engine's own `SCENE_MAX` string (the worst case).

Other script lines: `param NAME V`, `particles V`, `level V`, `chamber NAME V`, `end`, `seed N`, `engine NAME`.

## The CPU budget

- 256 frames at 44.1 kHz = 5805 us per block. The whole interrupt on the FM-1 must stay under the **4500 us gate** (Frodhes' rule, measured; target **4200**, USB at 48 kHz): the platform takes ~784 us (entry/output passes, the USB tap and its 48 kHz resampler, the timer tick that preempts the render ~58 times a block), the effects their reserve (880 us: the reverb, the grain delay under its dynamic cap), and the sources share the rest as **one pool**: ~**1700 us planned on the host**, ~**2500 us on the device** (what the measured interrupt leaves).
- The governor (`tx_core_gov.h`) hands the pool out by cost; there is no per-engine cap. The sanity limits (AGENTS.md): **a lane alone, at any setting, stays inside the planned pool over 8 blocks, and no single block of a lane goes over half of it (~870 us)**, since a spike passes the governor.
- Host times are estimates until measured on the FM-1: `make tx-budget` scales them with Frodhes' pinned calibration (`make tx-calib`, Frodhes at e68d1a7, FM1_WORST_US = 3620 us measured on the FM-1; +-30 % uncertainty, so the "planned" pool divides by 1.3) and reports every source preset's cost curve — worst block, the worst 8-block mean (what the governor sees, ~46 ms), and the mean — over ACTIVITY 0..127, PARTICLES 2/6/16, PROXIMITY, and every timbre knob at its extremes. Code from flash (cache misses) is not modelled; the 300 us margin is kept for it.
- When adding or editing an engine: run `make tx-bench` (worst case) and `make tx-budget`; keep the lane's worst block under half the pool and its 8-block mean under the pool. On the device, the governor later learns the real costs (CC query for the longest block, Frodhes' `hil_cpu.py` pattern).

## After the engine is approved: the FM-1 app stage

The app plays sounds, not engines: one engine can make several sounds, each with its own setting (a campfire and a bonfire are the same fire engine at a different size). 113 sounds in 11 families; each family is also a landscape.

1. **`firmware/src/sound_cards.h`** — the sound's SOUND-page cards (at most 8, two screens; a card's label at most 8 characters). A card turns either the source's own parameter (CK_SRC, by name), a parameter of the engine the source hosts for this sound (CK_HOST, the name prefixed "\001"), or a turned-around one (CK_INV, prefixed "\002": DIST far = PROXIMITY near). HOW MANY and HOW ACTIVE stay on the keys (COUNT and ACTIVITY), so no card takes them. A classic engine listed here gets its cards from its own parameters, less the ones its activity map moves; a sound not listed gets the general cards.
2. **`firmware/src/landscapes.h`** — the sound's family (the eleven landscapes' sounds).
3. **Presets / scenes** (`firmware/src/presets.c`, `firmware/src/scenes.c`) — the sound's place in the preset bank and its default setting.
4. **`docs/MANUAL.md`** — the sound's section: what it does and its cards' table, plus a screenshot of its SOUND page (`docs/manual/img/eng-<name>.png`).
5. **Keep the lanes equal** — the firmware's lanes (`firmware/src/lanes.c`) and the player's lanes (`audition/tx_web.c`) share `tx_core_ring.h` (a switched-out engine rings out instead of being cut); `tests/lanes_test.c` (and `make`'s `lanes_test_par` with TSan) holds them equal. A new engine needs no work here: the ring renders whatever engine it holds.

## Commit discipline (AGENTS.md, section 1 and 6)

- Every change is tested before it counts as done; the commit message says what was tested and what was not. No Claude-Session line.
- One commit per piece.
- `tools/guard.sh` before every commit (CI runs it too): rejects private files, audio, papers, binaries and sdk / vendor / third_party folders.
- `.private/` is never added; check `git status --short --ignored` before a commit.
- Only our own work goes into git history; no third-party trees, SDKs, binaries or vendor folders, ever.
- Push code as soon as a piece is reviewed and its checks pass.

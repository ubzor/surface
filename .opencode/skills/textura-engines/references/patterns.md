# Worked patterns: drip, storm, wind

Three engines that together cover the archetypes. Read the source files themselves — these notes say what to look for and why.

## `tx_eng_drip.c` — the canonical event engine

Water drops into a pool: each drop is a weak impact click plus the "plink" of the air bubble it traps. Pipeline: keys -> cloud -> hero bubbles -> plus clicks, splash, a cave tail and a dribble of far grains.

**The header comment is a specification.** Every line is a mechanism that exists in the code with its numbers: the key sets the bubble radius at C4 (a semitone higher = 2^(1/12) smaller, f0 = 3.28 m/s / a); the impact's length ~ 0.3 D / U and level ~ U^2; the bubble after the crater collapses (25 ms at 1.4 m/s, t ~ U^-1.75, probability ~0.9 in the regular-entrainment range); the splash band 3..10 kHz ~ U^2. Comments show the iterative, reference-driven development: "the references: 5..12 kHz within 10 dB of the plink; **ours had none, 20..30 dB down**" — the splash was added because the renders lacked it.

**Constants are measured physics.** `U_REF_Q8 330` = 1.29 m/s (a 4 mm drop from 86 mm) is the reference level; `AMP_L2 (28 << 16)` = the reference bubble at -12 dBFS; `SPLASH_L2` "(set against the references' 5-12 kHz)". `OUT_TRIM 6720` (+6.3 dB) is calibrated: "max momentary (one velocity-100 press): -37.6 LUFS at LEVEL 100 -> target -20 LUFS (LOUDNESS.md ...)", and the VARY block trimmed it back -2 dB "the mean of 8 presses back on its loudness".

**The state struct carries its own PRNGs.** `sp_rng` (the splash's noise) and `dr_rng` (the dribble's draws) are separate from the cloud's rng, seeded `seed ^ 0x...`, with the comment "its own: the drops' draws stay as they were" — a new sound path must not shift the existing paths' renders (their baselines). This is the rule to follow when adding a path to an existing engine.

**`set_param()` converts 0..127 to physical units in the log2 domain.** SIZE: `size_l2 = log2(0.25 mm) + v * log2(24) / 127` (0.25..6 mm). HEIGHT: the impact speed U = V_T sqrt(1 - exp(-2 g h / V_T^2)) with V_T = 8.83 m/s (a 4 mm drop's terminal velocity), computed with an integer `isqrt32` (control rate). CAVE: each FDN line's decay from the room's T60 ("a line of L samples (22.05 kHz) loses 60 dB x L / (T60 fs)"), and `cv_hold = 2 T60` — after 2 T60 of silent input the lines are cleared to zero (exact zero).

**`drop()` — one event, event rate (64-bit multiplies allowed).** Everything in the log domain: `lu = log2(U / U_ref)`; the click `CLICK_L2 + 2*lu` (the level ~ U^2 is "2*lu" because it is a square), duration `13547/u` (~0.3 D/U); the bubble's radius `SIZE - (note - 60) * 5461` (a semitone in log2 Q16: 65536/12 = 5461) **minus `tx_vary_tone() / 4`** — the press's character feeds the physics: a brighter press makes smaller bubbles; plus the SCATTER jitter. Amplitude ~ a^1.5: `rel = (a_l2 - size_l2); rel += rel / 2`, clamped +-3 octaves. The crater-collapse wait: 25 ms x (1.4/U)^1.75 +-25 %, computed in the log domain as `662300 + (7 * (log2(358) - log2(u))) / 4` (1.75 = 7/4). Near the surface the bubble rises (xi 0.05..0.15); deep (DEPTH) it holds its pitch at half the amplitude (-65536 log2 units). A fast drop may pinch off a second, bigger bubble (P = (U - 2 m/s) / 8, at most 0.4).

**`bubble()` — entry into the hero pool.** `env = 2^amp x level(Q15)`; below `TX_BUBBLE_FLOOR` (under 2 LSB of Q23) the event is `rejected++` and never starts; `tx_pool_take(env)` — a free slot, else steal the quietest if this one is louder (the steal gets a declick of the old hero's last sample); `tx_bubble_start(..., wait)` — the wait may span blocks (the bubble starts on its own sample).

**Three exact-zero devices in the per-sample code.**
1. `splash()`: white noise -> first difference -> two low-passes (~6 kHz each) -> envelope. The envelope decays `env -= (env >> sh) + 1` — **the +1 guarantees reaching exact zero** (a plain shift toward zero stalls at +-1). And when the envelope is zero the filter states are reset from rest: "a stale state under the envelope was a thump".
2. `cave()`: buf at half rate into a 4-line FDN (Hadamard/2), a wall low-pass (~5 kHz at 22 kHz) and an allpass per line. The allpass exists to kill a bug found by ear: "a fixed path through the lines no longer recurs as a flutter: 439 + 557 + 673 at 13.2 Hz did". Output upsampled by linear interpolation. Stops 2 T60 after the input fell silent, clearing every line to 0.
3. The quiet flag checks EVERY energy-holding component:
   ```c
   s->quiet = (uint8_t)(tx_cloud_idle(&s->cloud) && !s->pool.alive && !tx_pulses_active(&s->clicks)
                        && !s->dc.v && !s->hp.x1 && !s->hp.y1 && !s->sp_env && !s->sp_wait
                        && !s->cv_on && tx_gr_quiet(&s->gr));
   ```

**`dribble()` — excess events as grains, never a noise bed.** While a key is held, small far drops at the DRIBBLE rate (4..1500/s, log) in surges (a slow walk `dr_w`, an OU step `dr_w += draw - dr_w / 172` scaled by CLUMP). Each drop is a splash grain (log-uniform frequency 400 Hz .. 14 kHz) and, now and then, a plink grain (2.5..10 kHz) via `tx_grains_t`. Levels spread as u^3 (`u3 = (u*u >> 16) * u >> 16`: most faint, a few near and loud). A plink due after the block's end goes to the next block in the `pk_*` queue — "on its own sample, not piled on the last one".

**`SCENE_MAX` is honestly the worst case**: all 8 emitter slots held at the fastest rate, the biggest (longest) bubbles, the hardest drops, CLUMP and CAVE at 127, re-pressed, SIZE flipped to 0 mid-scene, then all released.

## `tx_eng_storm.c` — the scene engine (hosts other engines)

Rain + wind + thunder under one INTENSITY. Shows the second archetype: an engine that is a composition, not a set of voices.

**Hosting another engine through the public API.** The rain is literally `tx_eng_rainwater` or `tx_eng_rainsurf` running inside the storm:
```c
uint32_t arena[ARENA / 4u];            /* 5920 bytes for the rain engine's state */
const tx_engine_t *rain;
...
e->init(s->arena, s->seed);
e->param(s->arena, TX_PID_PARTICLES, RAIN_P);              /* RAIN_P = 8: the scene's CPU share */
e->param(s->arena, TX_PID_LEVEL, s->lv * 7u / 10u);        /* the rain -6 dB under the scene's level */
...
s->rain->key(s->arena, 60, 100, 1);    /* a virtual held C4 while the storm lasts */
s->rain->render(s->arena, buf, n);     /* the rain renders straight into the scene's buf */
```
The coupling is **by parameter name**, not id: `rain_set(s, "RATE", v)` through `tx_param_find(e, "RATE")`. Details that matter:
- `ARENA` is the max of the two rains (rainwater 4708, rainsurf 5920 with hail). A rain engine that does not fit is silently left out — so `tx_storm_misfits()` exists and txtest checks it ("a rain left out would be silent, not an error").
- The rain's RATE is updated at most once per block (`rtick`) and only when the value actually changed (`rsent`) — control-rate discipline for a hosted engine.
- `TX_PID_PARTICLES` is ignored (`if (id == TX_PID_PARTICLES) return;`) and `particles_max = 1`: the scene's "heroes" are the hosted engines' internal pools.
- After the hosted rain renders, the scene fades its contribution with a per-sample ramp (`dr = (rf - r0) / n`, applied with `tx_trim1` per sample).

**INTENSITY through a measured curve.** `st_place(u) = tx_lin_tab(TX_LIN_STORM, u << 8) >> 7` — the table in `tx_lin_storm.h` is generated by `tools/gen_lin.py` from the renders ("its loudness and sounding share, so each step sounds the same more"). One knob drives all three subsystems through the same point on the curve: rain 0.5..60 mm/h, wind 3..20 m/s, flashes 1..12/min.

**Power laws in the log domain.** The wind's level ~ u^3 is `tx_exp2(3 * (ul - log2(10) + gust) + (16 << 16))` — the cube by tripling the exponent, no division anywhere. Gusts are an AR(1) walk (~0.3 Hz, +-40 %): `s->gust += ((tx_rand_s15(r) * 3) >> 6) - (s->gust >> 7)`, clamped. 64-bit multiplies here are per block, which is allowed.

**Thunder rules (from the physics and from listening).** One flash at a time (`tx_flash_t`, ~7 KB state): "a thunder tail is never cut: a new flash waits for the one still rolling (a press then strikes at once only after ~4 s)" — a press while one rolls is parked in `pend`. "It never opens on a crack" — a storm pressed from calm builds first (~1 s), its first flash coming as the others do (otherwise a lane would open ~6 dB louder than it went on). The flash renders in **pieces of 128 samples** (`TB`): "rendered in pieces: the state fits its slot" — the 16 KB state budget does not hold a 256-sample scratch. The flash's gain is x5 then a soft knee from -6 dBFS implemented without a division: the rational map `x / (1 + x / 0.5 FS)` computed as `q = ((1 << 22) + x) >> 8; a = (1 << 22) + ((x << 6) / q) << 8`.

**The "natural end" (user session 5: "ends super sharp, not natural").** Released, the rain thins out over ~3-4 s: its output fade `rf -= (rf >> 7) + 1` (tau ~0.74 s; again +1 to exact zero; the drops are let go only at -54 dB: `if (s->rf < 64) s->rf = 0`); the wind dies away over ~4-5 s (`s->on` falls by `on >> 7 + 1`); a thunder tail is never cut. The squall (PASSING) is a stage machine with its own drawn length (60..600 s x/1.25) and stage times (+-0.04 of the length): a calm, then the gust front (the wind first, sudden, at 0.10..0.30 of the length), the heavy convective rain a minute behind it with the flashes, the peak, then the trailing rain thinning (AGE moves toward the stratiform, sent to the hosted rain every 43 blocks = 0.25 s, only when changed) and the wind easing; light rain and a breeze stay after it. Easing is an integer smoothstep `u^2 (3 - 2u)` in Q15.

**INSIDE — walls and windows, and another exact-zero device.** Two one-poles (16 kHz .. 300 Hz, log) plus a loss to -12 dB. After the loop, the states are explicitly zeroed when their steps would round to nothing:
```c
int32_t lim = 32768 / a + 1;
if (i1 > -lim && i1 < lim && i2 > -3 * lim && i2 < 3 * lim) i1 = i2 = 0;
```
("the last steps round to nothing: a step is 0 under 32768 / a, the second pole's twice that off").

**Fast path and quiet.** `if (!k && s->quiet) return;` — silent and nothing new: the block is not computed at all. The quiet expression covers every component: `cloud_idle && !(hp.x1 | hp.y1 | on | wind.gain | fl.active | rf | pend | i1 | i2)` — "(the rain: silent once faded)".

## `tx_eng_wind.c` — the continuous-texture engine

Turbulent air outdoors. The difference from the event archetypes: there is no hero pool of voices — the engine itself is a handful of paths (rush, rustle, buffet, skitter, whooshes, edge) all driven by the wind speed u(t), and the cloud's role is reduced to the key's envelope and press gusts. `particles_max = TX_WIND_NW` (the 4 whoosh voices), `particles_def = 3`.

- The KIND parameter picks one of 10 places (a `tx_wkind_t` table: gust character, the rush's gain/corner/width, the rustle's flap rate and decay, the whooshes' Q and sweep, the edge tone's rate, an optional low-pass for the canopy, a drift threshold for lifted snow/sand). The table entries are "set against the references" (the comments record the references' measured modulation spans).
- The WIND knob is 28 (v/127)^1.5 m/s — computed with `tx_neglog2_q12` + `tx_exp2` (the 3/2 power in the log domain).
- The quiet flag includes the DC-blocker states: `!s->held && tx_wind_quiet(&s->w) && !(s->hp.x1 | s->hp.y1)`.
- The render adds an optional per-kind canopy low-pass after the trim — one pole, `y += ((x - y) >> 8) * c`.

Takeaway: "engine" does not always mean "cloud of hero voices". When the physics is a continuous field (wind, the storm's wind bed), a small number of always-on paths with their own envelopes is the right shape; the cloud still supplies the key semantics (held = blowing, press = a gust) via its envelope.

## Checklist distilled from all three

- Every number in the file has a comment saying where it comes from (the physics law, "ours", or "set against the references").
- The physics lives in the log2 domain; power laws are one `tx_exp2()`.
- New path = new PRNG (baselines do not move).
- Every energy-holding state has an explicit route to exact zero (the +1 decay, the reset-from-rest, the zero-condition).
- Events land on their own sample (PENDING waits, deferred grains, cross-block bubble waits).
- The quiet flag is a conjunction over ALL components, checked against the tests' expectations (idle zero, tail, quiet sweep at the corners).
- SCENE_MAX is the honest worst case and is what the CPU bench runs.
- OUT_TRIM's comment records the measured loudness and every deliberate trim since.

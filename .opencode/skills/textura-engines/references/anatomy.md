# Engine-file anatomy

Every `engines/tx_eng_<name>.c` follows one skeleton. The cleanest examples: `tx_eng_test.c` (the minimal prototype: keys -> cloud -> sine particles -> mix), `tx_eng_spring.c` (event engine with per-key resonators), `tx_eng_drip.c` (event engine with hero voices, grains and a spatial tail).

## File layout (in order)

1. **SPDX header**: `/* SPDX-License-Identifier: GPL-3.0-only */`.
2. **The big header comment**: what the sound is; the physics with its constants (laws, coefficients, valid ranges); how playing works (a press = a burst, held = continuous emission, release per the physics); the integer layout (Q formats, ops per sample); what was measured against the references ("within 3 dB of the references' mean spectrum"). Public comments name the physics, not private notes or papers (the "Public prep" commits).
3. **`#define OUT_TRIM <Q12>`** — the engine's output gain, calibrated by render to its loudness target (a key held at the defaults ~ -26 LUFS). The comment records the measured momentary loudness and any deliberate trims ("lowered 2.0 dB: the limiter under ~8 dB in the default chord").
4. **Optional VARY constants** (`VARY_LO`, `VARY_HI`, `VARY_TILT`, `VARY_DRIFT`, `VARY_SPLIT`) — the per-press level/tilt character depths in tenths of dB (negative = below the designed level), and the split's pole. When VARY is on, OUT_TRIM is trimmed back so the mean of presses stays on its loudness ("the mean of 8 presses back on its loudness").
5. **`enum { P_..., NP }` + `static const tx_param_t PARAMS[NP]`** — the engine's own parameters, taken from its physics. Each entry: `{"NAME", max, def, TX_TEXT("help")}`; max <= 127; values 0..max. The help line says what it shapes and its range in physical units ("echo period T_D at C4: 20 .. 80 ms (log)"). Convention: value 64 = the sound's own setting, where meaningful.
6. **The state struct `<name>_t`** — ALL state: the cores, `int32_t buf[TX_BLOCK]` (the instance's own sum, before the DC blocker), `uint8_t p[NP]`, the engine's level (Q15), `quiet`, `dropped`, derived constants. Size-checked at compile time: `TX_STATE_SIZE(<name>_t)` in the descriptor fails the build above 16384 bytes.
7. **`set_param()` (or `apply()`)** — converts 0..127 into physical units into the core's fields. Log laws go through the log2 domain: `tx_knob_exp(v, lo, oct_q16)` = lo * 2^(oct * v / 127); `tx_exp2`; `tx_neglog2_q12`. Values are clamped to the param's max.
8. **The callbacks** (below).
9. **`SCENE_MAX[]`** — the worst-case scene in txrender's script language, wrapped in `TX_TEXT(...)` (so the FM-1 app build drops the text): every key slot, maximum density, the costliest settings. Used by the overflow check (8 seeds) and the CPU bench — it must really be the worst case ("the worst case: three springs with the most sections, long and ringing, kicked again").
10. **`const tx_engine_t tx_eng_<name> = { ... }`** — the descriptor.

## The descriptor (field order matters)

```c
const tx_engine_t tx_eng_<name> = {
    "<name>",                  /* id, lower case; WAVs build/wav/<name>-<scene>.wav */
    TX_TEXT("<Title>"),        /* shown in the player */
    NP, PARAMS,
    particles_max,             /* the hero pool's size (<= 32); PARTICLES ranges 1..max */
    particles_def,             /* default limit: the engine's worst case must fit its CPU share here */
    TX_STATE_SIZE(<name>_t),
    SCENE_MAX,
    <name>_init, <name>_key, <name>_param, <name>_render, <name>_stats,
};
```

Older engines' titles carry "#N" from the approved sound list (1..34, e.g. "#26 Storm (scene)"); newer ones do not ("Wind", "Stone cloud", "Landscape").

## The callbacks

### `init(void *st, uint32_t seed)`

`tx_zero(b, sizeof *s)` over the whole state; init every core with the seed (derived cores and new sound paths get `seed ^ 0x...`); set every param to its default through `set_param` (never by assigning fields, so the conversion code runs once); `s->level = tx_level_q15(100)`; `s->quiet = 1`.

### `key(void *st, uint8_t note, uint8_t vel, uint8_t on)`

Notes 53..79 (F3..G5) on the FM-1. The event engine's usual body:

```c
if (on && vel) tx_vary_press(&s->vy);    /* a new press character */
tx_cloud_key(&s->cloud, note, vel, on);  /* a burst now; the stream while held */
```

Release (`on == 0`) stops the stream, or thins it out when the engine called `tx_cloud_release(k)` (Poisson thinning, the fade falling exponentially until it stops: rain, flow and wind die away). Engines without a cloud (continuous textures like `wind`) handle presses in their own press function.

### `param(void *st, uint8_t id, uint8_t val)`

First the reserved shared ids, then the own ones:

```c
if (tx_cloud_keyat(&s->cloud, id, val)) return;   /* TX_PID_KEYAT: the next press lands `val` samples into the coming block */
if (id == TX_PID_PARTICLES) {
    uint32_t cut = tx_pool_set_limit(&s->pool, val);        /* 1..particles_max; -> the heroes cut (bit mask) */
    for (i = 0; i < TX_POOL_MAX; i++)
        if (cut >> i & 1u) tx_declick_add(&s->dc, s->b[i].last);
} else if (id == TX_PID_LEVEL) {
    s->level = tx_level_q15(val);          /* (v/100)^2, 100 = unity */
    /* rescale live voices if they carry a level (tx_bubbles_rescale) so the change does not click */
} else set_param(s, id, val);
```

Scene engines may ignore `TX_PID_PARTICLES` outright (`storm`: `if (id == TX_PID_PARTICLES) return;`, with `particles_max = 1`) — the rain's heroes live inside its hosted engine.

### `render(void *st, int32_t *mix, unsigned n)` — marked `TX_AUDIO_CODE`

The canonical order (from `drip`):

```c
if (n > TX_BLOCK) n = TX_BLOCK;
for (i = 0; i < n; i++) buf[i] = 0;                  /* the instance's own sum */
k = tx_cloud_block(&s->cloud, s->ev, n);             /* this block's events, by offset */
tx_pool_tick(&s->pool);                              /* young-hero protection, once per block */
for (i = 0; i < k; i++) handle_event(s, &s->ev[i]);  /* event rate: 64-bit multiplies allowed here */
/* ... the cores' voices ADD into buf ... */
tx_declick_run(&s->dc, buf, n);                      /* cut voices decay to exact zero (~2 ms) */
tx_vary_block(&s->vy, buf, n);                       /* the press character + the slow drift */
tx_trim(buf, n, OUT_TRIM);                           /* the engine's Q12 gain */
tx_headroom(buf, n);                                 /* optional: soft knee for the loud corner */
tx_dcblock_add(&s->hp, buf, mix, n);                 /* DC blocker, ADDED into the shared mix */
s->quiet = (uint8_t)(tx_cloud_idle(&s->cloud) && !s->pool.alive && !tx_pulses_active(&s->clicks)
                     && !s->dc.v && !s->hp.x1 && !s->hp.y1 && /* every energy-holding component == 0 */ ...);
```

Rules inside `render`:
- Per-sample code: 32-bit products only, no division; hot const tables read at sample rate are `TX_AUDIO_DATA`.
- Every component that can hold energy (voice envelopes, filter states, declicks, delay lines, the DC-blocker states) appears in the `quiet` expression.
- An engine that can be exactly silent may early-return when it is quiet and nothing new happened (`storm`: `if (!k && s->quiet) return;`).
- A LEVEL change must not click: rescale live voices or glide the gain across the block.
- `mix` is Q23 int32 (1 << 23 = full scale) with 8 bits of headroom; the engine's raw peaks are designed to stay well under 16x full scale (the max scene must peak below +12 dBFS).

### `stats(const void *st, tx_stats_t *o)`

`particles` = heroes sounding now; `limit` = the PARTICLES limit in force; `events` = events emitted in the last block; `dropped` = events of the last block that found no hero (quieter than every hero) or were over the per-block cap; `steals` = heroes stolen since init; `total` = events since init; `quiet`. Used by the bench, the player's CPU meter and the checks.

## The hero pool (the PARTICLES knob)

`tx_pool_t` (in `tx_core_cloud.h`): a fixed pool of at most 32 heroes, `limit` = PARTICLES. A new event takes a free hero; else it steals the quietest one if the new event is louder (the engine keeps each hero's level current once per block); else the event is rejected and counted. Heroes started this block or the previous one are never stolen (`tx_pool_tick`) — a hero cut in its first half-period leaves a one-sided lobe, and dense stealing became DC. A stolen or cut hero leaves its last output in a `tx_declick_t`, which decays to exact zero in about 2 ms.

## The event's own sample

The 256-frame block grid is not an event clock. A press lands on its own sample (TX_PID_KEYAT); burst and aftershock events wait in the cloud's PENDING store with their due sample; a grain due after the block's end goes to the next block, "not piled on the last one" (drip's `pk_*` queue); a bubble's `wait` may span blocks. Never clamp an event onto the grid.

## Conventions

- Parameter names are physical (LENGTH, RADIUS, DECAY, CHIRP), never "knob N".
- Sizes, distances, rates and energies are kept in log2 (Q16) in the state; linear only where the physics is linear.
- 64-bit products are commented when they are event-rate; per-sample loops stay 32-bit.
- A new sound path gets its own `tx_rng_t` (seeded `seed ^ 0x...`) so the existing paths' draws — and baselines — do not move (drip's `sp_rng`, `dr_rng`).
- The release behaviour is the physics': rain thins out over seconds, a held wind dies over ~4 s, a struck spring rings to its time bound (the loop's 66 dB floor, "it is stopped there, as the chimes stop at 3 T60").
- Knobs act on ringing sounds too: configure() runs on active voices every block, not only at the press.

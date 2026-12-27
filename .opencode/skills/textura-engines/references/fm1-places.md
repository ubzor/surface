# Fixed-point conventions and FM-1 placement

The chip is a JieLi AC791N (pi32v2, no FPU). The same engine code compiles for the host (player, bench, CI) and for the device. Everything here is enforced by the build, txtest or `make tx-libcalls`.

## The integer rules

- **No `float` / `double`** in `engines/`. txtest's no-float check greps the sources for `float`/`double` type tokens and for floating-point literals, after stripping comments and strings (so "float" in a comment is fine). The host build would not catch it on its own — the grep is the catch.
- **No 64-bit `/` or `%`** — there is no libgcc on the device. A 64-bit divide or modulo compiles into a libcall (`__aeabi_ldivmod` etc.) that `make tx-libcalls` catches: it assembles every engine file for `armv7m-none-eabi -mfloat-abi=soft -ffreestanding -O2` and greps the .s for `__aeabi_*divmod`, float conversions and `__di3`/`__moddi3`.
- **64-bit multiply: event/control rate only.** Keep it out of per-sample loops: felucca-bsp reports a register-corruption fault with a 64-bit multiply next to a 16-bit load on this chip. `tx-libcalls` also counts the 64-bit multiply instructions (smull/umull/smlal/umlal) per file as information.
- **32-bit products in inner loops.** The standard trick is the split product (`tx_trim1`): `hi * g + ((lo * g) >> 12)` with |x| <= 16 full scale, so every product < 2^31. Core headers state their product bounds explicitly ("the white input is +-2^11, the filter coefficients Q14, so a state stays near 2^15 even at Q = 8 and every product is < 2^30").
- **No `__builtin_*`** in portable engine code (a builtin may become a libcall on the device; `tx_clz32` exists precisely because `__builtin_clz` is not safe there).

## Q formats in use

| Format | Where | Notes |
| --- | --- | --- |
| Q23 in int32 | the mix | 1 << 23 = full scale (TX_Q23); the mix buffer has 8 bits of headroom over full scale; the output stage saturates |
| Q15 | gains, levels, coefficients | 32768 = 1.0. `tx_level_q15(v) = (v * v * 26844) >> 13` = (v/100)^2, so 100 = unity, 127 = +4.2 dB, 0 = silent |
| Q16 | log2 units (65536 = 1 octave / 1.0), per-block factors, sample counts | sizes, distances, rates, energies live here |
| Q12 | engine output gains (OUT_TRIM) | 4096 = 1.0, at most 65535 = +24.1 dB |
| Q14 | filter coefficients | Chamberlin SVF, allpasses (the disperse core's allpass coefficient, FDN lines' range +-2 full scale) |
| Q30 | voice envelopes of full scale | a bubble's amplitude; `TX_BUBBLE_FLOOR` (1 << 16) = under 2 LSB of Q23 |
| "power log2" Q12 | the compressor's detector | log2 of the power; 1 dB = 1360.6 |
| tenths of a dB | VARY depths, the M/S controls | `TX_DB10(x) = x * 1089` converts to log2 Q16 (65536 / 60.206) |

The pattern for log-law knobs: keep the quantity in log2 Q16, convert with `tx_exp2(x + (16 << 16))` (Q16 result) or `tx_exp2(x)` (integer result), and convert back with `tx_neglog2_q12`.

## Code and data placement (from tx_engine.h)

- **`TX_AUDIO_CODE`** — an audio-rate function: on the FM-1 it is placed in the internal-SRAM code section (flash XIP through the cache is too slow for the interrupt). Mark `render()` and every per-sample helper. On the host and in the player build it expands to nothing.
- **`TX_AUDIO_DATA`** — a const table that the audio code reads at sample rate: internal SRAM on the FM-1. (Examples: `tx_eng_chimes.c`'s mode-ratio and shape tables, `tx_eng_mineral.c`'s STONE_Q.) Tables read only at control rate do not need it.
- **`TX_RAM`** — a hot function placed in `.ram_text` and copied to RAM at boot. It matters when a full mix (four lanes + the effects) no longer fits the code cache and each block fetches it again: ~28 us per KB per block on the device (~3 % of a four-lane block for the grain delay's 4 KB). Constraints: RAM and XIP are farther apart than a call can reach (23 bits), so **a TX_RAM function calls only TX_RAM code or `TX_INLINE` helpers**; XIP code calls it through **`TX_FAR(fn)`** (the function's address held in a register first: one instruction more). `TX_SHARE` marks a flash function a TX_RAM one calls (global, so the twin calls the same copy). Today only `tx_core_mix.c` uses TX_RAM — expect to add it only when the device measurements say so.
- **`TX_C1(fn)` / `TX_TWIN(fn)`** — core 1's twin of a TX_RAM function. Both cores fetching code from RAM at once slow each other down, so core 1 runs twins in XIP: `tools/fm1_bench.py` builds every engine file that contains TX_RAM code a second time with `TX_TWIN_BUILD` (TX_RAM empty, each TX_RAM function renamed `fn_c1`, the file's other globals weak so the one copy is kept), and core 1's jobs call `fn_c1`; core 0 keeps the RAM original. Same source, same samples. `TX_TWIN(fn)` declares the twin after `fn`. On the host, and with `TX_NO_TWINS` (fm1_bench.py --no-twins), `TX_C1` is `TX_FAR`.
- **`TX_TEXT(s)`** — a string that the FM-1 app build (`TX_APP`) drops: the app reads none of the help lines (only the source's PRESET line, which is left plain), so they keep none in its flash. Wrap PARAMS help, titles and SCENE_MAX in `TX_TEXT`.

## Instance discipline

- One instance = one struct in the caller's arena (`tx_state_new` on the host: `TX_STATE_MAX` bytes, 64-byte aligned). Up to `TX_SLOTS` = 4 instances (of the same or different engines) render one after another into one mix.
- **No mutable globals, ever.** The "instance" check renders two instances interleaved block by block and hashes them against each rendered alone; any shared mutable state fails it. const tables are shared and fine.
- **PRNG state only in the instance** (`tx_rng_t` fields, seeded from the instance's seed). A new sound path that needs draws gets its own `tx_rng_t` seeded `seed ^ 0x...` so the existing paths' baselines do not move (drip's `sp_rng`, `dr_rng`; storm's hosted rain keeps its own rng inside its arena).
- The same seed gives bit-identical renders — the determinism check renders each standard scene twice and compares.

## Events land on their own sample

The 256-frame block grid (5.8 ms resolution) is not an event clock:
- a press takes TX_PID_KEYAT — it lands `val` samples into the coming block, not at its start (one-shot: any key() call takes it back to 0; an engine without a cloud ignores it);
- burst and aftershock events wait in the cloud's PENDING store with their due sample on the cloud's sample clock;
- a pulse's start offset may lie in a later block ("it starts in a later block, at its own sample, never clamped onto the grid");
- a grain due after the block's end is queued for the next block ("not piled on the last one" — drip's `pk_*`);
- a bubble's `wait` may span blocks.

## Key and parameter conventions

- The FM-1's 27 keys F3..G5 are MIDI notes 53..79 (`TX_KEY_F3 + k`). Velocity 1..127; `on == 0` is a release.
- `param()` receives the engine's own ids (0..NP-1) plus the reserved shared ones: `TX_PID_PARTICLES` (0x80, the hero-pool limit 1..particles_max), `TX_PID_LEVEL` (0x81, output level 0..127), `TX_PID_KEYAT` (0x82).
- Parameter values are 0..max with max <= 127; clamp in `param()` (`val > PARAMS[id].max ? PARAMS[id].max : val`).

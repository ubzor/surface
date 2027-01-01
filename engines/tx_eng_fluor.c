/* SPDX-License-Identifier: GPL-3.0-only */
/* Textura Fluor: a fluorescent tube on a magnetic (inductor) ballast with a starter. A key switches one
 * lamp on (up to NS = 8 at once); each lamp buzzes at its own frequency, flickers chaotically, fails and
 * re-strikes. The character is measured from a 22 s flickering-lamp reference (the note stays private):
 * the lamp never goes fully silent while powered - the ballast keeps its floor hum, the arc surges and
 * dips, and the starter's attempts end in a cascade of surges when they strike.
 *
 *   buzz     the hum is not a sine but a buzz of four incommensurate lines of half the note's frequency
 *            F (= f0 / 2, the "mains"): 2F = f0 (-6.3 dB), 3F (0 dB, the strongest), 5F (-1.6 dB),
 *            6F (-0.9 dB) - the reference's strongest spectrum (a 50 Hz mains: the 100/150/250/300 Hz
 *            lines; its 350/400 Hz lines sit -3 dB under and are left out for the CPU budget) - plus
 *            one high cluster per lamp at f0 x N (N per-lamp log-uniform 8 .. 66; RING sets its level).
 *            The incommensurate lines beat against each other, so the buzz throbs on the millisecond
 *            scale (the reference's crest factor ~20 dB) without any added modulation. HARMONICS
 *            brightens the upper lines (5F, 6F) from -12 dB to +6 dB around the measured shape.
 *   surge    every event in this lamp is a surge of the buzz itself (the reference's "bzzt": +6 .. +22 dB
 *            over the hum, 8 .. 45 ms, the peak in the first block, decaying exponentially): the lamp's
 *            low lines (2F, 3F) run x2 .. x12 for 1 .. 12 blocks while the upper lines and the cluster
 *            stay put - the flash reads as low and opens as it decays (the references' surge spectra
 *            concentrate at 100-600 Hz). Each surge also strikes the lamp's glass - the "ding" (measured
 *            from the reference's ignition events: a tone at its own resonance ~6.9 kHz, per-lamp +-10 %,
 *            peaking -7 .. -15 dBFS absolute - the glass's ringing tap (-12 .. -4 dB under the flash's
 *            low line on our engine's hotter surge) - ringing out for ~20 ms): the "ding" that makes
 *            the click expressive.
 *   ignition the ballast's floor hum (per-lamp -18 .. -30 dB under full) while the starter preheats
 *            (60 ms .. 1 s, AGE), then 1 .. 3 clicks (a x2 .. x4 surge on the floor hum, the gas's hiss
 *            between them) and the roll: the strike = 2 .. 4 surges of x6 .. x12 cascading over
 *            ~40 .. 250 ms + the gas's breakdown; the arc is at its working level from the first surge
 *            and the cascade dying away is the lamp's own ramp (the peak in the first blocks, no hard
 *            step).
 *   steady   even a sound lamp carries sporadic "bzzt" surges (x2 .. x4, 1 .. 3 blocks) at a rate from
 *            FLICKER (off .. about every 0.5 s) - the reference's flicker-alive character - plus the
 *            slow OU walk (FLICKER's depth) and the ageing lamp's sags (AGE; a sag dims to the ballast's
 *            floor, never below it).
 *   fault    the faulty lamp (FAULT): a lit lamp fails - 2 .. 4 fast dips down to the floor (each ending
 *            in a flare surge), then it falls to the ballast's floor hum in the dark, and the starter
 *            attempts re-strikes (the preheat pause + the clicks + the hiss); each attempt either strikes
 *            (the cascade) or fails (a pause, another attempt). The mean time a lit lamp stays lit runs
 *            12 s .. 0.4 s (log) over FAULT and the attempts' failure chance rises to 50 % at the top;
 *            FAULT = 0 keeps the lamp sound. In lane mode HOW ACTIVE moves FAULT (the player's QUICK map).
 *   release  the inductor's discharge: the whole sound decays (half-life ~60 ms) to silence in ~0.3 s.
 * Integers only: 32-bit phases (2^32 = one cycle), Q15 amplitudes recomputed per block (64-bit products at
 * control rate); per sample up to 6 sine lookups per lamp (the buzz's 5 + the ringing ding). ~2.7 KB of state. */
#include "tx_engine.h"
#include "tx_rate.h"
#include "tx_core_trim.h"
#include "tx_core_pulse.h"
#include "tx_core_vary.h"

#define OUT_TRIM 3037              /* output gain, Q12 (-2.6 dB): the median hold (five seeds, the strike's
                                     * cascade included) on the -26 LUFS loudness target (the seeds spread
                                     * +-2.9 LU around it with their own cascades); calibrated by render */

/* no two presses alike (tx_core_vary.h): each lamp its own level and its own hum-to-ring balance (tenths of a dB) */
#define VARY_LO -60                /* the press's level: -6 .. +2 dB between the lamps (aging, distance) */
#define VARY_HI 20
#define VARY_TILT 80               /* +-8 dB between the hum and the ring (one ballast rings louder than another) */
#define VARY_DRIFT 20              /* +-2 dB of slow wander (the lamp's glow wanders, the references' +-20-30 % RMS) */
#define VARY_SPLIT 3               /* the split's pole: ~0.93 kHz (the hum below, the ring above) */

#define NS 8u                      /* lamps at once */
#define MAX_SURGES 4u              /* surges in a cascade (the max at the strike) */

/* the surge's peak factor: the lamp's low lines (2F, 3F) xP at the first block; the decay runs the peak down
 * to x1 over D blocks (the per-block factor, drawn at fire time). The classes pick their own P and D ranges:
 *   the strike's cascade   P = 6 .. 12, D = 4 .. 12 blocks (the reference's roar: +14 .. +22 dB, 100-250 ms)
 *   the fault's struggle   P = 3 .. 12, D = 1 .. 4 blocks   (the "bzzt" on the way out)
 *   the starter's clicks   P = 2 .. 4,  D = 1 .. 2 blocks   (the bimetal's "tik" on the floor hum)
 *   the steady-state bzzt  P = 2 .. 4,  D = 1 .. 3 blocks   (a sound lamp's flicker-alive) */
static const uint32_t SURGE_P[6] = { 2u, 3u, 4u, 6u, 8u, 12u };
static const uint16_t SURGE_DB10[6] = { 60u, 95u, 120u, 156u, 181u, 216u };   /* 20 x log10(P) x 10 */

#define CLICK_GAP_MS 25u           /* the starter's clicks' mean spacing within an attempt (ms) */
#define CLICK_GAP_MIN_MS 10u       /* (the bimetal cannot re-seat faster than this) */
#define SAG_DUR_MS 100u            /* a sag's mean length (ms), exponential */

/* the gas's work, as factors on the lamp's top-line amplitude A_l (Q15): the low hiss between the starter's
 * clicks (the ionization trying) at -20 dB under it, 2 .. 6 ms; its breakdown at the strike at -12 dB, 5 .. 15 ms */
#define HISS_FACT 3277u            /* tx_exp2-scaled -20 dB factor on A_l */
#define BREAK_FACT 8231u           /* tx_exp2-scaled -12 dB factor on A_l */
#define HISS_MS_LO 2u
#define HISS_MS_HI 6u
#define BREAK_MS_LO 5u
#define BREAK_MS_HI 15u

/* the power-off tail: the inductor's discharge. Per sample amp -= (amp >> 12) + 1 (half-life ~60 ms; the +1
 * so it always reaches exact zero), clamped at OFF_TAIL_MS, then exact zero */
#define OFF_TAIL_MS 330u

/* the dying flicker (a fault's first stage): 2 .. 4 dips to the ballast's floor, each an exponential
 * 15 ms (clamped 6 .. 40 ms), restoring to full between them */
#define DIE_DIPS_MIN 2u
#define DIE_DIPS_SPAN 3u
#define DIE_MEAN_MS 15u
#define DIE_MIN_MS 6u
#define DIE_MAX_MS 40u
#define FAIL_LO 529200u            /* FAULT = 1: the mean time a lit lamp stays lit before it dies (12 s, samples) */
#define FAIL_OCT -324130           /* .. down to 0.4 s at FAULT = 127 (log: -4.91 oct over the knob) */
#define INC90 8765239u             /* round(2^32 x 90 Hz / 44100): the hum's base phase increment */
#define INC_DING 671319945u        /* round(2^32 x 6893 Hz / 44100): the reference's glass resonance ("the ding") */
#define WALK_STEP 8192             /* the flicker walk's step, Q15 units (the walk's 1-sigma reaches ~80 % of its
                                     * +-full range, so the lamp really wanders over its depth; +-25 % per draw) */

/* the buzz's line levels, relative to the strongest line (3F = 1.5 x f0), measured from the reference
 * (its 50 Hz mains' 100/150/250/300 Hz lines, the four we model): log2 Q16 (1 dB = 10885 units) */
#define L2_REL (-68576)            /* 2F = f0: -6.3 dB */
#define L5_REL (-17416)            /* 5F = 2.5 f0: -1.6 dB */
#define L6_REL (-9797)             /* 6F = 3 f0: -0.9 dB */

/* 65536 x 2^((note - 53) / 52), notes 53 .. 79 (F3 = 90 Hz .. G5 = 180 Hz, so the reference's 100/150/250/300 Hz
 * spectrum sits at ~C4): F0_FRAC[k] = the fraction for note 53 + k */
static const uint32_t F0_FRAC[27] = {
    65536, 66415, 67307, 68210, 69125, 70053, 70993, 71945, 72911, 73889, 74881, 75886,
    76904, 77936, 78982, 80042, 81116, 82204, 83307, 84425, 85558, 86706, 87870, 89049,
    90244, 91455, 92682
};

enum { P_AGE, P_FLICKER, P_RING, P_HARMONICS, P_FAULT, NP };

static const tx_param_t PARAMS[NP] = {
    {"AGE", 127, 64, TX_TEXT("lamp age: preheat 60 ms .. 1 s (log), starter clicks 1 .. 3, sag rate 20 s .. 1.5 s; at the top the sags run to the ballast's floor")},
    {"FLICKER", 127, 64, TX_TEXT("the chaotic glow: amplitude modulation 0 = steady .. +-50 %; the steady-state surges' rate (off .. about every 0.5 s) plus the sags' depth")},
    {"RING", 127, 64, TX_TEXT("the high cluster (one tone per lamp at f0 x 8..66): off .. -4 dB under the buzz (64 ~ -16 dB)")},
    {"HARMONICS", 127, 64, TX_TEXT("the buzz's brightness: the upper lines (5F, 6F) from -12 dB to +6 dB around the measured shape (64 = the reference)")},
    {"FAULT", 127, 0, TX_TEXT("the faulty lamp: it flickers out while lit (dips to the ballast's floor hum, never fully silent) and the starter re-strikes it: 0 = sound .. 127 = it cannot stay lit (mean time lit 12 s .. 0.4 s; the attempts fail up to 50 %)")},
};

typedef struct {
    uint8_t note;             /* the lamp's note (0 = empty) */
    uint8_t lit;              /* 1 = powered (any state) */
    uint8_t phase;            /* 0 = dark (the ballast's floor hum), 1 = lit (the working arc) */
    uint8_t die_ticks;        /* the dying flicker's dips left (0 = not dying) */
    uint8_t dip_down;         /* the dying sub-phase: 1 = down to the floor, 0 = restoring */
    uint8_t attempt;          /* 1 = the starter's attempt is running (clicks scheduled, the roll pending) */
    uint8_t surge_n;          /* the scheduled surges left to fire (the cascade) */
    uint8_t surge_i;          /* the next surge index */
    uint32_t incL2, incL3, incL5, incL6, incR;   /* phase increments (2^32 = one cycle) */
    uint32_t phL2, phL3, phL5, phL6, phR;         /* phases */
    uint32_t incD, phD;              /* the glass's ding: its resonance's increment and phase */
    uint32_t surge_t[MAX_SURGES];    /* the scheduled surges' absolute sample times */
    uint8_t surge_idx[MAX_SURGES];   /* SURGE_P's index (the peak factor) */
    uint8_t surge_d[MAX_SURGES];     /* the surge's length, blocks */
    uint32_t next_sag;              /* the next sag may start here (absolute sample time) */
    uint32_t sag_left;              /* samples left in the current sag (0 = not sagging) */
    uint32_t next_fail;             /* the next fault may start here (absolute sample time; 0 = unscheduled) */
    uint32_t die_left;              /* samples left in the current dying sub-phase (a dip or a restore) */
    uint32_t off_left;              /* samples left of the power-off tail (0 = fully dark) */
    uint32_t next_bzzt;             /* the next steady-state surge may fire here (absolute sample time) */
    int32_t A;                    /* the base hum amp Q15 (the press's velocity) */
    int32_t ampL2, ampL3, ampL5, ampL6, ampR;     /* the current amps (base x LEVEL x flicker x
                                                   * state x surge), per block */
    int32_t walk;                 /* the flicker OU walk, Q15 fraction of the depth (+-full) */
    int32_t sag_gain;             /* the current sag gain Q15 (32768 = full) */
    int32_t sag_target;           /* the gain's target Q15 (32768 when not sagging; never below the floor) */
    int32_t pre_gain;             /* the ballast's floor hum's gain Q15 (the per-lamp draw, -18 .. -30 dB) */
    int32_t die_gain;             /* the dying flicker's current gain Q15 (32768 = full) */
    int32_t die_target;           /* the dying gain's target Q15 (pre_gain = the dip down, 32768 = the restore) */
    int32_t surge_gain;           /* the active surge's gain Q10 (1024 = x1; 0 = none) */
    uint32_t surge_decay;         /* the active surge's per-block decay factor Q16 (0 = one block) */
    int32_t ding_amp;             /* the ding's current amp Q15 (rings out ~20 ms to exact zero, per sample) */
    int32_t ding_fact;            /* the last strike's level factor Q15 (0.25 .. 0.6 x the surged low line) */
    uint8_t ding_fired;           /* a surge struck the glass this block (the ding is set at the amps) */
} fluo_lamp_t;

typedef struct {
    tx_pulses_t pulses;         /* the noise's voices (8 slots; the oldest yields when full): the gas's hiss */
    fluo_lamp_t l[NS];
    tx_rng_t rng_c;             /* the Poisson draws (preheat times, click gaps, sag times) */
    tx_rng_t rng_k;             /* the events' character (surge peaks and lengths, the preheat's level) */
    tx_rng_t rng_l;             /* the lamps' character (the ring's harmonic N) */
    tx_rng_t rng_f;             /* the flicker walks and the steady-state bzzt */
    tx_rng_t rng_flt;           /* the fault machine (fault times, the dying flicker, the strike rolls) */
    int32_t buf[TX_BLOCK];      /* this instance's sum (no DC: the sines all sum to zero) */
    uint32_t now;               /* the sample clock (wraps at 2^32; compared by unsigned difference) */
    uint32_t pre_mean;          /* AGE: the preheat's mean time, samples */
    uint32_t sag_mean;          /* AGE: the mean time between sags, samples (0 = never) */
    uint32_t fail_mean;         /* FAULT: the mean time a lit lamp stays lit, samples (0 = a sound lamp) */
    uint32_t bzzt_mean;         /* FLICKER: the mean time between the steady-state surges, samples (0 = off) */
    int32_t sag_depth_q15;      /* (FLICKER + AGE) / 2 x 50 % as a Q15 fraction (0 .. 32768) */
    int32_t depth_q15;          /* FLICKER: the walk's depth, Q15 (0 .. +-50 % = 0.5 x 32768) */
    int32_t ring_l2;            /* RING: the cluster's level vs the buzz's top line, log2 Q16 (negative; 0 = off) */
    int32_t harm_l2;            /* HARMONICS: the upper lines' extra level vs the measured shape, log2 Q16 */
    uint32_t fL2, fL5, fL6, fR;             /* the lines' factors (tx_exp2'd at +15 octaves), on param change */
    int32_t level;              /* Q15 */
    uint32_t keep;              /* DIVIDE below x1 (TX_PID_RATE): the sag's, the fault's and the steady-state surge's
                                 * candidates kept with this chance (Q32; a thinned Poisson stream stays Poisson at
                                 * the slower rate). 0: x1 */
    uint32_t sacc;              /* (DIVIDE below x1: the flicker walk's carry, tx_slow_tick) */
    tx_vary_t vy;               /* the per-lamp press character (level, the hum-to-ring tilt) and its slow drift */
    uint8_t p[NP], limit, quiet, koff;
    uint16_t last_events, last_dropped;
    uint32_t total;             /* surges + hiss fired since init */
} fluor_t;

/* an exponential draw of mean mean (samples): -ln(u) x mean (event rate: 64-bit product) */
static uint32_t fluo_exp(tx_rng_t *r, uint32_t mean)
{
    uint32_t ln = (tx_neglog2_q12(tx_rand(r)) * TX_LN2_Q12) >> 12;   /* -ln u, Q12 (<= 22.2) */
    uint64_t d = ((uint64_t)ln * mean) >> 12;
    return d > 0x7FFFFFFFu ? 0x7FFFFFFFu : (uint32_t)d;
}

/* the starter's attempt: the preheat (an exponential wait), then 1 .. 3 clicks (surges on the floor hum,
 * Poisson gaps). base = when the wait starts (absolute sample time). */
static void schedule_attempt(fluor_t *s, fluo_lamp_t *e, uint32_t base)
{
    uint32_t t, n = 1u + tx_rand_below(&s->rng_k, 2u + (uint32_t)s->p[P_AGE] / 64u);   /* 1 .. 3 clicks (AGE) */
    unsigned c;
    t = base + fluo_exp(&s->rng_c, s->pre_mean) + 1u;
    for (c = 0; c < n; c++) {
        e->surge_t[c] = t;
        e->surge_idx[c] = (uint8_t)tx_rand_below(&s->rng_k, 3u);          /* P ∈ {2,3,4} */
        e->surge_d[c] = (uint8_t)(1u + tx_rand_below(&s->rng_k, 2u));     /* 1 .. 2 blocks */
        if (c + 1 < n)
            t += fluo_exp(&s->rng_c, CLICK_GAP_MS * TX_FS / 1000u) + CLICK_GAP_MIN_MS * TX_FS / 1000u + 1u;
    }
    e->surge_n = (uint8_t)n;
    e->surge_i = 0;
    e->attempt = 1;
}

/* one surge at the lamp's current level: the low lines xP at this block, decaying to x1 over d blocks
 * (a new surge replaces the active one: the cascade's surges are near-sequential). Each surge strikes the
 * lamp's glass (the ding: its level factor drawn here, its amp set at this block's amps) */
static void fire_surge(fluor_t *s, fluo_lamp_t *e, uint32_t idx, uint32_t d)
{
    uint32_t p = SURGE_P[idx];
    e->surge_gain = (int32_t)(p * 1024u);
    e->surge_decay = (d > 1u) ? tx_exp2((16 << 16) - (int32_t)(SURGE_DB10[idx] / (d - 1u)) * 1088) : 0u;
    /* the ding's level: -12 .. -4.4 dB under the flash's low line (the reference's ding peaks at
     * -13 .. -20 dBFS absolute; on our engine's hotter surge that reads as a ringing glass tap) */
    e->ding_fact = 8192 + (int32_t)tx_rand_below(&s->rng_k, 11470u);    /* 0.25 .. 0.6 x the surged low line, Q15 */
    e->ding_fired = 1;
}

/* a burst of band-limited noise at offset samples: the gas's work between the starter's clicks (the low hiss)
 * and its breakdown at the strike (the loud one). fact scales the lamp's top-line amplitude (Q15) */
static void fire_hiss(fluor_t *s, fluo_lamp_t *e, uint32_t off, uint32_t fact, uint32_t ms_lo, uint32_t ms_hi)
{
    int32_t A_l = (int32_t)(((int64_t)(uint32_t)e->A * (uint32_t)s->level) >> 15);   /* per event: 64-bit product */
    int32_t a = (int32_t)(((uint64_t)fact * (uint32_t)A_l) >> 15);
    uint32_t d = (ms_lo * TX_FS / 1000u) + tx_rand_below(&s->rng_k, (ms_hi - ms_lo + 1u) * TX_FS / 1000u);
    if (!a) return;
    tx_pulse_start(&s->pulses, TX_PULSE_SHAPE_NOISE, d, a, off);
    s->total++;
    s->last_events++;
}

/* the dying flicker's sub-phase length (samples): an exponential 15 ms mean, clamped 6 .. 40 ms */
static uint32_t die_draw(fluor_t *s)
{
    uint32_t d = fluo_exp(&s->rng_flt, DIE_MEAN_MS * TX_FS / 1000u);
    if (d < DIE_MIN_MS * TX_FS / 1000u) d = DIE_MIN_MS * TX_FS / 1000u;
    if (d > DIE_MAX_MS * TX_FS / 1000u) d = DIE_MAX_MS * TX_FS / 1000u;
    return d + 1u;
}

/* the strike: the arc catches at its working level (no ramp: the cascade dying away IS the lamp's ramp) and
 * the ballast's energy dump cascades: 2 .. 4 surges of x8 .. x16, ~20 ms apart, each decaying over
 * 4 .. 12 blocks; the gas's breakdown rides the first one. The lamp gets its next fault time */
static void strike(fluor_t *s, fluo_lamp_t *e)
{
    uint32_t n = 2u + tx_rand_below(&s->rng_k, 3u);
    uint32_t t = s->now;
    unsigned i;
    e->phase = 1;
    e->walk = 0;                            /* the new glow (no old walk dragging behind the re-strike) */
    e->sag_left = 0; e->sag_target = 32768;
    for (i = 0; i < n; i++) {
        e->surge_t[i] = t;
        e->surge_idx[i] = (uint8_t)(3u + tx_rand_below(&s->rng_k, 3u));    /* P ∈ {6,8,12} */
        e->surge_d[i] = (uint8_t)(4u + tx_rand_below(&s->rng_k, 9u));      /* 4 .. 12 blocks */
        if (i + 1 < n)
            t += 20u * TX_FS / 1000u + fluo_exp(&s->rng_c, 20u * TX_FS / 1000u) + 1u;
    }
    e->surge_n = (uint8_t)n;
    e->surge_i = 0;
    fire_hiss(s, e, 0u, BREAK_FACT, BREAK_MS_LO, BREAK_MS_HI);   /* the gas's breakdown */
    e->next_fail = s->fail_mean ? s->now + fluo_exp(&s->rng_flt, s->fail_mean) + 1u : 0u;
}

/* the lines' factors (tx_exp2'd at +15 octaves so the Q15 >> 15 convention holds): on the HARMONICS and
 * RING param changes and at init */
static void recompute_factors(fluor_t *s)
{
    s->fL2 = tx_exp2(L2_REL + (15 << 16));
    s->fL5 = tx_exp2(L5_REL + s->harm_l2 + (15 << 16));
    s->fL6 = tx_exp2(L6_REL + s->harm_l2 + (15 << 16));
    s->fR = s->ring_l2 ? tx_exp2(s->ring_l2 + (15 << 16)) : 0;
}

static void recompute_depths(fluor_t *s)
{
    int32_t pct = (int32_t)(((int32_t)s->p[P_FLICKER] * 50 + (int32_t)s->p[P_AGE] * 50) / 127);   /* 0 .. 100 % */
    s->sag_depth_q15 = (int32_t)(pct * 32768 / 100);
    s->depth_q15 = (int32_t)((int32_t)s->p[P_FLICKER] * 16384 / 127);    /* 0 .. +-50 % (0.5 x 32768) */
}

static void set_param(fluor_t *s, unsigned id, unsigned v)
{
    if (id >= NP) return;
    if (v > PARAMS[id].max) v = PARAMS[id].max;
    s->p[id] = (uint8_t)v;
    switch (id) {
    case P_AGE:
        s->pre_mean = tx_knob_exp(v, 2646u, 266004u);                    /* 60 ms .. 1 s (log) */
        s->sag_mean = v ? tx_knob_exp(v - 1u, 882000u, -244906) : 0u;    /* 20 s .. 1.5 s (log); off at v = 0 */
        recompute_depths(s);
        break;
    case P_FLICKER:
        recompute_depths(s);
        s->bzzt_mean = v ? tx_knob_exp(v - 1u, 176400u, -196608) : 0u;   /* 4 s .. 0.5 s (log); off at v = 0 */
        break;
    case P_FAULT:                                      /* the mean time a lit lamp stays lit: 12 s (v = 1) .. 0.4 s (v = 127) */
        s->fail_mean = v ? tx_knob_exp(v - 1u, FAIL_LO, FAIL_OCT) : 0u;   /* off at v = 0 (a sound lamp) */
        break;
    case P_RING:                                       /* the cluster's level vs the buzz: -28 dB (v = 1) .. -4 dB (v = 127) */
        s->ring_l2 = v ? (int32_t)(-28 + (int32_t)v * 24 / 127) * 10885 : 0;
        recompute_factors(s);
        break;
    case P_HARMONICS:                                  /* the upper lines' extra level: -12 dB (v = 0) .. +6 dB (v = 127) */
    {
        int32_t db = (v <= 64) ? (int32_t)(-12 + (int32_t)v * 12 / 64) : (int32_t)((int32_t)(v - 64u) * 6u / 63u);
        s->harm_l2 = db * 10885;                        /* exact at v = 64 = the measured shape */
        recompute_factors(s);
        break;
    }
    default: break;
    }
}

static unsigned lit_count(const fluor_t *s)
{
    unsigned i, n = 0;
    for (i = 0; i < NS; i++) n += s->l[i].lit;
    return n;
}

static void fluor_init(void *st, uint32_t seed)
{
    fluor_t *s = (fluor_t *)st;
    uint8_t *b = (uint8_t *)st;
    unsigned i;
    tx_zero(b, sizeof *s);
    tx_pulses_init(&s->pulses);
    tx_rng_seed(&s->rng_c, seed);
    tx_rng_seed(&s->rng_k, seed ^ 0x5E155Eu);
    tx_rng_seed(&s->rng_l, seed ^ 0x1E5E15u);
    tx_rng_seed(&s->rng_f, seed ^ 0x4F155Eu);
    tx_rng_seed(&s->rng_flt, seed ^ 0x5E4F15u);
    for (i = 0; i < NP; i++) set_param(s, i, PARAMS[i].def);
    recompute_factors(s);
    s->level = tx_level_q15(100);
    s->limit = NS;
    s->quiet = 1;
    tx_vary_init(&s->vy, seed, VARY_LO, VARY_HI, VARY_TILT, VARY_DRIFT, VARY_SPLIT);
}

static void lamp_off(fluor_t *s, unsigned i)
{
    fluo_lamp_t *e = &s->l[i];
    e->lit = 0;
    e->walk = 0;
    e->sag_gain = 32768;
    e->sag_target = 32768;
    e->sag_left = 0;
    e->die_ticks = 0;
    e->die_gain = 32768; e->die_target = 32768; e->die_left = 0;
    e->surge_gain = 0;
    e->surge_n = 0; e->surge_i = 0; e->attempt = 0;
    e->ding_amp = 0; e->ding_fired = 0;
    e->next_fail = 0;
    e->off_left = e->ampL3 ? OFF_TAIL_MS * TX_FS / 1000u : 0u;   /* the inductor's discharge: the sound dies
                                                                   * away in the voice loop, then exact zero */
}

static void fluor_key(void *st, uint8_t note, uint8_t vel, uint8_t on)
{
    fluor_t *s = (fluor_t *)st;
    unsigned i, pick = NS;
    fluo_lamp_t *e;
    if (!on) {
        for (i = 0; i < NS; i++)
            if (s->l[i].lit && s->l[i].note == note) lamp_off(s, i);   /* the power cut: the tail, then silence */
        return;
    }
    if (!vel) vel = 1;
    tx_vary_press(&s->vy);            /* a new press character (level, the hum-to-ring tilt) */
    for (i = 0; i < NS && pick == NS; i++)             /* the same key again, else nothing */
        if (s->l[i].lit && s->l[i].note == note) pick = i;
    if (pick != NS && s->l[pick].lit) {                /* already lit (any state): it keeps its ignition */
        s->l[pick].A = (int32_t)vel * 23;              /* only the level follows the new velocity */
        return;
    }
    if (pick == NS) {
        if (lit_count(s) >= s->limit) { s->last_dropped++; return; }   /* the limit reached: the press is dropped (candle's) */
        for (i = 0; i < NS; i++)
            if (!s->l[i].lit) { pick = i; break; }
    }
    e = &s->l[pick];
    e->note = note;
    e->lit = 1;
    e->A = (int32_t)vel * 23;                           /* Q15: vel 100 = the top line's peak at -23 dBFS (the hold's
                                                          * loudness target -26 LUFS; the lamp is a quiet sound) */
    {   /* f0 = 90 Hz x 2^((note - 53) / 52): F3 = 90 Hz .. G5 = 180 Hz (the ends clamp the keybed; the
         * reference's 100/150/250/300 Hz spectrum then sits at ~C4); F = f0 / 2 (the "mains"); the buzz's
         * lines are 2F .. 6F of F */
        int32_t d = (int32_t)note - 53;
        unsigned k = (d < 0) ? 0u : ((unsigned)d > 26u ? 26u : (unsigned)d);
        uint32_t inc0 = (uint32_t)(((uint64_t)INC90 * F0_FRAC[k]) >> 16);   /* event rate: 64-bit product */
        uint32_t incF = inc0 >> 1;
        e->incL2 = inc0;                          /* 2F = f0 */
        e->incL3 = inc0 + incF;                   /* 3F (the strongest line) */
        e->incL5 = inc0 + inc0 + incF;            /* 5F */
        e->incL6 = inc0 * 3u;                     /* 6F */
        {   /* the cluster: f0 x N, N per-lamp log-uniform 8 .. 66 (0.7 .. 12 kHz at f0 = 90..180 Hz) */
            uint32_t l2 = (3u << 16) + (((uint32_t)tx_rand_below(&s->rng_l, 256u) * 199517u) >> 8);
            e->incR = inc0 * tx_exp2((int32_t)l2);
        }
        {   /* the glass's resonance ("the ding"): the reference's ~6.9 kHz tone, per-lamp +-10 % (each
             * tube rings a little differently) */
            int32_t l2 = ((int32_t)tx_rand_below(&s->rng_l, 256u) - 128) * 77;   /* -0.15 .. +0.15 octaves, Q16 */
            e->incD = (uint32_t)(((uint64_t)INC_DING * tx_exp2(l2 + (16 << 16))) >> 16);
        }
    }
    e->phL2 = e->phL3 = e->phL5 = e->phL6 = e->phR = tx_rand(&s->rng_l);      /* random phases at switch-on */
    e->phD = tx_rand(&s->rng_l);
    {   /* the ballast's floor hum: per-lamp -18 .. -30 dB under full (one core saturates louder than another) */
        uint32_t db = 18u + tx_rand_below(&s->rng_k, 13u);
        e->pre_gain = (int32_t)tx_exp2((15 << 16) - (int32_t)db * 10885);
    }
    e->phase = 0;                     /* dark: the ballast's floor hum, the starter working */
    e->walk = 0;
    e->sag_gain = 32768; e->sag_target = 32768; e->sag_left = 0;
    e->die_ticks = 0; e->dip_down = 0;
    e->die_gain = 32768; e->die_target = 32768; e->die_left = 0;
    e->surge_gain = 0; e->surge_decay = 0; e->surge_n = 0; e->surge_i = 0;
    e->ding_amp = 0; e->ding_fired = 0;
    e->attempt = 0;
    e->off_left = 0u;
    e->next_fail = 0u;                     /* scheduled when the lamp strikes (FAULT = 0: never) */
    e->next_bzzt = s->bzzt_mean ? s->now + fluo_exp(&s->rng_f, s->bzzt_mean) + 1u : 0x7FFFFFFFu;
    {   /* the ignition: the preheat (an exponential wait), then the starter's clicks */
        uint32_t base = s->now + s->koff;
        s->koff = 0;
        schedule_attempt(s, e, base);
        e->next_sag = s->sag_mean ? base + fluo_exp(&s->rng_c, s->sag_mean) + 1u : 0x7FFFFFFFu;
    }
}

static void fluor_param(void *st, uint8_t id, uint8_t val)
{
    fluor_t *s = (fluor_t *)st;
    if (id == TX_PID_KEYAT) { s->koff = val; return; }                   /* (a press's own sample) */
    if (id == TX_PID_PARTICLES) {
        unsigned i, n;
        s->limit = (uint8_t)(val < 1u ? 1u : val > NS ? NS : val);
        for (i = NS, n = lit_count(s); i-- > 0 && n > s->limit;)         /* snuff the extra lamps at once (candle's) */
            if (s->l[i].lit) { lamp_off(s, i); n--; }
    } else if (id == TX_PID_LEVEL)
        s->level = tx_level_q15(val > 127u ? 127u : val);
    else if (id == TX_PID_RATE) {
        tx_vary_rate(&s->vy, val);                            /* (DIVIDE: the drift slower too) */
        s->keep = tx_slow_of(val) ? tx_slow_keep(tx_slow_of(val)) : 0u;   /* (the sags, the faults and the
                                                                           * steady-state surges that much rarer) */
    } else
        set_param(s, id, val);
}

TX_AUDIO_CODE static void fluor_render(void *st, int32_t *mix, unsigned n)
{
    fluor_t *s = (fluor_t *)st;
    unsigned i, j;
    int32_t *buf = s->buf;
    uint8_t any = 0;
    if (n > TX_BLOCK) n = TX_BLOCK;
    for (i = 0; i < n; i++) buf[i] = 0;
    unsigned tick = tx_slow_tick(&s->sacc, s->keep);   /* (DIVIDE below x1: the flicker walk steps this block; every
                                                        * block at x1) */

    /* the lamps' block decisions: the walks, the dying flickers, the sags, the surges, the amps */
    s->last_events = 0;
    for (i = 0; i < NS; i++) {
        fluo_lamp_t *e = &s->l[i];
        if (!e->lit) {
            if (e->off_left) any = 1;      /* the power-off tail still sounds */
            continue;
        }
        any = 1;

        /* the flicker OU walk (~64 blocks ~370 ms time constant; +1 toward zero: never stalls) */
        if (tick) {   /* (DIVIDE below x1: the glow's wander that much slower) */
            int32_t w = e->walk;
            w += (int32_t)(((int64_t)tx_rand_s15(&s->rng_f) * WALK_STEP) >> 15);
            w -= (w >> 6) + (w > 0 ? 1 : (w < 0 ? -1 : 0));
            if (w > 32767) w = 32767;
            if (w < -32767) w = -32767;
            e->walk = w;
        }

        /* the dying flicker (a fault's first stage): the lamp dips to the ballast's floor and back, dip
         * after dip (each dip ending in a flare surge), until the last one leaves it in the dark */
        if (e->die_ticks) {
            int32_t d = e->die_target - e->die_gain;
            e->die_gain += (d >> 2) + (d > 0 ? 1 : (d < 0 ? -1 : 0));
            if (e->die_gain > 32768) e->die_gain = 32768;
            if (e->die_gain < 0) e->die_gain = 0;
            if (e->die_left >= n) e->die_left -= n;
            else e->die_left = 0;
            if (!e->die_left) {
                if (e->dip_down) {
                    /* the dip ended: the arc flares once more on its way out */
                    uint32_t idx = 1u + tx_rand_below(&s->rng_flt, 4u);    /* P ∈ {3,4,6,8,12} */
                    fire_surge(s, e, idx, 1u + tx_rand_below(&s->rng_flt, 4u));   /* 1 .. 4 blocks */
                    s->total++;
                    s->last_events++;
                    if (e->die_ticks > 1) {
                        e->die_ticks--;
                        e->dip_down = 0;
                        e->die_target = 32768;     /* up again, then down */
                        e->die_left = die_draw(s);
                    } else {
                        /* the final fall: the tube is dark, the ballast keeps its floor hum, the starter tries */
                        e->phase = 0;
                        e->die_ticks = 0; e->dip_down = 0;
                        e->die_gain = 32768; e->die_target = 32768;
                        e->walk = 0;
                        e->sag_left = 0; e->sag_target = 32768; e->sag_gain = 32768;
                        schedule_attempt(s, e, s->now);
                    }
                } else {                     /* the restore ended: down again */
                    e->dip_down = 1;
                    e->die_target = e->pre_gain;
                    e->die_left = die_draw(s);
                }
            }
        }

        /* the sag machine: Poisson dips of the ageing lamp (steady state only, not while it is dying;
         * a sag dims to the ballast's floor, never below it) */
        if (e->phase == 1 && !e->die_ticks && s->sag_mean && s->sag_depth_q15) {
            if (!e->sag_left && s->now >= e->next_sag) {
                if (s->keep && tx_rand(&s->rng_c) >= s->keep) {   /* (DIVIDE below x1: the sag's candidate lost, its
                                                                    * successor waits) */
                    e->next_sag = s->now + fluo_exp(&s->rng_c, s->sag_mean) + 1u;
                } else {
                    int32_t tgt = (int32_t)(32768u - (uint32_t)(((int64_t)s->sag_depth_q15 * (int64_t)(750u + tx_rand_below(&s->rng_c, 301u))) / 1000));
                    if (tgt < e->pre_gain) tgt = e->pre_gain;
                    e->sag_left = fluo_exp(&s->rng_c, SAG_DUR_MS * TX_FS / 1000u) + 1u;
                    e->sag_target = tgt;
                    e->next_sag = s->now + e->sag_left + fluo_exp(&s->rng_c, s->sag_mean) + 1u;
                }
            }
            if (e->sag_left) {
                e->sag_left = (e->sag_left >= n) ? e->sag_left - n : 0u;
                if (!e->sag_left) e->sag_target = 32768;   /* the recovery */
            }
        }
        {   /* the sag gain follows its target (~8 blocks ~50 ms; +1 toward it: never stalls) */
            int32_t d = e->sag_target - e->sag_gain;
            e->sag_gain += (d >> 3) + (d > 0 ? 1 : (d < 0 ? -1 : 0));
            if (e->sag_gain > 32768) e->sag_gain = 32768;
            if (e->sag_gain < 0) e->sag_gain = 0;
        }

        /* the fault machine (FAULT): the failing lamp flickers out while lit (the dips to the floor, each
         * ending in a flare), then falls to the dark where the starter's attempts run */
        if (e->phase == 1 && s->fail_mean && !e->die_ticks) {
            if (!e->next_fail) {   /* a knob moved onto a lit lamp: schedule its first fault */
                e->next_fail = s->now + fluo_exp(&s->rng_flt, s->fail_mean) + 1u;
            } else if (s->now >= e->next_fail) {
                if (s->keep && tx_rand(&s->rng_flt) >= s->keep) {   /* (DIVIDE below x1: the fault's candidate lost,
                                                                      * its successor waits) */
                    e->next_fail = s->now + fluo_exp(&s->rng_flt, s->fail_mean) + 1u;
                } else {
                    e->die_ticks = (uint8_t)(DIE_DIPS_MIN + tx_rand_below(&s->rng_flt, DIE_DIPS_SPAN));   /* 2 .. 4 */
                    e->dip_down = 1;
                    e->die_target = e->pre_gain;
                    e->die_gain = 32768;
                    e->die_left = die_draw(s);
                    e->next_fail = 0u;
                }
            }
        }

        /* the scheduled surges due in this block (the attempt's clicks, the strike's cascade) */
        while (e->surge_i < e->surge_n && e->surge_t[e->surge_i] < s->now + n) {
            unsigned si = e->surge_i;
            fire_surge(s, e, e->surge_idx[si], e->surge_d[si]);
            if (e->attempt && si + 1u < e->surge_n)
                fire_hiss(s, e, 0u, HISS_FACT, HISS_MS_LO, HISS_MS_HI);   /* the gas between the clicks */
            e->surge_i++;
            s->total++;
            s->last_events++;
            if (e->attempt && e->surge_i == e->surge_n) {
                /* the last click fired: the roll */
                e->attempt = 0;
                if (!s->fail_mean || tx_rand_below(&s->rng_flt, 254u) >= (uint32_t)s->p[P_FAULT])
                    strike(s, e);      /* the arc catches: the cascade + the breakdown + the working level */
                else
                    schedule_attempt(s, e, s->now);   /* the attempt failed: the starter cools and tries again */
            }
        }

        /* the steady-state bzzt: a sound lamp's sporadic surge (FLICKER's rate) */
        if (e->phase == 1 && !e->die_ticks && !e->attempt && s->bzzt_mean && s->now >= e->next_bzzt) {
            if (s->keep && tx_rand(&s->rng_f) >= s->keep) {   /* (DIVIDE below x1: the surge's candidate lost, its
                                                                * successor waits) */
                e->next_bzzt = s->now + fluo_exp(&s->rng_f, s->bzzt_mean) + 1u;
            } else {
                fire_surge(s, e, tx_rand_below(&s->rng_f, 3u), 1u + tx_rand_below(&s->rng_f, 3u));   /* P ∈ {2,3,4}, 1..3 */
                e->next_bzzt = s->now + fluo_exp(&s->rng_f, s->bzzt_mean) + 1u;
                s->total++;
                s->last_events++;
            }
        }

        /* the block's amps (control rate: 64-bit products) */
        {
            int32_t wf = (int32_t)(((int64_t)e->walk * (int64_t)s->depth_q15) >> 15);   /* the walk in its depth units */
            int32_t gf = 32768 + wf;
            int32_t flick, A_l;
            if (gf < 0) gf = 0;
            flick = (int32_t)(((int64_t)(uint32_t)e->sag_gain * (uint32_t)gf) >> 15);
            A_l = (int32_t)(((int64_t)(uint32_t)e->A * (uint32_t)s->level) >> 15);
            {
                int32_t base = (int32_t)(((int64_t)(uint32_t)A_l * (uint32_t)flick) >> 15);
                if (e->phase == 0)
                    base = (int32_t)(((int64_t)(uint32_t)base * (uint32_t)e->pre_gain) >> 15);   /* the ballast's floor */
                else if (e->die_gain != 32768)
                    base = (int32_t)(((int64_t)(uint32_t)base * (uint32_t)e->die_gain) >> 15);   /* the dying flicker */
                e->ampL3 = base;                              /* the strongest line: the top */
                e->ampL2 = (int32_t)(((int64_t)(uint32_t)base * (uint32_t)s->fL2) >> 15);
                e->ampL5 = (int32_t)(((int64_t)(uint32_t)base * (uint32_t)s->fL5) >> 15);
                e->ampL6 = (int32_t)(((int64_t)(uint32_t)base * (uint32_t)s->fL6) >> 15);
                e->ampR = s->fR ? (int32_t)(((int64_t)(uint32_t)base * (uint32_t)s->fR) >> 15) : 0;
                if (e->surge_gain > 1024) {
                    /* the flash: the low lines surge (x2 .. x12) while the upper lines and the cluster stay
                     * put - the flash reads as low and the buzz opens as it decays */
                    uint32_t F = (uint32_t)e->surge_gain >> 10;
                    if (e->ding_fired) {
                        /* the ding: the glass struck at the surged low line's level (the reference's
                         * ~6.9 kHz tone: its amplitude ~ the surge's low lines, its decay ~10 ms) */
                        int32_t d = (int32_t)(((int64_t)e->ampL3 * (int64_t)F * (int64_t)e->ding_fact) >> 15);
                        e->ding_fired = 0;
                        e->ding_amp = (d > 32767) ? 32767 : d;
                        e->phD = tx_rand(&s->rng_l);                /* the strike's phase is new */
                    }
                    e->ampL2 = (int32_t)(((int64_t)e->ampL2 * (int64_t)F) >> 0);
                    e->ampL3 = (int32_t)(((int64_t)e->ampL3 * (int64_t)F) >> 0);
                    e->surge_gain = (int32_t)(((uint64_t)(uint32_t)e->surge_gain * e->surge_decay) >> 16);
                    if (e->surge_gain <= 1024) e->surge_gain = 0;   /* gone: the peak was in the first block */
                }
            }
        }
    }

    /* the lamps' voices (the buzz's 5 lines + the ringing ding; 32-bit products per sample) */
    for (i = 0; i < NS; i++) {
        fluo_lamp_t *e = &s->l[i];
        if ((!e->lit && !e->off_left) || !e->ampL3) continue;
        for (j = 0; j < n; j++) {                     /* the amps are Q15 gains over the Q23 mix (the pulse core's
                                                          (shape x amp) >> 7 convention: unity Q15 = 0 dBFS) */
            buf[j] += (e->ampL2 * tx_sin_q15(e->phL2)) >> 7;
            e->phL2 += e->incL2;
            buf[j] += (e->ampL3 * tx_sin_q15(e->phL3)) >> 7;
            e->phL3 += e->incL3;
            buf[j] += (e->ampL5 * tx_sin_q15(e->phL5)) >> 7;
            e->phL5 += e->incL5;
            buf[j] += (e->ampL6 * tx_sin_q15(e->phL6)) >> 7;
            e->phL6 += e->incL6;
            buf[j] += (e->ampR * tx_sin_q15(e->phR)) >> 7;
            e->phR += e->incR;
            if (e->ding_amp > 0) {
                /* the glass's ding: the surge's struck tone (the reference's ~6.9 kHz resonance, ringing
                 * out for ~20 ms; the +1 so it always reaches exact zero) */
                buf[j] += (e->ding_amp * tx_sin_q15(e->phD)) >> 7;
                e->phD += e->incD;
                e->ding_amp -= (e->ding_amp >> 10) + 1;
                if (e->ding_amp < 0) e->ding_amp = 0;
            }
            if (!e->lit) {   /* the power-off tail: the inductor's discharge (per sample; the +1 reaches zero) */
                e->ampL2 -= (e->ampL2 >> 12) + 1;
                e->ampL3 -= (e->ampL3 >> 12) + 1;
                e->ampL5 -= (e->ampL5 >> 12) + 1;
                e->ampL6 -= (e->ampL6 >> 12) + 1;
                e->ampR -= (e->ampR >> 12) + 1;
            }
        }
        if (!e->lit) {
            e->off_left = (e->off_left >= n) ? e->off_left - n : 0u;
            if (!e->off_left) e->ampL2 = e->ampL3 = e->ampL5 = e->ampL6 = e->ampR = 0;
        }
    }

    tx_pulses_add(&s->pulses, buf, n);
    tx_vary_block(&s->vy, buf, n);
    tx_trim(buf, n, OUT_TRIM);
    for (j = 0; j < n; j++) mix[j] += buf[j];
    s->now += n;
    s->quiet = (uint8_t)(!any && !tx_pulses_active(&s->pulses));
}

static void fluor_stats(const void *st, tx_stats_t *o)
{
    const fluor_t *s = (const fluor_t *)st;
    o->particles = (uint16_t)lit_count(s);
    o->limit = s->limit;
    o->events = s->last_events;
    o->dropped = s->last_dropped;
    o->steals = 0;
    o->total = s->total;
    o->quiet = s->quiet;
}

/* the worst case: every lamp at full level with the max ring and brightness, the deepest flicker and the
 * densest surge / sag / fault activity (AGE full: the longest preheats and the most clicks; FAULT full: the
 * fastest deaths and the failed re-strikes) */
static const char SCENE_MAX[] =
    TX_TEXT("0 particles 8\n0 param AGE 127\n0 param FLICKER 127\n0 param RING 127\n0 param HARMONICS 127\n0 param FAULT 127\n"
    "0 on 53 127\n0 on 57 127\n0 on 60 127\n0 on 64 127\n0 on 67 127\n0 on 71 127\n0 on 74 127\n0 on 79 127\n"
    "3000 off 53\n3000 off 57\n3000 off 60\n3000 off 64\n3000 off 67\n3000 off 71\n3000 off 74\n3000 off 79\n"
    "4000 end\n");

const tx_engine_t tx_eng_fluor = {
    "fluor", TX_TEXT("Fluorescent lamp"), NP, PARAMS, NS, NS, TX_STATE_SIZE(fluor_t), SCENE_MAX,
    fluor_init, fluor_key, fluor_param, fluor_render, fluor_stats,
};

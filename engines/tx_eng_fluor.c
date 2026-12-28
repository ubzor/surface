/* SPDX-License-Identifier: GPL-3.0-only */
/* Textura Fluor: a fluorescent tube with a magnetic (inductor) ballast and a starter — a key switches a
 * lamp on; each lamp hums at its own frequency, flickers chaotically and clicks its starter at ignition.
 *
 * A key press switches one lamp on (up to NS = 8 at once; a press beyond the PARTICLES limit is dropped);
 * a held key keeps the lamp lit; release is a power cut — the hum stops at once, no tail (no power, no
 * sound). Idle is exact digital zero (the lamps are off).
 *   hum      the ballast's magnetic core saturates near double the mains frequency, so the lamp buzzes at
 *            100 Hz (50 Hz mains) or 200 Hz (quadruple): the key's note IS the hum's frequency,
 *            F3 = 100 Hz .. G5 = 200 Hz (x2 over the whole key range). The saturated core flattens the
 *            current, so the hum carries its even harmonics (HARMONICS) and, in aged ballasts, a high
 *            cluster of them — the "ringing peak": one tone per lamp at f0 x N (N per-lamp log-uniform
 *            8 .. 66, so 0.8 .. 13.2 kHz at f0 = 100..200 Hz; RING sets its level — the references carry
 *            it ~25 dB under the hum, at harmonics 64-66 of 200 Hz: the measured 12.8-13.2 kHz cluster).
 *   ignition the starter's bimetal preheats while the ballast already hums (at a per-lamp -15 .. 0 dB:
 *            one reference's ballast hums full, the other's is quiet) for an AGE-dependent time
 *            (60 ms .. 1 s, exponential); then the starter clicks (the contact snap: an N-wave ~3.4 kHz
 *            cycle, the geiger's strike shape) — 1 .. 5 clicks, the count aging with AGE, ~25 ms apart —
 *            and the last click brings the lamp to full level: the tube's strike is the "tresk" — a
 *            40 .. 200 ms burst (mean ~100 ms) in which the ballast's whole sound (hum, harmonics, the
 *            high cluster's "zing") runs x4 (the references' ignition episode: RMS up to ~12 dB over
 *            the hum).
 *   flicker  the chaotic glow: a per-lamp slow random gain walk (Ornstein-Uhlenbeck, ~370 ms time
 *            constant; FLICKER sets its depth, 0 .. +-50 %) plus Poisson sags — the lamp dims
 *            (20-300 ms, the depth from FLICKER + AGE up to full blackout) and recovers in ~50 ms; a lamp
 *            that sags to zero re-strikes with a click when it comes back (the dying lamp).
 * The character was measured from two reference lamps (3 s recordings, notes stay private): one hums 200 Hz
 * (its 400 Hz second -7 dB under, the 12.8-13.2 kHz cluster -25 dB under) and buzzes from the first
 * sample; the other hums 245 Hz, stays quiet while the starter works, and clicks ring lower (~1.5 kHz).
 * Both steady states wander +-20-30 % slowly. Integers only: 32-bit phases (2^32 = one cycle), Q15
 * amplitudes recomputed per block (64-bit products at control rate); per sample 4 sine lookups and
 * 32-bit products per lamp. ~2 KB of state. */
#include "tx_engine.h"
#include "tx_core_trim.h"
#include "tx_core_pulse.h"
#include "tx_core_vary.h"

#define OUT_TRIM 5413              /* output gain, Q12 (+2.4 dB): the median hold (five seeds, the strike's burst included) on the -26 LUFS
                                   * loudness target (VARY's press spread +-2.5 LU around it); calibrated by render */

/* no two presses alike (tx_core_vary.h): each lamp its own level and its own hum-to-ring balance (tenths of a dB) */
#define VARY_LO -60                /* the press's level: -6 .. +2 dB between the lamps (aging, distance) */
#define VARY_HI 20
#define VARY_TILT 50               /* +-5 dB between the hum and the ring (one ballast rings louder than another) */
#define VARY_DRIFT 20              /* +-2 dB of slow wander (the lamp's glow wanders, the references' +-20-30 % RMS) */
#define VARY_SPLIT 3               /* the split's pole: ~0.93 kHz (the hum below, the ring above) */

#define NS 8u                      /* lamps at once */
#define MAX_CLICKS 5u              /* starter clicks per ignition (the max at AGE 127) */
#define CLICK_L2 (13 << 16)        /* a click's amplitude: 2^13 Q15 (-6 dBFS at LEVEL 100: the starter's snap is the */
                                   /* loudest part of the ignition, like the references' clicks are over the quiet hum) */
#define CLICK_DUR 13u              /* the snap's length, samples: one N-wave cycle at fs / 13 (~3.4 kHz) */
#define CLICK_GAP_MS 25u           /* the starter clicks' mean spacing within a burst (ms) */
#define CLICK_GAP_MIN_MS 10u       /* (the bimetal cannot re-seat faster than this) */
#define SAG_DUR_MS 100u            /* a sag's mean length (ms), exponential */
#define BURST_MEAN_MS 100u         /* the ignition burst's mean length (ms), exponential: the references' 80-105 ms episode */
#define BURST_MIN_MS 40u           /* the burst length clamped (never an instant blip, never a sustained overdrive) */
#define BURST_MAX_MS 200u
#define BURST_L2 (2 << 16)         /* the burst's gain: x4 (the references' burst RMS ~12 dB over the hum), x +-3 dB per strike */
#define INC100 9739155u            /* round(2^32 x 100 Hz / 44100): the 100 Hz hum's phase increment */
#define PRE_LO 5827                /* the preheat hum's gain Q15 at -15 dB (the quiet ballast) */
#define PRE_HI 32768               /* .. up to 0 dB (the ballast that hums full while the starter works) */
#define WALK_STEP 8192             /* the flicker walk's step, Q15 units (the walk's 1-sigma reaches ~80 % of its
                                    * +-full range, so the lamp really wanders over its depth; +-25 % per draw) */

/* 65536 x 2^((note - 53) / 52), notes 53 .. 79 (F3 = 100 Hz .. G5 = 200 Hz): F0_FRAC[k] = the fraction for note 53 + k */
static const uint32_t F0_FRAC[27] = {
    65536, 66415, 67307, 68210, 69125, 70053, 70993, 71945, 72911, 73889, 74881, 75886,
    76904, 77936, 78982, 80042, 81116, 82204, 83307, 84425, 85558, 86706, 87870, 89049,
    90244, 91455, 92682
};

enum { P_AGE, P_FLICKER, P_RING, P_HARMONICS, NP };

static const tx_param_t PARAMS[NP] = {
    {"AGE", 127, 64, TX_TEXT("lamp age: warm-up 60 ms .. 1 s (log), starter clicks 1 .. 5, sag rate 20 s .. 1.5 s; at the top the sags go to full dark with a re-strike click")},
    {"FLICKER", 127, 64, TX_TEXT("the chaotic glow: amplitude modulation 0 = steady .. +-50 % plus the sags' depth (the references' +-20-30 % around 64)")},
    {"RING", 127, 64, TX_TEXT("the high ringing peak (the ballast harmonics f0 x 8..66): off .. -14 dB under the hum (64 = the references' ~-25 dB)")},
    {"HARMONICS", 127, 64, TX_TEXT("the 2nd / 3rd harmonic balance: 0 = near-pure hum .. 127 = the buzzy saturated core (a reference's -7 dB second around 86)")},
};

typedef struct {
    uint8_t note;           /* the lamp's note (0 = empty) */
    uint8_t lit;            /* 1 = on (any phase) */
    uint8_t phase;          /* 0 = PREHEAT (the hum at pre_gain), 1 = STEADY (full level) */
    uint8_t n_clicks;       /* this ignition's starter clicks */
    uint8_t ci;             /* the next click index (they fire in order) */
    uint8_t pad;
    uint32_t inc0, inc2, inc3, incR;   /* phase increments (2^32 = one cycle) */
    uint32_t ph0, ph2, ph3, phR;       /* phases */
    uint32_t click_t[MAX_CLICKS];      /* the starter clicks' absolute sample times */
    uint32_t next_sag;                /* the next sag may start here (absolute sample time) */
    uint32_t sag_left;                /* samples left in the current sag (0 = not sagging) */
    int32_t A;                 /* the base hum amp Q15 (the press's velocity) */
    int32_t amp0, amp2, amp3, ampR;   /* the current amps (base x LEVEL x flicker x phase), per block */
    int32_t walk;              /* the flicker OU walk, Q15 fraction of the depth (+-full) */
    int32_t sag_gain;          /* the current sag gain Q15 (32768 = full) */
    int32_t sag_target;        /* the gain's target Q15 (32768 when not sagging; 0 = the blackout) */
    int32_t pre_gain;          /* the preheat hum's gain Q15 (the per-lamp draw, -15 .. 0 dB) */
    uint32_t burst_left;       /* samples left in the ignition burst (0 = none) */
    int32_t burst_gain;        /* the burst's gain (x2 .. x5, drawn per strike) */
} fluo_lamp_t;

typedef struct {
    tx_pulses_t clicks;         /* the starter click voices (8 slots; the oldest yields when full) */
    fluo_lamp_t l[NS];
    tx_rng_t rng_c;             /* the Poisson draws (preheat times, click gaps, sag times) */
    tx_rng_t rng_k;             /* the clicks' character (count, scatter, the preheat's level) */
    tx_rng_t rng_l;             /* the lamps' character (the ring's harmonic N) */
    tx_rng_t rng_f;             /* the flicker walks */
    int32_t buf[TX_BLOCK];      /* this instance's sum (no DC: the sines and the N-wave clicks all sum to zero) */
    uint32_t now;               /* the sample clock (wraps at 2^32; compared by unsigned difference) */
    uint32_t pre_mean;          /* AGE: the preheat's mean time, samples */
    uint32_t sag_mean;          /* AGE: the mean time between sags, samples (0 = never) */
    int32_t sag_depth_q15;      /* (FLICKER + AGE) / 2 x 50 % as a Q15 fraction (0 .. 32768) */
    int32_t depth_q15;          /* FLICKER: the walk's depth, Q15 (0 .. +-50 % = 0.5 x 32768) */
    int32_t ring_l2;            /* RING: the ring's level vs the hum, log2 Q16 (negative; 0 = off) */
    int32_t harm_l2;            /* HARMONICS: the 2f0's level vs f0, log2 Q16 (negative) */
    int32_t level;              /* Q15 */
    tx_vary_t vy;               /* the per-lamp press character (level, the hum-to-ring tilt) and its slow drift */
    uint8_t p[NP], limit, quiet, koff;
    uint16_t last_events, last_dropped;
    uint32_t total;             /* clicks fired since init */
} fluor_t;

/* an exponential draw of mean mean (samples): -ln(u) x mean (event rate: 64-bit product) */
static uint32_t fluo_exp(fluor_t *s, uint32_t mean)
{
    uint32_t ln = (tx_neglog2_q12(tx_rand(&s->rng_c)) * TX_LN2_Q12) >> 12;   /* -ln u, Q12 (<= 22.2) */
    uint64_t d = ((uint64_t)ln * mean) >> 12;
    return d > 0x7FFFFFFFu ? 0x7FFFFFFFu : (uint32_t)d;
}

/* one starter click (the contact snap) at offset samples into the coming block (or a later one) */
static void fire_click(fluor_t *s, uint32_t off)
{
    int32_t amp_l2 = CLICK_L2 + (int32_t)(((int64_t)(32768) * tx_rand_s15(&s->rng_k)) >> 15);   /* +-3 dB scatter */
    int32_t a;
    if (amp_l2 > (15 << 16)) amp_l2 = 15 << 16;
    a = (int32_t)(((uint64_t)tx_exp2(amp_l2) * (uint32_t)s->level) >> 15);   /* per event: 64-bit product */
    if (!a) return;
    tx_pulse_start(&s->clicks, TX_PULSE_SHAPE_NWAVE, CLICK_DUR, a, off);
    s->total++;
    s->last_events++;
}

/* the strike's burst: the ballast's energy dump when the tube strikes (the references' ignition episode,
 * RMS up to ~12 dB over the hum, the high cluster's "zing" riding on it). Gain x2 .. x5, length exponential. */
static void start_burst(fluor_t *s, fluo_lamp_t *e)
{
    int32_t l2 = BURST_L2 + tx_rand_s15(&s->rng_k);          /* +-3 dB per strike (Q16, the clicks' pattern) */
    uint32_t d = fluo_exp(s, BURST_MEAN_MS * TX_FS / 1000u);
    e->burst_gain = (int32_t)tx_exp2(l2);
    if (d < (BURST_MIN_MS * TX_FS / 1000u)) d = BURST_MIN_MS * TX_FS / 1000u;
    if (d > (BURST_MAX_MS * TX_FS / 1000u)) d = BURST_MAX_MS * TX_FS / 1000u;
    e->burst_left = d;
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
    case P_FLICKER: recompute_depths(s); break;
    case P_RING:                                       /* the ring's level vs the hum: -36 dB (v = 1) .. -14 dB (v = 127) */
        s->ring_l2 = v ? (int32_t)(-36 + (int32_t)v * 22 / 127) * 10885 : 0;
        break;
    case P_HARMONICS:                                  /* the 2f0's level: -24 dB (v = 0) .. 0 dB (v = 127) */
        s->harm_l2 = (int32_t)(-24 + (int32_t)v * 24 / 127) * 10885;
        break;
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
    tx_pulses_init(&s->clicks);
    tx_rng_seed(&s->rng_c, seed);
    tx_rng_seed(&s->rng_k, seed ^ 0x5E155Eu);
    tx_rng_seed(&s->rng_l, seed ^ 0x1E5E15u);
    tx_rng_seed(&s->rng_f, seed ^ 0x4F155Eu);
    for (i = 0; i < NP; i++) set_param(s, i, PARAMS[i].def);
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
    e->burst_left = 0;
    e->amp0 = e->amp2 = e->amp3 = e->ampR = 0;
}

static void fluor_key(void *st, uint8_t note, uint8_t vel, uint8_t on)
{
    fluor_t *s = (fluor_t *)st;
    unsigned i, pick = NS;
    fluo_lamp_t *e;
    if (!on) {
        for (i = 0; i < NS; i++)
            if (s->l[i].lit && s->l[i].note == note) lamp_off(s, i);   /* the power cut: off at once, no tail */
        return;
    }
    if (!vel) vel = 1;
    tx_vary_press(&s->vy);            /* a new press character (level, the hum-to-ring tilt) */
    for (i = 0; i < NS && pick == NS; i++)             /* the same key again, else nothing */
        if (s->l[i].lit && s->l[i].note == note) pick = i;
    if (pick != NS && s->l[pick].lit) {                /* already lit: it keeps its ignition (no re-strike) */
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
    e->A = (int32_t)vel * 23;                           /* Q15: vel 100 = the hum's peak at -23 dBFS (the hold's
                                                          * loudness target -26 LUFS; the lamp is a quiet sound) */
    {   /* f0 = 100 Hz x 2^((note - 53) / 52): F3 = 100 Hz .. G5 = 200 Hz (the ends clamp the keybed) */
        int32_t d = (int32_t)note - 53;
        unsigned k = (d < 0) ? 0u : ((unsigned)d > 26u ? 26u : (unsigned)d);
        e->inc0 = (uint32_t)(((uint64_t)INC100 * F0_FRAC[k]) >> 16);   /* event rate: 64-bit product */
        e->inc2 = e->inc0 << 1;
        e->inc3 = e->inc0 * 3u;
        {   /* the ring: f0 x N, N per-lamp log-uniform 8 .. 66 (0.8 .. 13.2 kHz at f0 = 100..200 Hz) */
            uint32_t l2 = (3u << 16) + (((uint32_t)tx_rand_below(&s->rng_l, 256u) * 199517u) >> 8);
            e->incR = e->inc0 * tx_exp2((int32_t)l2);
        }
    }
    e->ph0 = e->ph2 = e->ph3 = e->phR = tx_rand(&s->rng_l);    /* random phases at switch-on (no two lamps in phase) */
    e->pre_gain = PRE_LO + (int32_t)tx_rand_below(&s->rng_k, (uint32_t)(PRE_HI - PRE_LO) + 1u);
    e->phase = 0;
    e->walk = 0;
    e->sag_gain = 32768; e->sag_target = 32768; e->sag_left = 0;
    e->burst_left = 0;
    {   /* the ignition: the preheat (an exponential wait), then the starter's clicks (Poisson gaps) */
        uint32_t base = s->now + s->koff;
        uint32_t t, maxc = 1u + s->p[P_AGE] / 31u;       /* 1 .. 5 clicks (AGE) */
        uint32_t n = 1u + tx_rand_below(&s->rng_k, maxc);
        unsigned c;
        s->koff = 0;
        t = base + fluo_exp(s, s->pre_mean) + 1u;
        for (c = 0; c < n; c++) {
            e->click_t[c] = t;
            if (c + 1 < n)
                t += fluo_exp(s, CLICK_GAP_MS * TX_FS / 1000u) + CLICK_GAP_MIN_MS * TX_FS / 1000u + 1u;
        }
        e->n_clicks = (uint8_t)n;
        e->ci = 0;
        e->next_sag = s->sag_mean ? base + fluo_exp(s, s->sag_mean) + 1u : 0x7FFFFFFFu;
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
    else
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

    /* the lamps' block decisions: the flicker walks, the sags, the starter clicks, the amps */
    s->last_events = 0;
    for (i = 0; i < NS; i++) {
        fluo_lamp_t *e = &s->l[i];
        if (!e->lit) continue;
        any = 1;

        /* the flicker OU walk (~64 blocks ~370 ms time constant; +1 toward zero: never stalls) */
        {
            int32_t w = e->walk;
            w += (int32_t)(((int64_t)tx_rand_s15(&s->rng_f) * WALK_STEP) >> 15);
            w -= (w >> 6) + (w > 0 ? 1 : (w < 0 ? -1 : 0));
            if (w > 32767) w = 32767;
            if (w < -32767) w = -32767;
            e->walk = w;
        }

        /* the sag machine: Poisson dips of the ageing lamp (steady state only) */
        if (e->phase == 1 && s->sag_mean && s->sag_depth_q15) {
            if (!e->sag_left && s->now >= e->next_sag) {
                uint32_t d = (uint32_t)(((int32_t)s->sag_depth_q15 * (int32_t)(750u + tx_rand_below(&s->rng_c, 301u))) / 1000);   /* 75 .. 105 % of the max depth (32-bit: <= 32768 x 1050) */
                e->sag_left = fluo_exp(s, SAG_DUR_MS * TX_FS / 1000u) + 1u;
                e->sag_target = (int32_t)(d >= 32768u ? 0 : (int32_t)(32768u - d));   /* 0 = the full blackout */
                e->next_sag = s->now + e->sag_left + fluo_exp(s, s->sag_mean) + 1u;
            }
            if (e->sag_left) {
                e->sag_left -= (e->sag_left >= n) ? n : e->sag_left;
                if (!e->sag_left) {
                    if (!e->sag_target) {   /* the blackout ends: the lamp re-strikes (the dying lamp) */
                        fire_click(s, 0u);
                        start_burst(s, e);
                    }
                    e->sag_target = 32768;
                }
            }
        }
        {   /* the sag gain follows its target (~8 blocks ~50 ms; +1 toward it: never stalls) */
            int32_t d = e->sag_target - e->sag_gain;
            e->sag_gain += (d >> 3) + (d > 0 ? 1 : (d < 0 ? -1 : 0));
            if (e->sag_gain > 32768) e->sag_gain = 32768;
            if (e->sag_gain < 0) e->sag_gain = 0;
        }

        /* the starter clicks due in this block (they fire at their own samples) */
        while (e->ci < e->n_clicks && e->click_t[e->ci] < s->now + n) {
            uint32_t off = (e->click_t[e->ci] >= s->now) ? e->click_t[e->ci] - s->now : 0u;
            fire_click(s, off);
            e->ci++;
        }
        if (e->n_clicks && e->ci == e->n_clicks && e->phase == 0) {
            e->phase = 1;   /* the last click fired: full level from here (the step rides the click) */
            start_burst(s, e);   /* the strike: the ballast's energy dump */
        }

        /* the block's amps (control rate: 64-bit products) */
        {
            int32_t wf = (int32_t)(((int64_t)e->walk * (int64_t)s->depth_q15) >> 15);   /* the walk in its depth units */
            int32_t gf = 32768 + wf;
            int32_t flick, A_l, a0;
            if (gf < 0) gf = 0;
            flick = (int32_t)(((int64_t)(uint32_t)e->sag_gain * (uint32_t)gf) >> 15);
            A_l = (int32_t)(((int64_t)(uint32_t)e->A * (uint32_t)s->level) >> 15);
            a0 = (int32_t)(((int64_t)(uint32_t)A_l * (uint32_t)flick) >> 15);
            if (e->phase == 0)
                a0 = (int32_t)(((int64_t)(uint32_t)a0 * (uint32_t)e->pre_gain) >> 15);   /* the preheat's hum level */
            if (e->burst_left) {
                a0 *= e->burst_gain;   /* the strike's burst: the lamp's whole sound surges (a0 <= ~15.3K x 5: 32-bit) */
                e->burst_left = (e->burst_left >= n) ? e->burst_left - n : 0u;
            }
            e->amp0 = a0;
            if (a0) {
                e->amp2 = (int32_t)(((int64_t)(uint32_t)a0 * (uint32_t)tx_exp2(s->harm_l2 + (15 << 16))) >> 15);
                {   /* the 3f0 = the 2f0 - 10 dB (-36 dB floor) */
                    int32_t h3 = s->harm_l2 - 108853;
                    if (h3 < -391871) h3 = -391871;
                    e->amp3 = (int32_t)(((int64_t)(uint32_t)a0 * (uint32_t)tx_exp2(h3 + (15 << 16))) >> 15);
                }
                e->ampR = s->ring_l2 ? (int32_t)(((int64_t)(uint32_t)a0 * (uint32_t)tx_exp2(s->ring_l2 + (15 << 16))) >> 15) : 0;
            } else
                e->amp2 = e->amp3 = e->ampR = 0;
        }
    }

    /* the lamps' voices (4 oscillators per lamp; 32-bit products per sample) */
    for (i = 0; i < NS; i++) {
        fluo_lamp_t *e = &s->l[i];
        if (!e->lit || !e->amp0) continue;
        for (j = 0; j < n; j++) {                     /* the amps are Q15 gains over the Q23 mix (the pulse core's
                                                          (shape x amp) >> 7 convention: unity Q15 = 0 dBFS) */
            buf[j] += (e->amp0 * tx_sin_q15(e->ph0)) >> 7;
            e->ph0 += e->inc0;
            buf[j] += (e->amp2 * tx_sin_q15(e->ph2)) >> 7;
            e->ph2 += e->inc2;
            buf[j] += (e->amp3 * tx_sin_q15(e->ph3)) >> 7;
            e->ph3 += e->inc3;
            buf[j] += (e->ampR * tx_sin_q15(e->phR)) >> 7;
            e->phR += e->incR;
        }
    }

    tx_pulses_add(&s->clicks, buf, n);
    tx_vary_block(&s->vy, buf, n);
    tx_trim(buf, n, OUT_TRIM);
    for (j = 0; j < n; j++) mix[j] += buf[j];
    s->now += n;
    s->quiet = (uint8_t)(!any && !tx_pulses_active(&s->clicks));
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

/* the worst case: every lamp at full level with all harmonics, the max ring, the deepest flicker and the
 * densest click / sag activity (AGE full: the longest preheats and the most clicks) */
static const char SCENE_MAX[] =
    TX_TEXT("0 particles 8\n0 param AGE 127\n0 param FLICKER 127\n0 param RING 127\n0 param HARMONICS 127\n"
    "0 on 53 127\n0 on 57 127\n0 on 60 127\n0 on 64 127\n0 on 67 127\n0 on 71 127\n0 on 74 127\n0 on 79 127\n"
    "3000 off 53\n3000 off 57\n3000 off 60\n3000 off 64\n3000 off 67\n3000 off 71\n3000 off 74\n3000 off 79\n"
    "4000 end\n");

const tx_engine_t tx_eng_fluor = {
    "fluor", TX_TEXT("Fluorescent lamp"), NP, PARAMS, NS, NS, TX_STATE_SIZE(fluor_t), SCENE_MAX,
    fluor_init, fluor_key, fluor_param, fluor_render, fluor_stats,
};

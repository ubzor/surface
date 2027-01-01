/* SPDX-License-Identifier: GPL-3.0-only */
/* Textura Geiger: a Geiger-Muller counter — keys place radioactive sources in one tube, each recorded
 * count a click.
 *
 * A key press places one source in the tube; a held key keeps it in: its counts are a Poisson process
 * at the source's activity (the gap times exponential: -ln(u) x 1 / R). Independent sources superpose —
 * a chord's observed rate is the sum of its sources' rates, as in a real counter. The tube has one dead
 * time: after every recorded count it is blind for DEAD, and a candidate inside the window is lost (a
 * non-paralyzable detector), so at high total rates the observed rate saturates,
 * R_obs = R / (1 + R x tau), and the crackle breaks into a slower, more regular pulse.
 *   rate     RATE sets the reference source's activity (C4 at medium velocity): 0.5 .. 60 counts /s; the
 *            key's note is a source's own activity (x2 per octave up, F3 .. G5 span x4.5); the press
 *            velocity is how close the source is held to the window (25 % .. 200 % of its rate — a
 *            counter gets faster, not louder, with more radiation). RATE is live: a source already in
 *            the tube follows the change (its mean gap rescales), so a held lane's counter answers the
 *            knob (the FM-1's white keys, through the landscape's quick map) as it is turned.
 *   click    each recorded count fires the counter's clicker: the armature's strike (a short bipolar
 *            transient peaking at ~3.4 kHz, zero DC — the "snap"; its length wanders +-1 sample across
 *            clicks, so the snap's pitch +-~8 %) over a short broadband onset (the CLICK-shape transient at
 *            ~-14.5 dB: the sampled click's attack is a noise burst, not one tone), and on ~8 % of the
 *            strikes the armature's mechanical bounce ~2 ms later (-18 dB). Plus the body it excites — the
 *            clicker's ~2.7 kHz ring (decaying in ~3 ms) and a close ~2.35 kHz overtone decaying slower (~5 ms,
 *            quiet: at dense rates its tail would be the bed, not the click), and the counter's ~420 Hz
 *            cabinet mode (decaying in ~30 ms), the modes measured from a reference counter. The cabinet is
 *            one shared oscillator every strike kicks at its own sample (the SVF resonator, unity peak gain,
 *            cannot be driven audibly by a broadband strike; kicking it at the block's start would make the
 *            low mode ring up to a block before the click — a pre-echo); the block's kicks wait in a small
 *            queue, each on its strike's own sample (a lumped per-block kick pumped the low end at dense
 *            rates); at high rates its energy saturates and the cabinet rings on. The pulse-height
 *            statistics are +-SCATTER across clicks' level; TONE 0 = the dry electronics tick alone, up to
 *            the full clack at 127.
 *   drift    an unsealed source does not sit still: DRIFT lets the count rate wander on a slow
 *            mean-reverting walk (the knob's range, ~12 s time constant).
 *   flicker  above the RATE knob's middle each source drifts in and out of the window on a ~100 ms scale,
 *            on its own (several sources lull out of step — one source drifting, never the whole counter
 *            muting), like the reference counter's high-activity crackle: the dense phase (the rate as is,
 *            ~140 ms mean) and the lull (the rate down to x1/64 at full RATE: near-silent gaps, ~70 ms mean).
 *            Below the middle the source sits steady (the low-intensity click is unchanged). A press
 *            places the source in the window (the dense phase from there).
 * Release removes the source: the counting stops at once (a Geiger counter has no tail). Idle is exact
 * digital zero (the counter is off).
 * Integers only: the Poisson draws are -log2(u) (one table lookup) times the mean gap (64-bit, per
 * event); per sample just the pulse bank and, when TONE is up, the body's two resonators. ~2.6 KB of state. */
#include "tx_engine.h"
#include "tx_rate.h"
#include "tx_core_cloud.h"
#include "tx_core_trim.h"
#include "tx_core_noise.h"      /* the SVF body resonators (the noise core's file) */
#include "tx_core_pulse.h"

#define OUT_TRIM 17900              /* output gain, Q12 (+12.8 dB): hold (C4 held at the defaults) peak -12.4 dBFS at
                                     * LEVEL 100; the tap's peak -12.8, the max scene -4.7 (seed 1; the worst of 8 seeds
                                     * is -2.3: under the limiter's -2 dBFS target) */

#define CLICK_L2 (10 << 16)         /* a click's amplitude: 2^10 Q15; the strike (NWAVE's full-scale cycle) and the
                                     * ring it excites stay under OUT_TRIM's headroom (the max scene stays in the green) */
#define CLICK_DUR 13u               /* the strike's length, samples: one NWAVE cycle at fs / 13 (~3.4 kHz) — the
                                     * reference click's bipolar onset (zero DC; its "snap" sits over the ~2.7 kHz ring) */
#define CLICK_DUR_SPREAD 3u         /* the strike's length +-1 sample across clicks (12 .. 14): the snap's pitch
                                      * wanders +-~8 % (the pulse-height statistics vary the pulse, not just its height) */
#define ATK_DUR 12u                 /* the broadband onset's length, samples (~0.27 ms): the CLICK-shape transient
                                      * under the strike (the sampled click's attack is a short noise burst); at dense
                                      * rates a longer onset overlaps into a continuous carpet (rustle, not crackle) */
#define ATK_MIX_NUM 6u              /* the onset under the strike: x 6 / 32 (~-14.5 dB) */
#define CHATTER_Q16 5243u           /* the mechanical bounce's probability: ~8 % of strikes (5243 / 65536) */
#define BOUNCE_OFF_MS 2u            /* the bounce lands ~2 ms after the strike (the armature's rebound) */
#define CH_Q 8u                     /* the cabinet's pending kicks per block, each on its strike's own sample */
#define NSRC 8u                     /* sources in the tube at once */
#define TONE_HZ 2663u               /* the clicker's body resonance (the reference click's dominant mode) */
#define TONE_Q 10u                  /* the ring decays to -20 dB in ~3 ms */
#define TONE2_HZ 2350u              /* the second body mode: close to the ring, but decaying ~3x slower (the
                                      * reference click is a pair of near modes with unlike decay, not one tone) */
#define TONE2_Q 16u                 /* the overtone's -20 dB in ~5 ms: at dense rates a slower decay persists between
                                      * the clicks as a band-limited bed (a foamy noise floor at ~2.35 kHz) */
#define CH_INC 40893884u            /* the cabinet oscillator's phase increment per sample (2^32 = full cycle, 420 Hz) */
#define CH_DECAY16 65422u           /* e^(-1/573) Q16: the cabinet's ~13 ms time constant (-20 dB in ~30 ms, the reference) */
#define CH_MAX (1 << 14)            /* the cabinet's saturation (Q23): one strike's kick (a << 5) saturates it, so the
                                      * body is the reference's (the crackle carries ~8 % of its energy in 250 .. 500 Hz);
                                      * at high rates the strikes' energy pins it at the cap (a constant 420 Hz bed that
                                      * eats the clicks' contrast), so the cap stays 6 dB under a single strike's kick */
#define FLICK_ON_MS 140u           /* the flicker's dense phase, mean length (ms): the source in the window */
#define FLICK_OFF_MS 70u           /* the flicker's lull, mean length (ms): the source out of the window */
#define FLICK_DEPTH_OCT 6u         /* the lull's depth at full RATE: the count rate x1/64 (near-silent gaps) */

enum { P_RATE, P_TONE, P_DEAD, P_SCATTER, P_DRIFT, NP };

static const tx_param_t PARAMS[NP] = {
    {"RATE", 127, 64, TX_TEXT("the reference source's count rate (C4, medium velocity), live for the sources in the tube: 0.5 .. 60 /s (log; keys x2 per octave up)")},
    {"TONE", 127, 127, TX_TEXT("the counter's body: 0 = the dry electronics tick .. 127 = the full clack (the strike over the ~2.7 kHz ring and the ~420 Hz cabinet)")},
    {"DEAD", 127, 0, TX_TEXT("tube dead time: off .. 20 ms (log); at high rates candidates inside the window are lost, the total rate saturates at 1 / tau")},
    {"SCATTER", 127, 24, TX_TEXT("click-to-click level spread (the pulse-height statistics): 0 .. +-6 dB")},
    {"DRIFT", 127, 40, TX_TEXT("the unsealed source: the count rate wanders, 0 = steady .. +-50 % over ~12 s")},
};

typedef struct {
    uint32_t next;         /* absolute sample time of the next candidate count (wraps at 2^32) */
    uint32_t mean;         /* mean gap between candidates, samples */
    uint32_t flick_left;   /* samples left in this source's window phase (it wanders in and out of the window on
                            * its own, out of step with the other sources) */
    uint8_t note, held, flick_on;   /* flick_on = 1: this source in the window (the dense phase) */
    uint8_t pad;
} geig_src_t;

typedef struct {
    tx_pulses_t clicks;         /* the click voices (8 slots): strikes count against PARTICLES; the tails (the
                                 * onset, the bounce) ride along and are stolen when the bank is full */
    tx_svf_t body;              /* the counter's body: the ~2.7 kHz ring (TONE) */
    tx_svf_t body2;             /* the close ~2.35 kHz overtone, slower decay (the reference click's near mode) */
    tx_dcblock_t hp;            /* the sum passes a DC blocker before the mix (the strike is one-sided) */
    geig_src_t src[NSRC];
    tx_rng_t rng_p;             /* the Poisson draws (the gap times) */
    tx_rng_t rng_s;             /* the clicks' character (the scatter, the lengths, the bounce) */
    tx_rng_t rng_d;             /* the DRIFT walk */
    tx_rng_t rng_f;             /* the flicker's phase lengths */
    int32_t buf[TX_BLOCK];      /* this instance's sum, before the DC blocker */
    int32_t dry[TX_BLOCK];      /* the raw strikes: the body's drive when TONE is up */
    uint32_t now;               /* the sample clock (wraps; compared by unsigned difference) */
    uint32_t dead_until;        /* the tube's dead window ends here (absolute sample time) */
    uint32_t rate_base_q8;      /* RATE: the reference source's rate, Q8 events/s */
    int32_t flick_gap_l2;       /* the lull's depth, log2 Q16 (mean-gap multiplier when out; follows RATE; 0 = steady) */
    uint32_t tau;               /* DEAD: samples of dead time (0 = off) */
    int32_t tone_wet;           /* Q15: the body's resonance gain (0 = the dry strike alone) */
    int32_t body_f, body_q;     /* the body's coefficients (Q14) */
    int32_t body2_f, body2_q;   /* the overtone's coefficients (Q14) */
    uint32_t ch_phase;          /* the cabinet oscillator's phase (2^32 = full cycle) */
    int32_t ch_amp;             /* the cabinet's amplitude (Q23; decays on its own) */
    int32_t ch_q_kick[CH_Q];    /* the kicks waiting for their strike's sample (Q23) */
    uint16_t ch_q_off[CH_Q];    /* each waiting kick's strike's sample in the block, +1 (0 = empty) */
    uint8_t ch_q_n;             /* the pending kicks */
    uint32_t keep;              /* DIVIDE below x1 (TX_PID_RATE): a candidate count kept with this chance (Q32; a
                                 * thinned Poisson stream stays Poisson at the slower rate). 0: x1 */
    uint32_t sacc;              /* (DIVIDE below x1: the DRIFT walk's carry, tx_slow_tick) */
    uint32_t str_end[8];        /* the launched strikes' end times (absolute samples): PARTICLES counts the
                                  * strikes sounding at once — the tails (the onset, the bounce) ride the bank
                                  * for free, stolen when the bank is full (their loss is inaudible) */
    uint8_t str_i;              /* the next str_end slot (round-robin) */
    int32_t scatter_q16;        /* the scatter's range, log2 Q16 (0 .. +-1 octave) */
    int32_t drift_w, drift_max, drift_step;   /* the DRIFT walk now and its range, log2 Q16 */
    int32_t level;              /* Q15 */
    uint8_t p[NP], limit, quiet, em_rr, koff;
    uint16_t last_events, last_dropped;
    uint32_t total;             /* counts recorded since init */
    uint32_t lost, denied;      /* candidates lost to the dead time; clicks denied by the limit (since init) */
} geiger_t;

/* an exponential draw of mean mean (samples): -ln(u) x mean (event rate: 64-bit product) */
static uint32_t geig_exp(geiger_t *s, uint32_t mean)
{
    uint32_t ln = (tx_neglog2_q12(tx_rand(&s->rng_p)) * TX_LN2_Q12) >> 12;   /* -ln u, Q12 (<= 22.2) */
    uint64_t d = ((uint64_t)ln * mean) >> 12;
    return d > 0x7FFFFFFFu ? 0x7FFFFFFFu : (uint32_t)d;
}

/* DRIFT: the count rate's slow mean-reverting walk (log2 Q16, ~12 s time constant; the knob sets its range) */
static void drift_block(geiger_t *s)
{
    int32_t x = s->drift_w;
    x += (int32_t)(((int64_t)tx_rand_s15(&s->rng_d) * (uint32_t)s->drift_step) >> 15);
    x -= (x >> 11) + (x > 0 ? 1 : (x < 0 ? -1 : 0));      /* at least one toward zero: never stalls */
    if (x > s->drift_max) x = s->drift_max;
    if (x < -s->drift_max) x = -s->drift_max;
    s->drift_w = x;
}

/* FLICKER: each source's position in the window wanders on a ~100 ms scale, on its own (the reference
 * counter's high-activity crackle: dense phases and near-silent lulls). Dense phase: the count rate as is.
 * Lull: the mean gap x 2^(flick_gap_l2 / 2^16) (x64 at full RATE: the source out of the window). The phase
 * lengths are exponential draws; on a phase change the source re-draws its pending candidate at the new
 * phase's rate (a lull-drawn gap would otherwise linger into the next dense phase). The phases are
 * independent across sources: several sources lull out of step, never the whole counter at once (a shared
 * phase sounded like a gate on dense chords). */
static void flick_block(geiger_t *s, unsigned n)
{
    unsigned i;
    for (i = 0; i < NSRC; i++) {
        geig_src_t *e = &s->src[i];
        if (!e->held) continue;
        if (e->flick_left >= n) { e->flick_left -= n; continue; }
        e->flick_on = (uint8_t)!e->flick_on;
        {
            uint32_t mean = (e->flick_on ? FLICK_ON_MS : FLICK_OFF_MS) * TX_FS / 1000u;   /* samples */
            uint32_t ln = (tx_neglog2_q12(tx_rand(&s->rng_f)) * TX_LN2_Q12) >> 12;        /* -ln u, Q12 */
            e->flick_left = (uint32_t)(((uint64_t)ln * mean) >> 12) + 1u;
        }
        if (!s->flick_gap_l2) continue;                   /* depth 0: both phases alike (the source sits steady) */
        e->next = s->now + geig_exp(s, e->flick_on ? e->mean
                          : (uint32_t)(((uint64_t)e->mean * tx_exp2((16 << 16) + s->flick_gap_l2)) >> 16));
    }
}

/* one recorded count -> a click voice (or denied when PARTICLES strikes are already sounding): the strike
 * (a bipolar NWAVE cycle, its length +-1 sample across clicks: the snap's pitch wanders +-~8 %) over the
 * broadband onset (the CLICK-shape transient at ~-14.5 dB), and on ~8 % of the strikes the armature's
 * mechanical bounce ~2 ms later (-18 dB). The strike counts against PARTICLES while it sounds; the onset
 * and the bounce ride the pulse bank for free (when the bank is full the core steals the oldest pulse —
 * an onset's or a bounce's tail: inaudible; a denied strike would be a hole in the crackle). The strike's
 * cabinet kick waits in the queue for its strike's own sample (never before it, no low pre-echo; the
 * block's kicks land on their own samples, not lumped at the first strike's) */
static void fire_click(geiger_t *s, uint32_t off)
{
    int32_t amp_l2, a, a_atk;
    uint32_t dur, t;
    unsigned k, sounding = 0;
    amp_l2 = CLICK_L2 + (int32_t)(((int64_t)s->scatter_q16 * tx_rand_s15(&s->rng_s)) >> 15);
    if (amp_l2 > (15 << 16)) amp_l2 = 15 << 16;
    a = (int32_t)(((uint64_t)tx_exp2(amp_l2) * (uint32_t)s->level) >> 15);   /* per event: 64-bit product */
    if (!a) return;
    dur = CLICK_DUR + tx_rand_below(&s->rng_s, CLICK_DUR_SPREAD) - 1u;       /* the snap's pitch wanders +-~8 % */
    t = s->now + off;
    for (k = 0; k < 8u; k++) if (s->str_end[k] > t) sounding++;             /* PARTICLES: strikes at once */
    if (sounding >= s->limit) { s->denied++; return; }
    s->str_end[s->str_i] = t + dur;
    if (++s->str_i == 8u) s->str_i = 0;
    tx_pulse_start(&s->clicks, TX_PULSE_SHAPE_NWAVE, dur, a, off);           /* the strike: a bipolar ~3.4 kHz cycle */
    a_atk = (a * ATK_MIX_NUM) >> 5;                                          /* the onset: ~-14.5 dB under the strike */
    if (a_atk) tx_pulse_start(&s->clicks, TX_PULSE_SHAPE_CLICK, ATK_DUR, a_atk, off);
    if ((int32_t)(tx_rand(&s->rng_s) >> 16) < (int32_t)CHATTER_Q16)          /* the mechanical bounce */
        tx_pulse_start(&s->clicks, TX_PULSE_SHAPE_NWAVE, dur, (a * 4) >> 5,
                       (uint32_t)off + (BOUNCE_OFF_MS * TX_FS) / 1000u);
    if (s->tone_wet) {                           /* the cabinet: each strike's kick waits for its own sample */
        if (s->ch_q_n < CH_Q) {
            s->ch_q_off[s->ch_q_n] = (uint16_t)(off + 1u);
            s->ch_q_kick[s->ch_q_n] = (int32_t)(a << 5);
            s->ch_q_n++;
        } else
            s->ch_q_kick[CH_Q - 1u] += (int32_t)(a << 5);   /* the queue full: the last entry's time (a corner) */
    }
    s->total++;
    s->last_events++;
}

static void set_param(geiger_t *s, unsigned id, unsigned v)
{
    if (id >= NP) return;
    if (v > PARAMS[id].max) v = PARAMS[id].max;
    s->p[id] = (uint8_t)v;
    switch (id) {
    case P_RATE: {
        uint32_t r8 = tx_knob_exp(v, 128u, 452650u);    /* 0.5 * 2^(6.907 v / 127) /s, Q8 */
        unsigned i;
        if (s->rate_base_q8)
            for (i = 0; i < NSRC; i++)                  /* live: the sources already in the tube follow the
            if (s->src[i].held)                         * reference rate (their mean gap, the rate's inverse) */
                s->src[i].mean = (uint32_t)(((uint64_t)s->src[i].mean * s->rate_base_q8) / r8);
        s->rate_base_q8 = r8;
        /* the flicker's depth follows RATE: below the knob's middle the source sits steady (the low-intensity
         * click is unchanged); at full RATE the lull is the count rate x1/64 (near-silent gaps, the reference's) */
        s->flick_gap_l2 = (int32_t)(v > 64u ? ((uint64_t)(v - 64u) * (FLICK_DEPTH_OCT * 65536u)) / 63u : 0u);
        break;
    }
    case P_TONE:
        s->tone_wet = (int32_t)v * 258u;                /* Q15: 0 .. ~full (the body's resonance gain) */
        break;
    case P_DEAD: s->tau = v ? tx_knob_exp(v, 4u, 510176u) : 0u; break;     /* samples: 0.09 .. 20 ms (log) */
    case P_SCATTER: s->scatter_q16 = (int32_t)v * 516u; break;            /* 0 .. +-1 octave (6 dB) */
    case P_DRIFT: s->drift_max = (int32_t)v * 304u; s->drift_step = s->drift_max / 16u; break;
    default: break;
    }
}

static void geiger_init(void *st, uint32_t seed)
{
    geiger_t *s = (geiger_t *)st;
    uint8_t *b = (uint8_t *)st;
    unsigned i;
    tx_zero(b, sizeof *s);
    tx_pulses_init(&s->clicks);
    tx_rng_seed(&s->rng_p, seed);
    tx_rng_seed(&s->rng_s, seed ^ 0x5E155Eu);
    tx_rng_seed(&s->rng_d, seed ^ 0x1E5E15u);
    tx_rng_seed(&s->rng_f, seed ^ 0x4F155Eu);
    s->body_f = tx_svf_coef(TONE_HZ);
    s->body_q = 16384 / TONE_Q;                           /* 1 / Q, Q14 */
    s->body2_f = tx_svf_coef(TONE2_HZ);
    s->body2_q = 16384 / TONE2_Q;
    for (i = 0; i < NP; i++) set_param(s, i, PARAMS[i].def);
    s->level = tx_level_q15(100);
    s->limit = NSRC;
    s->quiet = 1;
}

static void geiger_key(void *st, uint8_t note, uint8_t vel, uint8_t on)
{
    geiger_t *s = (geiger_t *)st;
    unsigned i, pick = NSRC;
    geig_src_t *e;
    if (!on) {
        for (i = 0; i < NSRC; i++)
            if (s->src[i].held && s->src[i].note == note) s->src[i].held = 0;   /* the source out: no tail */
        return;
    }
    if (!vel) vel = 1;
    for (i = 0; i < NSRC && pick == NSRC; i++)           /* the same key again, else a free source */
        if (s->src[i].held && s->src[i].note == note) pick = i;
    for (i = 0; i < NSRC && pick == NSRC; i++)
        if (!s->src[i].held) pick = i;
    if (pick == NSRC) pick = s->em_rr++ % NSRC;          /* all sources in: the next in turn */
    e = &s->src[pick];
    e->note = note; e->held = 1;
    {   /* the source's rate: RATE x 2^((note - C4) / 12) x vel / 64 (vel 64 = 1 x: the source's distance) */
        uint32_t m = tx_exp2(((int32_t)note - 60) * 5461 + (16 << 16));    /* Q16 */
        uint32_t r8 = (uint32_t)(((uint64_t)s->rate_base_q8 * m) >> 16);   /* Q8 events/s (event rate) */
        r8 = (uint32_t)(((uint64_t)r8 * (uint32_t)vel) >> 6);
        if (!r8) r8 = 1;
        e->mean = (TX_FS << 8) / r8;                                     /* mean gap, samples (fs / rate) */
    }
    /* the first count waits the honest exponential time (mean 1 / R) */
    e->next = s->now + s->koff + geig_exp(s, e->mean);
    s->koff = 0;
    /* this source is placed in the window: the dense phase from here (a press always answers) */
    e->flick_on = 1u;
    {
        uint32_t mean = FLICK_ON_MS * TX_FS / 1000u;
        uint32_t ln = (tx_neglog2_q12(tx_rand(&s->rng_f)) * TX_LN2_Q12) >> 12;   /* -ln u, Q12 */
        e->flick_left = (uint32_t)(((uint64_t)ln * mean) >> 12) + 1u;
    }
}

static void geiger_param(void *st, uint8_t id, uint8_t val)
{
    geiger_t *s = (geiger_t *)st;
    if (id == TX_PID_KEYAT) { s->koff = val; return; }                   /* (a press's own sample) */
    if (id == TX_PID_PARTICLES) s->limit = (uint8_t)(val < 1u ? 1u : val > NSRC ? NSRC : val);
    else if (id == TX_PID_LEVEL) s->level = tx_level_q15(val > 127u ? 127u : val);
    else if (id == TX_PID_RATE) s->keep = tx_slow_of(val) ? tx_slow_keep(tx_slow_of(val)) : 0u;   /* (DIVIDE below x1:
                                                                            * the sources' counts that much rarer) */
    else
        set_param(s, id, val);
}

TX_AUDIO_CODE static void geiger_render(void *st, int32_t *mix, unsigned n)
{
    geiger_t *s = (geiger_t *)st;
    unsigned i, j, any = 0;
    uint32_t lost0, den0;
    int32_t *buf = s->buf;
    if (n > TX_BLOCK) n = TX_BLOCK;
    for (i = 0; i < n; i++) buf[i] = 0;

    /* the Poisson processes of the sources in the tube: candidates, the dead window, the clicks */
    for (i = 0; i < NSRC; i++) any |= s->src[i].held;
    if (any && s->drift_max && tx_slow_tick(&s->sacc, s->keep)) drift_block(s);   /* (DIVIDE below x1: the wander
                                                                                  * that much slower) */
    if (any) flick_block(s, n);
    s->last_events = 0;
    lost0 = s->lost; den0 = s->denied;
    for (i = 0; i < NSRC; i++) {
        geig_src_t *e = &s->src[i];
        unsigned guard = 0;
        uint32_t mean;
        if (!e->held) continue;
        if (e->next < s->now) e->next = s->now;              /* (the guard ran out once: re-anchor, never lose a source) */
        mean = (uint32_t)(((uint64_t)e->mean *
                           tx_exp2((16 << 16) - s->drift_w + (e->flick_on ? 0 : s->flick_gap_l2))) >> 16);   /* x the wander, x the lull */
        if (!mean) mean = 1;
        while ((e->next - s->now) < n && guard++ < 32u) {
            uint32_t t = e->next - s->now;
            if (s->keep && tx_rand(&s->rng_p) >= s->keep) {    /* (DIVIDE below x1: the candidate lost, its successor
                                                                * waits: the source's activity that much lower) */
                e->next += geig_exp(s, mean) + 1u;
                continue;
            }
            if (s->tau && e->next < s->dead_until) s->lost++;   /* inside the dead window: lost (no dead time: nothing lost) */
            else { fire_click(s, t);
                   if (e->next + s->tau > s->dead_until) s->dead_until = e->next + s->tau; }   /* the latest window end
                                                                                                  * (max, not overwrite: the
                                                                                                  * sources are processed in index
                                                                                                  * order, not time order) */
            e->next += geig_exp(s, mean) + 1u;                       /* (+1: a zero gap would not advance) */
        }
    }
    s->now += n;

    /* the clicks: the strike (a bipolar ~3.4 kHz cycle, its length +-1 sample across clicks) over the broadband
     * onset, plus the body it excites — the ~2.7 kHz ring (TONE) and the close ~2.35 kHz overtone (slower decay),
     * both driven by the full strike sum */
    for (j = 0; j < n; j++) s->dry[j] = 0;                          /* the bank adds: the last click would otherwise linger */
    tx_pulses_add(&s->clicks, s->dry, n);
    for (j = 0; j < n; j++) buf[j] = s->dry[j];                     /* the strike itself (the snap, always) */
    if (s->tone_wet) {
        int32_t wet = s->tone_wet >> 3;                              /* Q11 output gain: the ~2.7 kHz ring (up to +6 dB;
                                                                            * the strike's own ~3.4 kHz snap must stay the loudest part) */
        int32_t wet2 = s->tone_wet >> 5;                             /* the overtone at -12 dB under the ring (quiet: at
                                                                             * dense rates its tail is the bed, not the click) */
        tx_svf_bank_add(&s->body, &s->body_f, s->body_q, &wet, 1, s->dry, buf, n);
        tx_svf_bank_add(&s->body2, &s->body2_f, s->body2_q, &wet2, 1, s->dry, buf, n);
    } else if (!tx_svf_bank_quiet(&s->body, 1) || !tx_svf_bank_quiet(&s->body2, 1)) {
        s->body.low = s->body.band = s->body.ef = 0;
        s->body2.low = s->body2.band = s->body2.ef = 0;
    }
    /* the cabinet mode: one shared ~420 Hz oscillator the strikes kick at their own samples (the reference click's
     * low tail); the block's kicks wait in the queue, each on its strike's own sample (a lumped per-block kick
     * pumped the low end at dense rates); pure 32-bit: ch_amp <= CH_MAX = 2^15 keeps every product under 2^31 */
    if (s->ch_amp || s->ch_q_n)
        for (j = 0; j < n; j++) {
            unsigned q;
            uint32_t t = (uint32_t)(j + 1u);                        /* the strike's own sample */
            for (q = 0; q < s->ch_q_n; q++) {
                if (s->ch_q_off[q] != (uint16_t)t) continue;
                s->ch_amp += s->ch_q_kick[q];
                if (s->ch_amp > CH_MAX) s->ch_amp = CH_MAX;
                s->ch_q_n--;
                if (q != s->ch_q_n) {
                    s->ch_q_off[q] = s->ch_q_off[s->ch_q_n];
                    s->ch_q_kick[q] = s->ch_q_kick[s->ch_q_n];
                }
                break;
            }
            buf[j] += (s->ch_amp * tx_sin_q15(s->ch_phase)) >> 15;
            s->ch_phase += CH_INC;
            s->ch_amp = (s->ch_amp * (int32_t)CH_DECAY16) >> 16;
        }
    tx_trim(buf, n, OUT_TRIM);
    tx_dcblock_add(&s->hp, buf, mix, n);
    s->last_dropped = (uint16_t)((s->lost - lost0) + (s->denied - den0));
    s->quiet = (uint8_t)(!any && !tx_pulses_active(&s->clicks) && tx_svf_bank_quiet(&s->body, 1)
                         && tx_svf_bank_quiet(&s->body2, 1)
                         && !s->ch_amp && !s->ch_q_n && !s->hp.x1 && !s->hp.y1);
}

static void geiger_stats(const void *st, tx_stats_t *o)
{
    const geiger_t *s = (const geiger_t *)st;
    unsigned k, sounding = 0;
    for (k = 0; k < 8u; k++) if (s->str_end[k] > s->now) sounding++;   /* the strikes still sounding (PARTICLES counts them) */
    o->particles = (uint16_t)sounding;
    o->limit = s->limit;
    o->events = s->last_events;
    o->dropped = s->last_dropped;
    o->steals = 0;
    o->total = s->total;
    o->quiet = s->quiet;
}

/* the worst case: every source in at the fastest rate, the body ringing (TONE full), nothing lost to the
 * dead time, every click at its loudest */
static const char SCENE_MAX[] =
    TX_TEXT("0 particles 8\n0 param RATE 127\n0 param TONE 127\n0 param DEAD 0\n0 param SCATTER 127\n0 param DRIFT 127\n"
    "0 on 53 127\n0 on 57 127\n0 on 60 127\n0 on 64 127\n0 on 67 127\n0 on 71 127\n0 on 74 127\n0 on 79 127\n"
    "3000 off 53\n3000 off 57\n3000 off 60\n3000 off 64\n3000 off 67\n3000 off 71\n3000 off 74\n3000 off 79\n"
    "4000 end\n");

const tx_engine_t tx_eng_geiger = {
    "geiger", TX_TEXT("Geiger counter"), NP, PARAMS, NSRC, NSRC, TX_STATE_SIZE(geiger_t), SCENE_MAX,
    geiger_init, geiger_key, geiger_param, geiger_render, geiger_stats,
};

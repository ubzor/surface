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
 *   rate     RATE sets the reference source (C4 at medium velocity): 0.5 .. 60 counts /s; the key's note
 *            is the source's activity (x2 per octave up, F3 .. G5 span x4.5); the press velocity is how
 *            close the source is held to the window (25 % .. 200 % of its rate — a counter gets faster,
 *            not louder, with more radiation).
 *   click    each recorded count fires the counter's clicker: a shaped pulse (fast rise, exponential
 *            decay) over its duration, the pulse-height statistics as +-SCATTER across clicks; TONE 0 =
 *            the dry electronics tick, up to the same excitation through the counter's body (a band-pass
 *            resonator at ~1.5 kHz) — the clack.
 *   drift    an unsealed source does not sit still: DRIFT lets the count rate wander on a slow
 *            mean-reverting walk (the knob's range, ~12 s time constant).
 * Release removes the source: the counting stops at once (a Geiger counter has no tail). Idle is exact
 * digital zero (the counter is off).
 * Integers only: the Poisson draws are -log2(u) (one table lookup) times the mean gap (64-bit, per
 * event); per sample just the pulse bank and, when TONE is up, the body's resonator. ~2.5 KB of state. */
#include "tx_engine.h"
#include "tx_core_cloud.h"
#include "tx_core_trim.h"
#include "tx_core_noise.h"
#include "tx_core_pulse.h"

#define OUT_TRIM 17900              /* output gain, Q12 (+12.8 dB): integrated (a key held, the default rate): -38.8 LUFS at
                                     * LEVEL 100 -> target -26 LUFS (LOUDNESS.md); the tap's peak -15.4 dBFS -> -2.6, the max
                                     * scene -19.9 -> -7.1 (under the limiter) */

#define CLICK_L2 (13 << 16)         /* a click's amplitude: 2^13 Q15 -> peak ~2^21 Q23 (-12 dBFS) before OUT_TRIM */
#define CLICK_DUR 88u               /* the click's length, samples: 2 ms (the counter's shaped pulse) */
#define NSRC 8u                     /* sources in the tube at once */
#define TONE_HZ 1500u               /* the body's resonance */
#define TONE_Q 8u                   /* the clack's length */

enum { P_RATE, P_TONE, P_DEAD, P_SCATTER, P_DRIFT, NP };

static const tx_param_t PARAMS[NP] = {
    {"RATE", 127, 64, TX_TEXT("the reference source's count rate (C4, medium velocity): 0.5 .. 60 /s (log; keys x2 per octave up)")},
    {"TONE", 127, 16, TX_TEXT("the counter's clicker: 0 = dry electronics tick .. 127 = through its body (~1.5 kHz clack)")},
    {"DEAD", 127, 0, TX_TEXT("tube dead time: off .. 20 ms (log); at high rates candidates inside the window are lost, the total rate saturates at 1 / tau")},
    {"SCATTER", 127, 24, TX_TEXT("click-to-click level spread (the pulse-height statistics): 0 .. +-6 dB")},
    {"DRIFT", 127, 40, TX_TEXT("the unsealed source: the count rate wanders, 0 = steady .. +-50 % over ~12 s")},
};

typedef struct {
    uint32_t next;      /* absolute sample time of the next candidate count (wraps at 2^32) */
    uint32_t mean;      /* mean gap between candidates, samples */
    uint8_t note, held;
    uint8_t pad;
} geig_src_t;

typedef struct {
    tx_pulses_t clicks;         /* the click voices (8 slots; never over the PARTICLES limit, so no steals) */
    tx_svf_t body;              /* the counter's body: one band-pass mode (TONE) */
    tx_dcblock_t hp;            /* the sum passes a DC blocker before the mix (the clicks are one-sided) */
    geig_src_t src[NSRC];
    tx_rng_t rng_p;             /* the Poisson draws (the gap times) */
    tx_rng_t rng_s;             /* the clicks' character (the scatter) */
    tx_rng_t rng_d;             /* the DRIFT walk */
    int32_t buf[TX_BLOCK];      /* this instance's sum, before the DC blocker */
    int32_t dry[TX_BLOCK];      /* the raw clicks: the body's drive when TONE is up */
    uint32_t now;               /* the sample clock (wraps; compared by unsigned difference) */
    uint32_t dead_until;        /* the tube's dead window ends here (absolute sample time) */
    uint32_t rate_base_q8;      /* RATE: the reference source's rate, Q8 events/s */
    uint32_t tau;               /* DEAD: samples of dead time (0 = off) */
    int32_t tone_wet, tone_dry; /* Q15: the click's resonant part and its dry part */
    int32_t body_f, body_q;     /* the body's coefficients (Q14) */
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

/* one recorded count -> a click voice (or denied when every voice is already sounding) */
static void fire_click(geiger_t *s, uint32_t off)
{
    int32_t amp_l2, a;
    if (tx_pulses_active(&s->clicks) >= s->limit) { s->denied++; return; }   /* PARTICLES: voices at once */
    amp_l2 = CLICK_L2 + (int32_t)(((int64_t)s->scatter_q16 * tx_rand_s15(&s->rng_s)) >> 15);
    if (amp_l2 > (15 << 16)) amp_l2 = 15 << 16;
    a = (int32_t)(((uint64_t)tx_exp2(amp_l2) * (uint32_t)s->level) >> 15);   /* per event: 64-bit product */
    if (!a) return;
    tx_pulse_start(&s->clicks, TX_PULSE_SHAPE_CLICK, CLICK_DUR, a, off);
    s->total++;
    s->last_events++;
}

static void set_param(geiger_t *s, unsigned id, unsigned v)
{
    if (id >= NP) return;
    if (v > PARAMS[id].max) v = PARAMS[id].max;
    s->p[id] = (uint8_t)v;
    switch (id) {
    case P_RATE: s->rate_base_q8 = tx_knob_exp(v, 128u, 452650u); break;   /* 0.5 * 2^(6.907 v / 127) /s, Q8 */
    case P_TONE:
        s->tone_wet = (int32_t)v * 258u;                /* Q15: 0 .. ~full wet */
        s->tone_dry = 32768 - s->tone_wet;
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
    s->body_f = tx_svf_coef(TONE_HZ);
    s->body_q = 16384 / TONE_Q;                           /* 1 / Q, Q14 */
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
}

static void geiger_param(void *st, uint8_t id, uint8_t val)
{
    geiger_t *s = (geiger_t *)st;
    if (id == TX_PID_KEYAT) { s->koff = val; return; }                   /* (a press's own sample) */
    if (id == TX_PID_PARTICLES) s->limit = (uint8_t)(val < 1u ? 1u : val > NSRC ? NSRC : val);
    else if (id == TX_PID_LEVEL) s->level = tx_level_q15(val > 127u ? 127u : val);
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
    if (any && s->drift_max) drift_block(s);
    s->last_events = 0;
    lost0 = s->lost; den0 = s->denied;
    for (i = 0; i < NSRC; i++) {
        geig_src_t *e = &s->src[i];
        unsigned guard = 0;
        uint32_t mean;
        if (!e->held) continue;
        if (e->next < s->now) e->next = s->now;              /* (the guard ran out once: re-anchor, never lose a source) */
        mean = (uint32_t)(((uint64_t)e->mean * tx_exp2((16 << 16) - s->drift_w)) >> 16);      /* x the wander */
        if (!mean) mean = 1;
        while ((e->next - s->now) < n && guard++ < 32u) {
            uint32_t t = e->next - s->now;
            if (e->next < s->dead_until) s->lost++;                  /* inside the dead window: lost */
            else { fire_click(s, t); s->dead_until = e->next + s->tau; }
            e->next += geig_exp(s, mean) + 1u;                       /* (+1: a zero gap would not advance) */
        }
    }
    s->now += n;

    /* the clicks: the dry part, and the resonant body when TONE is up */
    if (s->tone_wet) {
        int32_t wet = s->tone_wet >> 4, dry = s->tone_dry;           /* Q11 output gain, Q15 dry gain */
        for (j = 0; j < n; j++) s->dry[j] = 0;                      /* the bank adds: the last click would otherwise linger */
        tx_pulses_add(&s->clicks, s->dry, n);
        for (j = 0; j < n; j++) {
            int32_t v = s->dry[j];
            buf[j] = (v >> 15) * dry + (((v & 0x7FFF) * dry) >> 15);  /* the dry part (32-bit split product) */
        }
        tx_svf_bank_add(&s->body, &s->body_f, s->body_q, &wet, 1, s->dry, buf, n);
    } else {
        if (!tx_svf_bank_quiet(&s->body, 1)) s->body.low = s->body.band = s->body.ef = 0;
        tx_pulses_add(&s->clicks, buf, n);
    }
    tx_trim(buf, n, OUT_TRIM);
    tx_dcblock_add(&s->hp, buf, mix, n);
    s->last_dropped = (uint16_t)((s->lost - lost0) + (s->denied - den0));
    s->quiet = (uint8_t)(!any && !tx_pulses_active(&s->clicks) && tx_svf_bank_quiet(&s->body, 1)
                         && !s->hp.x1 && !s->hp.y1);
}

static void geiger_stats(const void *st, tx_stats_t *o)
{
    const geiger_t *s = (const geiger_t *)st;
    o->particles = (uint16_t)tx_pulses_active(&s->clicks);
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

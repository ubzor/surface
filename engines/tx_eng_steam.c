/* SPDX-License-Identifier: GPL-3.0-only */
/* Textura Steam: steam venting under pressure — the jet's hiss, the whistle of the escape's edge, the slow
 * surges as the pressure breathes.
 *
 * A held key = one steam jet (up to NS = 8 at once); release = the valve closes (the gains settle to zero
 * in ~50 ms: the steam's own tail). Idle is exact digital zero.
 *   hiss     the jet's broadband core: a narrow band at the key's note (the NOISE core's band path, high Q:
 *            the escape edge's frequency content). Real pitches: F3 = 175 Hz .. G5 = 784 Hz.
 *   whistle  the edge's pure tone at the note, its pitch drawn x0.70 .. x1.20 per press (the whistle rides the flow), wobbled (a slow +/-15 %
 *            amplitude wander at 3 .. 7 Hz,
 *            drawn per press: no two jets breathe alike).
 *   surge    the pressure's slow dips: the jet's gain wanders between full and (with SURGE) a deep lull,
 *            a new target every ~0.5 .. 3 s (an exponential draw).
 *   whoosh   the low air under the steam (the NOISE core's LOW band, ~100 Hz), following PRESSURE.
 * Integers only: the surge and wobble draws are per block (32-bit products); per sample 1 sine lookup per
 * jet plus the noise bands. ~2 KB of state. */
#include "tx_engine.h"
#include "tx_rate.h"
#include "tx_core_trim.h"
#include "tx_core_noise.h"
#include "tx_core_math.h"

#define OUT_TRIM 1270              /* output gain, Q12 (-16.2 dB): the hold's peak ~-12 .. -13 dBFS on the sustained
                                     * sounds' convention, the max scene's raw peak inside the overflow budget
                                     * (measured by render) */

#define NS 8u                      /* steam jets at once */
#define STATION_INC_L2 1661579     /* (32 + log2(440) - log2(44100)) x 65536: A4 = 440 Hz (real pitches) */
#define HISS_Q_X16 96u             /* the jet's band quality x 16 (Q 6: the escape edge's narrow band) */
#define WHOOSH_FC 100u             /* the low air's centre, Hz */
#define SURGE_MEAN_BLOCKS 86u      /* the surge's target-redraw mean, blocks (~0.5 s) */

enum { P_PRESSURE, P_SURGE, NP };

static const tx_param_t PARAMS[NP] = {
    {"PRESSURE", 127, 100, TX_TEXT("the pressure behind the valve: the jet's level (hiss, whistle and whoosh)")},
    {"SURGE", 127, 80, TX_TEXT("the pressure's breathing: how deep the jet's slow surges go: 0 = steady .. the full lulls")},
};

typedef struct {
    uint8_t note, vel, on;
    uint8_t pad[3];
    uint32_t inc;                  /* the whistle's phase increment (the note's, +-5 % drawn per press) */
    uint32_t ph;                   /* the whistle's phase */
    uint32_t ph_wob;               /* the wobble's phase (block-rate advance) */
    uint32_t inc_wob;              /* the wobble's increment (3 .. 7 Hz, drawn per press) */
    uint32_t gain;                 /* this jet's gain now, Q15 (the surge's smoothed value) */
    uint32_t gain_tgt;             /* where it's going, Q15 */
    uint16_t surge_walk;           /* blocks to the next surge target draw (0 = draw now) */
    uint16_t press_var;            /* this vent's line pressure, Q15 x0.5 .. x1.5 (drawn per press) */
    uint32_t freq_var;             /* this vent's whistle pitch, Q16 x0.70 .. x1.20 (drawn per press) */
} st_src_t;

typedef struct {
    st_src_t src[NS];
    tx_noise_t hiss;               /* the jets' narrow band (one shared band, re-tuned to the newest jet) */
    tx_noise_t whoosh;             /* the low air (one shared low band) */
    tx_rng_t rng;
    int32_t buf[TX_BLOCK];
    int32_t pressure_q15;          /* PRESSURE, Q15 (0 = no steam) */
    int32_t surge_q15;             /* SURGE: the lulls' depth, Q15 (0 .. ~16384 = 0.5) */
    int32_t level;                 /* Q15 */
    uint32_t keep;                 /* DIVIDE below x1 (TX_PID_RATE): the pressure's breath steps once every
                                    * 2^32 / keep blocks (tx_slow_tick). 0: x1 */
    uint32_t sacc;                 /* (DIVIDE below x1: the breath's carry) */
    uint32_t now;
    uint8_t p[NP], limit, quiet;
    uint16_t last_events;
    uint32_t total;                /* surge draws since init */
} steam_t;

/* an exponential draw of mean mean (blocks) */
static uint32_t st_exp(steam_t *s, uint32_t mean)
{
    uint32_t ln = (tx_neglog2_q12(tx_rand(&s->rng)) * TX_LN2_Q12) >> 12;
    uint64_t d = ((uint64_t)ln * mean) >> 12;
    return d > 0x7FFFFFFFu ? 0x7FFFFFFFu : (uint32_t)d;
}

static void set_param(steam_t *s, unsigned id, unsigned v)
{
    if (id >= NP) return;
    if (v > PARAMS[id].max) v = PARAMS[id].max;
    s->p[id] = (uint8_t)v;
    switch (id) {
    case P_PRESSURE: s->pressure_q15 = (int32_t)(v * 32768u / 127u); break;
    case P_SURGE: s->surge_q15 = (int32_t)(v * 16384u / 127u); break;   /* 0 .. 0.5 */
    default: break;
    }
}

static void steam_init(void *st, uint32_t seed)
{
    steam_t *s = (steam_t *)st;
    unsigned i;
    tx_zero(st, sizeof *s);
    tx_rng_seed(&s->rng, seed);
    tx_noise_init(&s->hiss, seed ^ 0x51EAu);
    tx_noise_band(&s->hiss, 440u, HISS_Q_X16, TX_NOISE_BAND);
    tx_noise_init(&s->whoosh, seed ^ 0x5E5Eu);
    tx_noise_band(&s->whoosh, WHOOSH_FC, 16u, TX_NOISE_LOW);
    s->level = tx_level_q15(100);
    s->quiet = 1;
    s->limit = NS;
    for (i = 0; i < NP; i++) set_param(s, i, PARAMS[i].def);
}

static void steam_key(void *st, uint8_t note, uint8_t vel, uint8_t on)
{
    steam_t *s = (steam_t *)st;
    unsigned i, pick = NS;
    if (!on) {
        for (i = 0; i < NS; i++)
            if (s->src[i].on && s->src[i].note == note) {
                s->src[i].on = 0;
                s->src[i].gain_tgt = 0;                       /* the valve closes: the gain settles off (the
                                                                * band path's glide: the steam's own tail) */
                break;
            }
        return;
    }
    if (!vel) vel = 1;
    {   /* only under the PARTICLES limit */
        unsigned lim = s->limit < NS ? s->limit : NS;
        for (i = 0; i < lim && pick == NS; i++)
            if (s->src[i].on && s->src[i].note == note) pick = i;
        for (i = 0; i < lim && pick == NS; i++)
            if (!s->src[i].on) pick = i;
    }
    if (pick == NS) return;
    {
        st_src_t *e = &s->src[pick];
        /* this jet's own edge (+-5 % off the note's nominal: the escape edge's local geometry), its line
         * pressure this time (x0.5 .. x1.5: the line breathes) — no two vents alike */
        uint32_t det = 62260u + (tx_rand(&s->rng) % 6553u);       /* Q16: 0.95 .. 1.05 */
        e->note = note; e->on = 1; e->vel = (uint8_t)vel;
        e->press_var = (uint16_t)(16384u + (tx_rand(&s->rng) % 32769u));   /* Q15: x0.5 .. x1.5 */
        e->freq_var = 45875u + (tx_rand(&s->rng) % 32769u);      /* Q16: x0.70 .. x1.20 (the whistle's
                                                                    * pitch rides the flow: no two vents
                                                                    * sing alike) */
        e->inc = (uint32_t)(((((uint64_t)tx_exp2(STATION_INC_L2 + (int32_t)(note - 69) * 5461) * det) >> 16)
                             * e->freq_var) >> 16);
        e->ph = tx_rand(&s->rng);
        /* the wobble (3 .. 7 Hz, drawn per press) */
        e->inc_wob = (3u + (tx_rand(&s->rng) % 5u)) * 97391u * 256u;   /* per block's 256 samples */
        e->ph_wob = tx_rand(&s->rng);
        e->gain = e->gain_tgt = 32768u;
        e->surge_walk = (uint16_t)(st_exp(s, SURGE_MEAN_BLOCKS) + 1u);
        /* the shared band's peak: this jet's turbulent peak sits off the whistle (the flow speed's draw,
         * x0.6 .. x1.8); the note's own pitch in Hz (440 x 2^((note - 69) / 12)) */
        {
            uint32_t off = 19661u + (tx_rand(&s->rng) % 39322u);       /* Q15: 0.6 .. 1.8 */
            uint32_t hz = (uint32_t)(((uint64_t)440u * tx_exp2((int32_t)(note - 69) * 5461 + (16 << 16))) >> 16);
            hz = (uint32_t)(((uint64_t)hz * det * off) >> 31);
            if (hz < 20u) hz = 20u;
            tx_noise_band(&s->hiss, hz, HISS_Q_X16, TX_NOISE_BAND);
        }
        /* the band's noise is one continuous process: each vent lands at a random point of it (without this
         * every press would hiss the same noise, the band's state resting between presses) */
        {
            uint32_t k = 1u + tx_rand(&s->rng) % 4096u;
            while (k--) tx_rand(&s->hiss.rng);
        }
        s->last_events++;
    }
}

static void steam_param(void *st, uint8_t id, uint8_t val)
{
    steam_t *s = (steam_t *)st;
    unsigned i;
    if (id == TX_PID_PARTICLES) {
        uint8_t lim = (uint8_t)(val < 1u ? 1u : val > NS ? NS : val);
        s->limit = lim;
        for (i = NS; i-- > lim; ) { s->src[i].on = 0; s->src[i].gain_tgt = 0; }
    } else if (id == TX_PID_LEVEL) {
        s->level = tx_level_q15(val > 127u ? 127u : val);
    } else if (id == TX_PID_RATE) s->keep = tx_slow_of(val) ? tx_slow_keep(tx_slow_of(val)) : 0u;   /* (DIVIDE below
                                  * x1: the pressure's slow surges that much slower) */
    else
        set_param(s, id, val);
}

TX_AUDIO_CODE static void steam_render(void *st, int32_t *mix, unsigned n)
{
    steam_t *s = (steam_t *)st;
    unsigned i, j;
    int32_t *buf = s->buf;
    uint32_t held = 0;
    uint32_t hiss_gain = 0;
    if (n > TX_BLOCK) n = TX_BLOCK;
    for (i = 0; i < n; i++) buf[i] = 0;
    unsigned tick = tx_slow_tick(&s->sacc, s->keep);   /* (DIVIDE below x1: the pressure's breath steps this block;
                                                        * every block at x1) */
    for (i = 0; i < NS; i++) {
        st_src_t *e = &s->src[i];
        /* the gain eases always (on: toward the surge's target; off: toward 0 = the valve's tail, ~100 ms) */
        {
            int32_t d = (int32_t)e->gain_tgt - (int32_t)e->gain;
            if (d) e->gain = (uint32_t)((int32_t)e->gain + d / 8 + (d > 0 ? 1 : (d < 0 ? -1 : 0)));
        }
        if (!e->on) {
            if (!e->gain) continue;
        } else {
            held++;
            /* the surge (block rate): a new target on its walk; at DIVIDE below x1 the breath that much slower */
            if (tick) {
                if (!e->surge_walk) {
                    e->gain_tgt = 32768u - (uint32_t)(((uint64_t)s->surge_q15 * ((tx_rand(&s->rng) >> 15) + 1u)) >> 15);
                    e->surge_walk = (uint16_t)(st_exp(s, SURGE_MEAN_BLOCKS) + 1u);
                    s->total++;
                } else
                    e->surge_walk--;
            }
        }
        /* the whistle (the edge's pure tone), wobbled (block-rate AM) */
        {
            uint32_t w = 32768u + (uint32_t)(((int64_t)4915u * tx_sin_q15(e->ph_wob)) >> 15);   /* 1 +- 0.15 sin */
            e->ph_wob += e->inc_wob;
            uint32_t vf = ((uint32_t)e->vel * 256u) / 100u;
            uint32_t base = (uint32_t)(((((uint64_t)s->pressure_q15 * vf) >> 8) * (uint64_t)s->level) >> 15);
            base = (uint32_t)(((uint64_t)base * e->press_var) >> 15);    /* this vent's line pressure */
            uint32_t amp = (((base * e->gain) >> 15) * w) >> 15;
            if (amp > 32767u) amp = 32767u;    /* overflow-safe (amp x Q15 sine < 2^31); the press's own
                                                * line pressure (press_var) stays audible under it */
            if (amp) {
                uint32_t ph = e->ph;
                for (j = 0; j < n; j++) {
                    buf[j] += (int32_t)((int32_t)amp * tx_sin_q15(ph) >> 7);
                    ph += e->inc;
                }
                e->ph = ph;
            }
            hiss_gain += (base * e->gain) >> 15;
        }
    }
    /* the jet's narrow band (the shared band at the newest jet's frequency), the jets' sum (held + tailing) */
    {
        int32_t g = (int32_t)(((uint64_t)hiss_gain * 2u) >> 2);      /* /4 under the whistle */
        if (g > 16384) g = 16384;
        tx_noise_level(&s->hiss, (held || hiss_gain) ? g : 0);
    }
    tx_noise_add(&s->hiss, buf, n);
    /* the low air under the steam: PRESSURE / 16 */
    {
        int32_t g = held ? (int32_t)(((((uint64_t)s->pressure_q15 * (uint32_t)s->level) >> 15) >> 4)) : 0;
        tx_noise_level(&s->whoosh, g);
    }
    tx_noise_add(&s->whoosh, buf, n);
    tx_trim(buf, n, OUT_TRIM);
    for (j = 0; j < n; j++) mix[j] += buf[j];
    s->now += n;
    {
        int any = (int)held;
        for (i = 0; i < NS && !any; i++) any = (int)(s->src[i].gain);
        s->quiet = (uint8_t)(!any && tx_noise_quiet(&s->hiss) && tx_noise_quiet(&s->whoosh));
    }
}

static void steam_stats(const void *st, tx_stats_t *o)
{
    const steam_t *s = (steam_t *)st;
    unsigned i, nc = 0;
    for (i = 0; i < NS; i++) nc += s->src[i].on;
    o->particles = (uint16_t)nc;
    o->limit = s->limit;
    o->events = s->last_events;
    o->dropped = 0;
    o->steals = 0;
    o->total = s->total;
    o->quiet = s->quiet;
}

/* the worst case: every jet at full PRESSURE and SURGE, all venting */
static const char SCENE_MAX[] =
    TX_TEXT("0 particles 8\n0 param PRESSURE 127\n0 param SURGE 127\n"
    "0 on 53 127\n0 on 57 127\n0 on 60 127\n0 on 64 127\n0 on 67 127\n0 on 71 127\n0 on 74 127\n0 on 79 127\n"
    "3000 off 53\n3000 off 57\n3000 off 60\n3000 off 64\n3000 off 67\n3000 off 71\n3000 off 74\n3000 off 79\n"
    "4000 end\n");

const tx_engine_t tx_eng_steam = {
    "steam", TX_TEXT("Steam vent"), NP, PARAMS, NS, NS, TX_STATE_SIZE(steam_t), SCENE_MAX,
    steam_init, steam_key, steam_param, steam_render, steam_stats,
};

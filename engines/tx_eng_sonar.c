/* SPDX-License-Identifier: GPL-3.0-only */
/* Textura Sonar: an active sonar / hydrolocator — short constant-frequency pulses (pings) into
 * the water, the direct return plus the echoes off the bottom and the objects.
 *
 * A held key = one pinger (up to NS = 8), pinging every PERIOD (200 ms .. 4 s, log): the key's note
 * is the ping's frequency, chromatic (C4 = 500 Hz: F3 = 333 .. G5 = 1675 Hz, the hydrophone band).
 * A press pings at once; release leaves the pings already in flight to play out to the end (the
 * sound is in the water, it does not cut).
 *   ping     a constant-frequency sine burst at the note's frequency, at full level for LEN
 *            (20 .. 500 ms, log: the transmitter's pulse length), then a 3 ms linear release
 *            (the sine starts from zero phase, so neither edge clicks).
 *   echoes   ECHO (0 .. 3) copies of the pulse at GAP spacing (80 .. 600 ms, log), each -12 dB
 *            under the previous (the water and the bottom eat the level on the way).
 * A voice pool of 16 (free first, else the quietest: a late echo yields to a new ping). Velocity
 * 25 .. 200 % of the pulse level. Idle is exact digital zero (no pulses in the water).
 * Integers only: per voice per sample one phase increment, one sine lookup and one 64-bit
 * multiply-add. ~2 KB of state. */
#include "tx_engine.h"
#include "tx_rate.h"
#include "tx_core_trim.h"
#include "tx_core_vary.h"
#include "tx_core_math.h"
#include "tx_core_cloud.h"

#define OUT_TRIM 16384              /* output gain, Q12 (+12 dB): the tap's peak ~-18 dBFS (the ping's convention),
                                     * the coherent max scene inside the overflow budget (measured by render) */

#define NS 8u                       /* pingers at once */
#define NV 16u                      /* the voice pool (a ping + its echoes share it) */
#define RAMP_S 128u                 /* the release ramp's length, samples (~2.9 ms) */

#define PERIOD_OCT 283234           /* PERIOD knob span, log2 Q16: 200 .. 4000 ms = log2(20) oct */
#define LEN_OCT 304336              /* LEN knob span, log2 Q16: 20 .. 500 ms = log2(25) oct */
#define GAP_OCT 190507              /* GAP knob span, log2 Q16: 80 .. 600 ms = log2(7.5) oct */

enum { P_PERIOD, P_LEN, P_ECHO, P_GAP, NP };

static const tx_param_t PARAMS[NP] = {
    {"PERIOD", 127, 64, TX_TEXT("the ping period while a key is held: 0.2 .. 4 s (log)")},
    {"LEN", 127, 64, TX_TEXT("the pulse's length: 20 .. 500 ms (log)")},
    {"ECHO", 127, 1, TX_TEXT("the echoes: 0 .. 3 copies at the GAP spacing, each -12 dB under the previous")},
    {"GAP", 127, 64, TX_TEXT("the echo spacing: 80 .. 600 ms (log)")},
};

typedef struct {
    uint32_t ph, inc;              /* phase and increment (2^32 = one cycle) */
    int32_t amp;                   /* the level, Q23 units (a rectangular pulse holds it; the ramp scales it) */
    uint32_t rem;                  /* samples left at full level */
    uint32_t wait;                 /* samples before the voice starts (an echo's delay) */
    uint16_t ramp;                 /* the release ramp left (counts down from RAMP_S; 0 = none) */
    uint16_t pad;
} sonar_voice_t;

typedef struct {
    uint8_t note, vel, held;
    uint8_t pad[3];
    uint32_t next;                 /* the next ping's sample time (absolute) */
} sonar_pinger_t;

typedef struct {
    sonar_voice_t v[NV];
    sonar_pinger_t pg[NS];
    tx_vary_t vy;
    tx_dcblock_t hp;
    tx_rng_t rng;
    int32_t buf[TX_BLOCK];
    uint32_t now;                  /* the sample clock */
    uint32_t period_s;             /* PERIOD: the ping period, samples */
    int32_t slow_l2;               /* DIVIDE below x1 (TX_PID_RATE): the period's multiplier's log2 (Q16; 0: x1).
                                    * The ping's period runs that much longer (a press's first ping at once keeps
                                    * real time, and an echo's GAP spacing is the pulse's own: it does not) */
    uint32_t len_s;                /* LEN: the pulse's length, samples */
    uint8_t n_echo;                /* ECHO */
    uint32_t gap_s;                /* GAP: the echo spacing, samples */
    int32_t level;                 /* Q15 */
    uint8_t p[NP], limit, quiet;
    uint16_t last_events, last_dropped;
    uint32_t total;                /* pings fired since init */
} sonar_t;

static void set_param(sonar_t *s, unsigned id, unsigned v)
{
    if (id >= NP) return;
    if (v > PARAMS[id].max) v = PARAMS[id].max;
    s->p[id] = (uint8_t)v;
    switch (id) {
    case P_PERIOD:
        s->period_s = (tx_knob_exp(v, 200u, PERIOD_OCT) * TX_FS) / 1000u;   /* <= 4000 ms: the product under 2^32 */
        break;
    case P_LEN:
        s->len_s = (tx_knob_exp(v, 20u, LEN_OCT) * TX_FS) / 1000u;         /* <= 500 ms */
        break;
    case P_ECHO: s->n_echo = (uint8_t)(v > 3u ? 3u : v); break;
    case P_GAP:
        s->gap_s = (tx_knob_exp(v, 80u, GAP_OCT) * TX_FS) / 1000u;         /* <= 600 ms */
        break;
    default: break;
    }
}

static void sonar_init(void *st, uint32_t seed)
{
    sonar_t *s = (sonar_t *)st;
    unsigned i;
    tx_zero(st, sizeof *s);
    tx_rng_seed(&s->rng, seed);
    s->level = tx_level_q15(100);
    s->quiet = 1;
    s->limit = NV;
    for (i = 0; i < NP; i++) set_param(s, i, PARAMS[i].def);
    tx_vary_init(&s->vy, seed, -30, 20, 30, 20, 3);
}

/* the note's frequency as a phase increment (chromatic, C4 = 500 Hz):
 * log2(inc) = 32 + log2(500) + (note - 60) / 12 - log2(44100), in Q16 */
static uint32_t ping_inc(uint8_t note)
{
    int32_t l2 = 1673245 + (int32_t)(note - 60) * 5461;   /* (32 + log2(500) - log2(44100)) x 65536 */
    return tx_exp2(l2);
}

/* free voice slot, else the quietest (a late echo's tail yields to a new ping) */
static int take_voice(sonar_t *s)
{
    unsigned i, q = 0;
    int32_t lo = 0x7FFFFFFF;
    for (i = 0; i < s->limit; i++)
        if (!s->v[i].amp && !s->v[i].rem && !s->v[i].ramp && !s->v[i].wait) return (int)i;
    for (i = 0; i < s->limit; i++)
        if (s->v[i].amp < lo) { lo = s->v[i].amp; q = i; }
    return (int)q;
}

/* fire one ping (the direct path + its echoes) at sample offset off. No two pings alike: the transmitter's
 * level wanders +-6 dB, the piezo's resonance +-25 % (its temperature and load), the pulse length +-12.5 % */
static void fire_ping(sonar_t *s, unsigned off, uint8_t note, uint8_t vel)
{
    uint32_t inc = ping_inc(note);
    uint32_t vf = ((uint32_t)vel * 256u) / 100u;
    uint32_t amp = (uint32_t)(((uint64_t)(1u << 20) * vf * (uint32_t)s->level) >> 25);   /* Q23 units */
    int32_t l2 = (int32_t)(((int64_t)tx_rand_s15(&s->rng) * TX_DB10(60)) >> 15);         /* +-6 dB, log2 Q16 */
    int32_t dj;
    int k;
    if (!amp) amp = 1u;
    amp = (uint32_t)(((uint64_t)amp * tx_exp2(l2 + (16 << 16))) >> 16);
    inc = (uint32_t)((int64_t)inc + (((int64_t)inc * tx_rand_s15(&s->rng)) >> 17));        /* +-25 % */
    dj = (int32_t)(((int64_t)s->len_s * tx_rand_s15(&s->rng)) >> 12);
    for (k = 0; k <= (int)s->n_echo; k++) {
        sonar_voice_t *v = &s->v[take_voice(s)];
        v->ph = 0;
        v->inc = inc;
        v->amp = (int32_t)(amp >> (2 * k));            /* echo k: -12 dB x k */
        v->rem = (uint32_t)(s->len_s + (dj >> 6));     /* +-12.5 % (the echo's too: one transmitter, one pulse) */
        v->ramp = RAMP_S;
        v->wait = (uint32_t)off + (uint32_t)k * s->gap_s;
    }
    s->total++;
}

static void sonar_key(void *st, uint8_t note, uint8_t vel, uint8_t on)
{
    sonar_t *s = (sonar_t *)st;
    unsigned i, pick = NS;
    if (on && vel) tx_vary_press(&s->vy);
    if (!on) {
        for (i = 0; i < NS; i++)
            if (s->pg[i].held && s->pg[i].note == note) s->pg[i].held = 0;
        return;
    }
    for (i = 0; i < NS && pick == NS; i++)
        if (s->pg[i].held && s->pg[i].note == note) pick = i;
    for (i = 0; i < NS && pick == NS; i++)
        if (!s->pg[i].held) pick = i;
    if (pick == NS) return;
    s->pg[pick].note = note;
    s->pg[pick].vel = vel ? vel : 1u;
    s->pg[pick].held = 1;
    s->pg[pick].next = s->now;                         /* its first ping at once */
}

static void sonar_param(void *st, uint8_t id, uint8_t val)
{
    sonar_t *s = (sonar_t *)st;
    if (id == TX_PID_PARTICLES) {
        unsigned lim = (unsigned)(val < 1u ? 1u : val > NV ? NV : val), i;
        s->limit = (uint8_t)lim;
        /* the limit shrank: the higher voices out (the water carries no more than the limit's pulses at once) */
        for (i = lim; i < NV; i++)
            if (s->v[i].amp || s->v[i].rem || s->v[i].ramp || s->v[i].wait)
                s->v[i].amp = s->v[i].rem = s->v[i].ramp = s->v[i].wait = 0;
    } else if (id == TX_PID_LEVEL) {
        s->level = tx_level_q15(val > 127u ? 127u : val);
    } else if (id == TX_PID_RATE) {
        tx_vary_rate(&s->vy, val);                            /* (DIVIDE: the drift slower too) */
        s->slow_l2 = (int32_t)tx_slow_of(val) << 12;          /* (the ping's period that much longer) */
    } else
        set_param(s, id, val);
}

TX_AUDIO_CODE static void sonar_render(void *st, int32_t *mix, unsigned n)
{
    sonar_t *s = (sonar_t *)st;
    unsigned i, j, ev = 0;
    int32_t *buf = s->buf;
    if (n > TX_BLOCK) n = TX_BLOCK;
    {   /* the pings due in this block */
        uint32_t period = s->period_s;
        if (s->slow_l2)                                       /* (DIVIDE below x1: the period that much longer) */
            period = (uint32_t)(((uint64_t)s->period_s * tx_exp2((16 << 16) + s->slow_l2)) >> 16);
        for (i = 0; i < NS; i++) {
            sonar_pinger_t *e = &s->pg[i];
            unsigned guard = 0;
            if (!e->held || !period) continue;
            while ((int32_t)(e->next - s->now) < (int32_t)n && guard++ < 8u) {
                uint32_t off = e->next - s->now;
                ev++;
                fire_ping(s, off, e->note, e->vel);
                e->next += period;
            }
        }
    }
    s->now += n;
    s->last_events = (uint16_t)ev;
    {   /* the voices: any sounding now? */
        int any = (int)ev;
        for (i = 0; i < s->limit && !any; i++)
            any = (int)(s->v[i].amp || s->v[i].wait);
        if (!any && !s->hp.x1 && !s->hp.y1) return;    /* exact digital zero (no pulses in the water) */
    }
    for (j = 0; j < n; j++) buf[j] = 0;
    for (i = 0; i < s->limit; i++) {
        sonar_voice_t *v = &s->v[i];
        uint32_t ph = v->ph, inc = v->inc, rem = v->rem, wait = v->wait;
        int32_t amp = v->amp;
        uint32_t ramp = v->ramp;
        if (!amp) continue;
        if (wait >= n) { v->wait = wait - n; continue; }
        j = wait;
        v->wait = 0;
        while (j < n && (rem || ramp)) {
            int32_t a = amp;
            if (!rem && ramp) a = (int32_t)(((int64_t)amp * ramp) >> 7);   /* RAMP_S = 2^7: linear release */
            buf[j] += (int32_t)(((int64_t)tx_sin_q15(ph) * a) >> 15);      /* Q15 x Q23 -> Q23 */
            ph += inc;
            if (rem) rem--;
            else ramp--;
            j++;
        }
        v->ph = ph;
        v->rem = rem;
        v->ramp = (uint16_t)ramp;
        if (!rem && !ramp) v->amp = 0;
    }
    tx_vary_block(&s->vy, buf, n);
    tx_trim(buf, n, OUT_TRIM);
    tx_dcblock_add(&s->hp, buf, mix, n);
    s->quiet = (uint8_t)(!s->hp.x1 && !s->hp.y1);
    for (i = 0; i < s->limit && s->quiet; i++)
        s->quiet = (uint8_t)(s->quiet && !s->v[i].amp && !s->v[i].wait);
}

static void sonar_stats(const void *st, tx_stats_t *o)
{
    const sonar_t *s = (const sonar_t *)st;
    unsigned i, nv = 0;
    for (i = 0; i < NV; i++) nv += s->v[i].amp || s->v[i].wait;
    o->particles = (uint16_t)nv;
    o->limit = s->limit;
    o->events = s->last_events;
    o->dropped = 0;
    o->steals = 0;
    o->total = s->total;
    o->quiet = s->quiet;
}

/* the worst case: every pinger at the fastest period, the longest pulse, three echoes at the widest
 * spacing (the voices overlap into a coherent same-frequency sum at the top of the pool) */
static const char SCENE_MAX[] =
    TX_TEXT("0 particles 16\n0 param PERIOD 0\n0 param LEN 127\n0 param ECHO 127\n0 param GAP 127\n"
    "0 on 53 127\n0 on 57 127\n0 on 60 127\n0 on 64 127\n0 on 67 127\n0 on 71 127\n0 on 74 127\n0 on 79 127\n"
    "3000 off 53\n3000 off 57\n3000 off 60\n3000 off 64\n3000 off 67\n3000 off 71\n3000 off 74\n3000 off 79\n"
    "4000 end\n");

const tx_engine_t tx_eng_sonar = {
    "sonar", TX_TEXT("Sonar ping"), NP, PARAMS, NV, NV, TX_STATE_SIZE(sonar_t), SCENE_MAX,
    sonar_init, sonar_key, sonar_param, sonar_render, sonar_stats,
};

/* SPDX-License-Identifier: GPL-3.0-only */
/* Textura Squeal: metal rubbing metal — the bearing's squeal, the stick-slip train ringing the two contact
 * resonances.
 *
 * A held key = one squealing contact (up to NS = 8 at once); release = the contact stops (the slips stop,
 * the resonances ring out and die on their own). Idle is exact digital zero.
 *   slips    the stick-slip: the surfaces grab and slip, one slip per cycle at f0 (the CREAK core's impulse
 *            train), the slip rate jittered (GRIT) so no two trains are alike. f0 from the key's note:
 *            F3 = 500 Hz .. G5 = 4 kHz (log), drawn +-20 % per press (no two contacts alike).
 *   ring     each slip rings the contact's two resonances: the fundamental f0 (high Q: the thin metal's
 *            bright ring) and the 2.6 x f0 body mode (lower Q) (the INSECT core's two-pole resonators).
 *   growl    the grinding under the squeal: a low broadband bed (the NOISE core's LOW band, ~120 Hz),
 *            small, following AMOUNT.
 * Integers only: the slips' offsets are per block (control rate); per sample ~5 ops per resonator while it
 * rings. ~2 KB of state. */
#include "tx_engine.h"
#include "tx_core_trim.h"
#include "tx_core_creak.h"
#include "tx_core_insect.h"
#include "tx_core_noise.h"
#include "tx_core_math.h"

#define OUT_TRIM 1280              /* output gain, Q12 (-10.1 dB): the ring's level follows the per-press slip
                                      * energy's draw (the base drive is / 2 under saturation); the saturating
                                      * Q-64 ring ran at ~+3.5 dBFS
                                     * internally, the hold's peak ~-12.5 dBFS on the sustained sounds'
                                     * convention, the max scene's raw peak inside the overflow budget
                                     * (measured by render) */

#define NS 8u                      /* squealing contacts at once */
#define F0_L2 587565               /* log2(500) x 65536: the slip rate at F3 (G5 = 4 kHz) */
#define F0_SEMI_Q16 7563u          /* one semitone = log2(4000 / 500) / 26 = 3 oct / 26, Q16 */
#define Q_BASE_X16 1024u           /* the fundamental's base quality x 16 (Q 64) */
#define SLIPS_MAX 48u              /* the slip train's cap per block (4 kHz = ~23 / block) */

enum { P_AMOUNT, P_GRIT, NP };

static const tx_param_t PARAMS[NP] = {
    {"AMOUNT", 127, 80, TX_TEXT("the contact's pressure: how hard the surfaces rub (the slips' level and the growl)")},
    {"GRIT", 127, 40, TX_TEXT("the surfaces' grit: how much the slip rate jitters: smooth .. rough")},
};

typedef struct {
    uint8_t note, vel, on;
    uint8_t pad[3];
    uint32_t f0;                  /* the slip rate, Hz (the note's, +-20 %) */
    uint32_t q16;                 /* the fundamental's quality x 16 (drawn per press: x0.5 .. x2.0) */
    uint16_t drive;               /* this contact's slip energy, Q15 x0.4 .. x1.6 (drawn per press) */
    tx_creak_t cr;                /* the stick-slip train */
    tx_ireso_t r1, r2;            /* the two contact resonances */
} sq_src_t;

typedef struct {
    sq_src_t src[NS];
    tx_noise_t growl;             /* the grinding bed (one shared low band) */
    tx_rng_t rng;
    int32_t buf[TX_BLOCK];
    uint16_t off[SLIPS_MAX];      /* the slips' offsets (per block) */
    int16_t imp[SLIPS_MAX];       /* their amplitudes */
    int32_t amount_q15;           /* AMOUNT, Q15 (0 = no contact) */
    int32_t grit_q15;             /* GRIT: the slip-rate jitter, Q15 (0 .. 0.5) */
    int32_t level;                /* Q15 */
    int32_t press_wander;         /* the contact pressure's slow surge, Q15 (AR(1), ~3 s) */
    uint32_t now;
    uint8_t p[NP], limit, quiet;
    uint16_t last_events;
    uint32_t total;               /* slips since init */
} squeal_t;

static void set_param(squeal_t *s, unsigned id, unsigned v)
{
    if (id >= NP) return;
    if (v > PARAMS[id].max) v = PARAMS[id].max;
    s->p[id] = (uint8_t)v;
    switch (id) {
    case P_AMOUNT: s->amount_q15 = (int32_t)(v * 32768u / 127u); break;
    case P_GRIT: s->grit_q15 = (int32_t)(v * 16384u / 127u); break;   /* 0 .. 0.5 */
    default: break;
    }
}

static void squeal_init(void *st, uint32_t seed)
{
    squeal_t *s = (squeal_t *)st;
    unsigned i;
    tx_zero(st, sizeof *s);
    tx_rng_seed(&s->rng, seed);
    tx_noise_init(&s->growl, seed ^ 0x5E5Eu);
    tx_noise_band(&s->growl, 120u, 16u, TX_NOISE_LOW);         /* the grinding's wide low band (Q 1.0) */
    s->level = tx_level_q15(100);
    s->quiet = 1;
    s->limit = NS;
    for (i = 0; i < NP; i++) set_param(s, i, PARAMS[i].def);
}

static void squeal_key(void *st, uint8_t note, uint8_t vel, uint8_t on)
{
    squeal_t *s = (squeal_t *)st;
    unsigned i, pick = NS;
    if (!on) {
        for (i = 0; i < NS; i++)
            if (s->src[i].on && s->src[i].note == note) {
                s->src[i].on = 0;                               /* the contact stops: the resonances ring out
                                                                * (nothing to cut: the slips just stop) */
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
        sq_src_t *e = &s->src[pick];
        /* this contact's own slip rate (+-20 %: the contact's local geometry: no two alike), its metal's
         * ring (Q x0.5 .. x2.0) and its slip energy (x0.4 .. x1.6): no two squeals alike */
        uint32_t det = 52429u + (tx_rand(&s->rng) % 26215u);     /* Q16: 0.80 .. 1.20 */
        e->note = note; e->on = 1; e->vel = (uint8_t)vel;
        e->f0 = (uint32_t)(((uint64_t)tx_exp2(F0_L2 + (int32_t)(note - 53) * F0_SEMI_Q16) * det) >> 16);
        if (e->f0 < 20u) e->f0 = 20u;
        e->q16 = (uint32_t)(((uint64_t)Q_BASE_X16 * (128u + (tx_rand(&s->rng) % 385u))) >> 8);   /* x0.5 .. x2.0 */
        e->drive = (uint16_t)(13107u + (tx_rand(&s->rng) % 39322u));   /* Q15: x0.4 .. x1.6 */
        tx_ireso_set(&e->r1, e->f0, e->q16);
        e->r1.g = 128;                                          /* the ring's output gain (Q8: the Q-64 resonance driven at
                                                                    * its own rate saturates at +-65535, so x 0.5 keeps the
                                                                    * tone under full) */
        {
            uint32_t f2 = (e->f0 * 26u) / 10u;                  /* the body mode: 2.6 x f0 */
            uint32_t q2 = e->q16 / 2u;
            if (q2 < 8u) q2 = 8u;
            tx_ireso_set(&e->r2, f2 > 22000u ? 22000u : f2, q2);
            e->r2.g = 64;                                       /* the body mode: -6 dB under */
        }
        e->cr.ph = tx_rand(&s->rng);
        e->cr.e = 0;
        s->last_events++;
    }
}

static void squeal_param(void *st, uint8_t id, uint8_t val)
{
    squeal_t *s = (squeal_t *)st;
    unsigned i;
    if (id == TX_PID_PARTICLES) {
        uint8_t lim = (uint8_t)(val < 1u ? 1u : val > NS ? NS : val);
        s->limit = lim;
        for (i = NS; i-- > lim; ) s->src[i].on = 0;
    } else if (id == TX_PID_LEVEL) {
        s->level = tx_level_q15(val > 127u ? 127u : val);
    } else
        set_param(s, id, val);
}

TX_AUDIO_CODE static void squeal_render(void *st, int32_t *mix, unsigned n)
{
    squeal_t *s = (squeal_t *)st;
    unsigned i, j;
    int32_t *buf = s->buf;
    uint32_t held = 0;
    if (n > TX_BLOCK) n = TX_BLOCK;
    for (i = 0; i < n; i++) buf[i] = 0;
    /* the contact pressure's slow surge (block-rate AR(1), ~3 s: a held rub never loops) */
    s->press_wander += (tx_rand_s15(&s->rng) * 1420) >> 15;
    s->press_wander -= s->press_wander >> 9;
    if (s->press_wander > 16384) s->press_wander = 16384;
    if (s->press_wander < -16384) s->press_wander = -16384;
    for (i = 0; i < NS; i++) {
        sq_src_t *e = &s->src[i];
        if (!e->on || !s->amount_q15) {
            /* off: the last slip's ring dies on its own (the resonances decay to exact zero, so the
             * engine reaches quiet after release) */
            if (!tx_ireso_quiet(&e->r1) || !tx_ireso_quiet(&e->r2))
                tx_ireso_add2(&e->r1, &e->r2, 0, 0, 0, buf, n);
            continue;
        }
        held++;
        {   /* the slips of this block (the CREAK core), into both resonances at once: this contact's own
             * slip energy (drawn per press), the base / 2 so the Q-64 ring stays under saturation at the
             * defaults (its level follows the draw; at full AMOUNT it saturates: a squeal is a full tone) */
            uint32_t vf = ((uint32_t)e->vel * 256u) / 100u;
            int32_t amp = (int32_t)(((((uint64_t)s->amount_q15 * vf) >> 8) * (uint64_t)s->level) >> 15);
            amp = (int32_t)(((uint64_t)amp * e->drive) >> 15);
            amp = (int32_t)(((int64_t)amp * (32768 + s->press_wander)) >> 15);   /* the contact's slow surge */
            amp >>= 1;
            if (amp > 32767) amp = 32767;
            if (amp < 8) amp = 0;
            unsigned ns = tx_creak_block(&e->cr, &s->rng, e->f0, s->grit_q15, amp, n, s->off, s->imp, SLIPS_MAX);
            if (ns) {
                tx_ireso_add2(&e->r1, &e->r2, s->off, s->imp, ns, buf, n);
                s->total += ns;
            }
        }
    }
    /* the grinding bed under the squeal: AMOUNT x LEVEL / 8, on while any contact rubs, its level under
     * the same slow pressure surge as the squeal */
    {
        int32_t g = held ? (int32_t)(((((uint64_t)s->amount_q15 * (uint32_t)s->level) >> 15) >> 3)) : 0;
        g = (int32_t)(((int64_t)g * (32768 + s->press_wander)) >> 15);
        tx_noise_level(&s->growl, g);
    }
    tx_noise_add(&s->growl, buf, n);
    tx_trim(buf, n, OUT_TRIM);
    for (j = 0; j < n; j++) mix[j] += buf[j];
    s->now += n;
    {
        int any = (int)held;
        for (i = 0; i < NS && !any; i++)
            any = (int)(!tx_ireso_quiet(&s->src[i].r1) || !tx_ireso_quiet(&s->src[i].r2));
        s->quiet = (uint8_t)(!any && tx_noise_quiet(&s->growl));
    }
}

static void squeal_stats(const void *st, tx_stats_t *o)
{
    const squeal_t *s = (squeal_t *)st;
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

/* the worst case: every contact at full AMOUNT and GRIT, all rubbing */
static const char SCENE_MAX[] =
    TX_TEXT("0 particles 8\n0 param AMOUNT 127\n0 param GRIT 127\n"
    "0 on 53 127\n0 on 57 127\n0 on 60 127\n0 on 64 127\n0 on 67 127\n0 on 71 127\n0 on 74 127\n0 on 79 127\n"
    "3000 off 53\n3000 off 57\n3000 off 60\n3000 off 64\n3000 off 67\n3000 off 71\n3000 off 74\n3000 off 79\n"
    "4000 end\n");

const tx_engine_t tx_eng_squeal = {
    "squeal", TX_TEXT("Metal squeal"), NP, PARAMS, NS, NS, TX_STATE_SIZE(squeal_t), SCENE_MAX,
    squeal_init, squeal_key, squeal_param, squeal_render, squeal_stats,
};

/* SPDX-License-Identifier: GPL-3.0-only */
/* Textura Squeal: metal rubbing metal — the bearing's squeal, the friction's self-ring.
 *
 * A held key = one squealing contact (up to NS = 8 at once); release = the contact keeps rubbing
 * for a moment (its ring frequency glides down: the friction-limited settle), then stops (the
 * resonances ring out and die on their own). Idle is exact digital zero.
 *   self-ring  the contact's self-oscillation at its own resonances (friction squeal: the interface
 *              slips at the ring's rate, so the tone is sustained, not pinged): the CREAK core's
 *              train at f0 (from the key's note: F3 = 1 kHz .. G5 = 8 kHz log, drawn +-35 % per
 *              press) rings three two-pole resonators at its own non-harmonic modes (the creak
 *              recording's 3200 / 4426 / 6335 Hz ~ 1 : 1.38 : 2 x f0; a contact's geometry spreads
 *              the modes 1.1 .. 1.8 x and 1.8 .. 2.6 x f0). r1 high Q (the thin metal's bright
 *              ring, drawn x0.5 .. x2.0 per press); r2 / r3 at half Q with per-press gain draws
 *              (the first mode often absent, the second often dominant: a bearing recording's
 *              1344 / 2667 Hz pair).
 *   start-stop the squeal is not continuous: the contact alternates between gripping (a STUCK
 *              phase: no slip, the last burst's ring dies in ~50 ms, true silence) and slipping
 *              (a SLIP phase: a squeal burst, its length drawn from AMOUNT). GRIT sets how often
 *              the contact slips: rare creaks (a squeal every few seconds at GRIT 0) to constant
 *              rubbing (GRIT 127, the bearing's continuous squeal). Within a burst the tone
 *              breathes at ~4 Hz (the recordings' 1-5 Hz stick-slip amplitude modulation) and its
 *              pitch wanders +-10 % from burst to burst (the contact's geometry shifts between
 *              the slips).
 *   growl      the grinding bed under the squeal: a low broadband rumble (the NOISE core's LOW
 *              band ~80 Hz: the bearing recording's dominant 74 Hz peak), GROWL 0 = clean .. 127
 *              = rumbly, on while any contact slips (its level under AMOUNT).
 * Integers only: the phase changes are per block (control rate); per sample ~5 ops per resonator
 * while it rings. ~2.5 KB of state. */
#include "tx_engine.h"
#include "tx_rate.h"
#include "tx_core_trim.h"
#include "tx_core_creak.h"
#include "tx_core_insect.h"
#include "tx_core_noise.h"
#include "tx_core_math.h"

#define OUT_TRIM 1280              /* output gain, Q12 (-10.1 dB): the ring saturates internally, so the
                                       * engine's raw block runs hot (a hold's peak ~-8.5 dBFS after this
                                       * trim, the max scene's raw peak inside the overflow budget) */

#define NS 8u                      /* squealing contacts at once */
#define F0_L2 653116               /* log2(1000) x 65536: the ring rate at F3 (G5 = 8 kHz) */
#define F0_SEMI_Q16 7563u          /* one semitone = log2(8000 / 1000) / 26 = 3 oct / 26, Q16 */
#define Q_BASE_X16 1024u           /* the fundamental's base quality x 16 (Q 64) */
#define SLIPS_MAX 64u              /* the slip train's cap per block (8 kHz = ~47 / block) */
#define GLIDE_X16 64764u           /* the release glide's f0 factor per block, Q16 (x0.9882: ~4.4 octaves
                                       * in ~1.5 s = 258 blocks: the creak recording's 6.4k -> 0.3 k settle) */
#define RELAY_X16 63953u           /* the release's energy factor per block, Q16 (x0.9758: the tone dies
                                       * over the same ~1.5 s as it glides) */
#define SLIP_JIT_Q15 4096u         /* the slip rate's +-jitter within a burst (the creak's pitch wander), Q15 */

enum { P_AMOUNT, P_GRIT, P_GROWL, NP };

static const tx_param_t PARAMS[NP] = {
    {"AMOUNT", 127, 80, TX_TEXT("the contact's pressure: how strong each squeal is (the bursts' drive and length; 0 = the contact rubs nothing)")},
    {"GRIT", 127, 64, TX_TEXT("how often the contact slips: rare squeals ... constant rubbing (the gaps between them)")},
    {"GROWL", 127, 64, TX_TEXT("the low grinding bed under the squeal, on while it slips: clean .. rumbly")},
};

#define PH_STUCK 0u                /* the contact grips: no slip (silence; the ring dies on its own) */
#define PH_SLIP 1u                 /* the contact slips: a squeal burst */

typedef struct {
    uint8_t note, vel, on;
    uint8_t rel;                  /* blocks of the release glide left (0 = not settling) */
    uint8_t phase;                /* PH_STUCK / PH_SLIP now */
    uint8_t r2_num, r3_num;       /* this contact's mode ratios x100 (110 .. 180 / 180 .. 260, drawn per press) */
    uint16_t phase_left;          /* blocks of the current phase left */
    uint32_t f0;                  /* the ring rate, Hz (the note's, +-35 %) */
    uint32_t f0_rel;              /* the release glide's frequency, Hz */
    uint32_t f0_burst;            /* the current burst's rate (the note's f0, +-10 % per burst) */
    uint32_t q16;                 /* r1's quality x 16 (drawn per press: x0.5 .. x2.0) */
    uint16_t drive;               /* this contact's slip energy, Q15 x0.4 .. x1.6 (drawn per press) */
    int32_t wob;                  /* the breathing inside a burst, Q15 (the recordings' ~4 Hz stick-slip AM) */
    int32_t rel_amp;              /* the release's remaining energy, Q15 */
    tx_creak_t cr;                /* the stick-slip train */
    tx_ireso_t r1, r2, r3;        /* the three contact resonances */
} sq_src_t;

typedef struct {
    sq_src_t src[NS];
    tx_noise_t growl;             /* the grinding bed (one shared low band) */
    tx_rng_t rng;
    int32_t buf[TX_BLOCK];
    uint16_t off[SLIPS_MAX];      /* the slips' offsets (per block) */
    int16_t imp[SLIPS_MAX];       /* their amplitudes */
    int32_t amount_q15;           /* AMOUNT, Q15 (0 = no contact) */
    int32_t growl_q15;            /* GROWL, Q15 (0 = clean) */
    int32_t level;                /* Q15 */
    int32_t press_wander;         /* the contact pressure's slow surge, Q15 (AR(1), ~3 s) */
    uint32_t keep;                /* DIVIDE below x1 (TX_PID_RATE): the grip / slip phases' countdown steps once every
                                   * 2^32 / keep blocks (tx_slow_tick). 0: x1 */
    uint32_t sacc;                /* (DIVIDE below x1: the phases' carry) */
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
    case P_GROWL: s->growl_q15 = (int32_t)(v * 32768u / 127u); break;
    default: break;                                       /* P_GRIT: read from s->p in the phase draws */
    }
}

/* the STUCK phase's length in blocks: how long the contact grips before it slips again. GRIT 0 = a squeal
 * every ~5 s (d = 127: the mean 883 blocks); GRIT 127 = the mean 2 (constant rubbing). The draw is
 * 0.5 x .. 1.5 x the mean (the grabs are never alike) */
static uint32_t sq_stuck_len(squeal_t *s)
{
    uint32_t d = 127u - (uint32_t)s->p[P_GRIT];
    uint32_t mean = ((d * d * 7u) >> 7) + 2u;
    return (mean >> 1) + tx_rand_below(&s->rng, (mean >> 1) + 1u);
}

/* the SLIP phase's length in blocks: how long the burst runs. AMOUNT 127 = the mean ~133 blocks (~0.8 s);
 * AMOUNT 20 = ~11 (~0.06 s). The draw is 0.5 x .. 1.5 x the mean */
static uint32_t sq_slip_len(squeal_t *s)
{
    uint32_t a = (uint32_t)s->p[P_AMOUNT];
    uint32_t mean = ((a * a) >> 7) + 8u;
    return (mean >> 1) + tx_rand_below(&s->rng, (mean >> 1) + 1u);
}

static void squeal_init(void *st, uint32_t seed)
{
    squeal_t *s = (squeal_t *)st;
    unsigned i;
    tx_zero(st, sizeof *s);
    tx_rng_seed(&s->rng, seed);
    tx_noise_init(&s->growl, seed ^ 0x5E5Eu);
    tx_noise_band(&s->growl, 80u, 16u, TX_NOISE_LOW);        /* the grinding's wide low band (the recording's
                                                                 * dominant 74 Hz peak) */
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
                s->src[i].on = 0;
                if (s->src[i].phase == PH_SLIP) {
                    /* the contact was rubbing: it settles — its ring frequency glides down (~4.4 octaves in
                     * ~1.5 s) while the energy decays over the same time, then the resonances ring out on
                     * their own. Releasing a gripping contact (silent) is just silence */
                    s->src[i].rel = 255;
                    s->src[i].rel_amp = 32768;
                    s->src[i].f0_rel = s->src[i].f0;
                }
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
        /* this contact's own ring rate (+-35 %: the contact's local geometry: no two alike), its metal's
         * ring (Q x0.5 .. x2.0) and its slip energy (x0.4 .. x1.6): no two squeals alike */
        uint32_t det = 42598u + (tx_rand(&s->rng) % 45975u);     /* Q16: 0.65 .. 1.35 */
        uint32_t f2, f3, q2;
        e->note = note; e->on = 1; e->vel = (uint8_t)vel;
        e->f0 = (uint32_t)(((uint64_t)tx_exp2(F0_L2 + (int32_t)(note - 53) * F0_SEMI_Q16) * det) >> 16);
        if (e->f0 < 20u) e->f0 = 20u;
        if (e->f0 > 8000u) e->f0 = 8000u;                        /* the self-ring's cap (the CREAK core's) */
        e->q16 = (uint32_t)(((uint64_t)Q_BASE_X16 * (128u + (tx_rand(&s->rng) % 385u))) >> 8);   /* x0.5 .. x2.0 */
        e->drive = (uint16_t)(13107u + (tx_rand(&s->rng) % 39322u));   /* Q15: x0.4 .. x1.6 */
        tx_ireso_set(&e->r1, e->f0, e->q16);
        e->r1.g = 80 + (int32_t)tx_rand_below(&s->rng, 81u);    /* 80 .. 160: the ring's output gain (Q8). The Q-64
                                                                      * resonance driven at its own rate saturates at +-65535
                                                                      * (a pinned level), so the contact's tone level is set
                                                                      * by this gain; drawn per press (no two squeals the
                                                                      * same loudness: the contact's coupling to the air) */
        /* the part's own non-harmonic modes (the creak recording's 3200 / 4426 / 6335 Hz ~ 1 : 1.38 : 2 x
         * f0; a contact's geometry spreads the modes +-30 %), half Q, per-press gain draws: the first mode
         * often absent, the second often dominant (the bearing recording's 1344 / 2667 Hz pair) */
        e->r2_num = 110u + (uint8_t)tx_rand_below(&s->rng, 71u);
        e->r3_num = 180u + (uint8_t)tx_rand_below(&s->rng, 81u);
        f2 = (e->f0 * e->r2_num) / 100u;                            /* 1.1 .. 1.8 x f0 (a recording: 1.38) */
        f3 = (e->f0 * e->r3_num) / 100u;                            /* 1.8 .. 2.6 x f0 (a recording: 2.0) */
        q2 = e->q16 / 2u;
        if (q2 < 8u) q2 = 8u;
        tx_ireso_set(&e->r2, f2 > 21000u ? 21000u : f2, q2);
        e->r2.g = (int32_t)tx_rand_below(&s->rng, 161u);         /* 0 .. 160: often quiet, sometimes over the
                                                                     * fundamental (a creak recording's top mode is its
                                                                     * loudest) */
        tx_ireso_set(&e->r3, f3 > 21000u ? 21000u : f3, q2);
        e->r3.g = 32 + (int32_t)tx_rand_below(&s->rng, 129u);    /* 32 .. 160: always present, sometimes dominant */
        e->cr.ph = tx_rand(&s->rng);
        e->cr.e = 0;
        /* a fresh contact is slipping, not gripping: its first burst starts now (its length by AMOUNT); the
         * GRIT-set gaps begin after it */
        e->phase = PH_SLIP;
        e->phase_left = (uint16_t)sq_slip_len(s);
        e->f0_burst = e->f0;
        e->wob = 0;
        e->rel = 0;
        e->rel_amp = 0;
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
    } else if (id == TX_PID_RATE) s->keep = tx_slow_of(val) ? tx_slow_keep(tx_slow_of(val)) : 0u;   /* (DIVIDE below
                                  * x1: the grip / slip phases and the pressure's surge that much slower) */
    else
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
    unsigned tick = tx_slow_tick(&s->sacc, s->keep);   /* (DIVIDE below x1: the slow motions step this block; every
                                                        * block at x1) */
    /* the contact pressure's slow surge (block-rate AR(1), ~3 s: a held rub never loops) */
    if (tick) {
        s->press_wander += (tx_rand_s15(&s->rng) * 1420) >> 15;
        s->press_wander -= s->press_wander >> 9;
        if (s->press_wander > 16384) s->press_wander = 16384;
        if (s->press_wander < -16384) s->press_wander = -16384;
    }
    for (i = 0; i < NS; i++) {
        sq_src_t *e = &s->src[i];
        if (!e->on) {
            if (e->rel) {
                /* the release glide: the contact settles while its ring frequency falls (x0.9882 per block:
                 * ~4.4 octaves in ~1.5 s) and its energy decays over the same time; then the resonances
                 * ring out on their own */
                int32_t amp;
                uint32_t f;
                unsigned ns;
                e->rel--;
                e->f0_rel = ((uint64_t)e->f0_rel * GLIDE_X16) >> 16;
                if (e->f0_rel < 30u) e->f0_rel = 30u;
                e->rel_amp = (int32_t)(((int64_t)e->rel_amp * RELAY_X16) >> 16);
                if (!e->rel || e->rel_amp < 64) { e->rel = 0; e->rel_amp = 0; }
                if (e->rel) {
                    uint32_t q2 = e->q16 / 2u;
                    if (q2 < 8u) q2 = 8u;
                    tx_ireso_set(&e->r1, e->f0_rel, e->q16);
                    f = (e->f0_rel * e->r2_num) / 100u;
                    tx_ireso_set(&e->r2, f, q2);
                    f = (e->f0_rel * e->r3_num) / 100u;
                    tx_ireso_set(&e->r3, f > 21000u ? 21000u : f, q2);
                    amp = (int32_t)(((((uint64_t)s->amount_q15 * (uint64_t)s->level) >> 15) * (uint64_t)e->rel_amp) >> 15);
                    amp = (int32_t)(((int64_t)amp * (e->drive >> 1)) >> 15);
                    amp >>= 1;
                    if (amp > 32767) amp = 32767;
                    ns = tx_creak_block(&e->cr, &s->rng, e->f0_rel, (int32_t)SLIP_JIT_Q15, amp, n, s->off, s->imp, SLIPS_MAX);
                    if (ns) {
                        tx_ireso_add2(&e->r1, &e->r2, s->off, s->imp, ns, buf, n);
                        tx_ireso_add(&e->r3, s->off, s->imp, ns, buf, n);
                        s->total += ns;
                    }
                    continue;
                }
            }
            /* off (and settled): the last slip's ring dies on its own (the resonances decay to exact zero,
             * so the engine reaches quiet after release) */
            if (!tx_ireso_quiet(&e->r1) || !tx_ireso_quiet(&e->r2) || !tx_ireso_quiet(&e->r3)) {
                tx_ireso_add2(&e->r1, &e->r2, 0, 0, 0, buf, n);
                tx_ireso_add(&e->r3, 0, 0, 0, buf, n);
            }
            continue;
        }
        if (!s->amount_q15) {
            /* no pressure: the contact rubs nothing (the ring dies on its own) */
            if (!tx_ireso_quiet(&e->r1) || !tx_ireso_quiet(&e->r2) || !tx_ireso_quiet(&e->r3)) {
                tx_ireso_add2(&e->r1, &e->r2, 0, 0, 0, buf, n);
                tx_ireso_add(&e->r3, 0, 0, 0, buf, n);
            }
            continue;
        }
        held++;
        {   /* the start-stop cycle (block rate): the contact grips (silence), then slips (a squeal burst); at
             * DIVIDE below x1 the phases run that much longer (their countdown steps only on the ticked blocks) */
            if (tick && e->phase == PH_SLIP && --e->phase_left == 0) {
                /* the contact grips: no slip; the burst's ring dies on its own (exact zero in ~50 ms) */
                e->phase = PH_STUCK;
                e->phase_left = (uint16_t)sq_stuck_len(s);
            } else if (tick && e->phase == PH_STUCK && --e->phase_left == 0) {
                /* the contact slips again: a new burst (its length by AMOUNT, its pitch +-10 %: the contact's
                 * geometry shifts between the slips). The burst's own resonances at the burst's rate */
                uint32_t det = 147456u + (tx_rand(&s->rng) % 32768u);   /* Q16: 0.90 .. 1.10 */
                uint32_t q2 = e->q16 / 2u;
                uint32_t f2, f3;
                e->phase = PH_SLIP;
                e->phase_left = (uint16_t)sq_slip_len(s);
                e->f0_burst = (e->f0 * det) >> 16;
                if (e->f0_burst > 8000u) e->f0_burst = 8000u;
                if (q2 < 8u) q2 = 8u;
                f2 = (e->f0_burst * e->r2_num) / 100u;
                f3 = (e->f0_burst * e->r3_num) / 100u;
                tx_ireso_set(&e->r1, e->f0_burst, e->q16);
                tx_ireso_set(&e->r2, f2 > 21000u ? 21000u : f2, q2);
                tx_ireso_set(&e->r3, f3 > 21000u ? 21000u : f3, q2);
                s->last_events++;
            }
            if (e->phase == PH_SLIP) {
                /* the breathing inside the burst (~4 Hz AR(1): the recordings' 1-5 Hz stick-slip amplitude
                 * modulation), then this block's slips (the CREAK core) into all three resonances: this
                 * contact's own slip energy (drawn per press), then the base / 4: at full AMOUNT the ring
                 * saturates (a squeal is a full tone); below ~AMOUNT 12 the drive is under the ring's
                 * pinning threshold and the burst is quiet */
                int32_t push = ((int32_t)tx_rand_s15(&s->rng) * 141u) >> 15;
                int32_t env = 32768 + e->wob;
                int32_t amp;
                uint32_t vf;
                unsigned ns;
                e->wob += ((push - e->wob) * 61) >> 6;
                vf = ((uint32_t)e->vel * 256u) / 100u;
                amp = (int32_t)(((((uint64_t)s->amount_q15 * vf) >> 8) * (uint64_t)s->level) >> 15);
                amp = (int32_t)(((uint64_t)amp * e->drive) >> 15);
                amp = (int32_t)(((int64_t)amp * (32768 + s->press_wander)) >> 15);   /* the contact's slow surge */
                amp = (int32_t)(((int64_t)amp * (uint32_t)env) >> 15);               /* the breathing */
                amp >>= 2;
                if (amp > 32767) amp = 32767;
                if (amp < 8) amp = 0;
                ns = tx_creak_block(&e->cr, &s->rng, e->f0_burst, (int32_t)SLIP_JIT_Q15, amp, n, s->off, s->imp, SLIPS_MAX);
                if (ns) {
                    tx_ireso_add2(&e->r1, &e->r2, s->off, s->imp, ns, buf, n);
                    tx_ireso_add(&e->r3, s->off, s->imp, ns, buf, n);
                    s->total += ns;
                }
            } else if (!tx_ireso_quiet(&e->r1) || !tx_ireso_quiet(&e->r2) || !tx_ireso_quiet(&e->r3)) {
                /* STUCK and still ringing: the burst's tail dies on its own (no slip feeds it) */
                tx_ireso_add2(&e->r1, &e->r2, 0, 0, 0, buf, n);
                tx_ireso_add(&e->r3, 0, 0, 0, buf, n);
            }
        }
    }
    /* the grinding bed under the squeal: on while any contact slips (a burst or the release's settle), its
     * level under the same slow pressure surge as the squeal; GROWL 0 = clean. The NOISE core ramps its gain
     * to the target in ~4 blocks (23 ms), so the phase's edges are click-free */
    {
        uint32_t slipping = 0;
        int32_t g;
        for (i = 0; i < NS; i++)
            slipping += (uint32_t)((s->src[i].on && s->src[i].phase == PH_SLIP) || s->src[i].rel);
        g = slipping ? (int32_t)(((((uint64_t)s->amount_q15 * (uint32_t)s->level) >> 15) * (uint64_t)s->growl_q15) >> 15) : 0;
        g = (int32_t)(((int64_t)g * (32768 + s->press_wander)) >> 15);
        tx_noise_level(&s->growl, g);
    }
    tx_noise_add(&s->growl, buf, n);
    tx_trim(buf, n, OUT_TRIM);
    for (j = 0; j < n; j++) mix[j] += buf[j];
    s->now += n;
    {
        int any = 0;
        for (i = 0; i < NS && !any; i++) {
            sq_src_t *e = &s->src[i];
            any = (int)(e->rel || (e->on && e->phase == PH_SLIP) || !tx_ireso_quiet(&e->r1) ||
                        !tx_ireso_quiet(&e->r2) || !tx_ireso_quiet(&e->r3));
        }
        s->quiet = (uint8_t)(!any && tx_noise_quiet(&s->growl));
    }
}

static void squeal_stats(const void *st, tx_stats_t *o)
{
    const squeal_t *s = (const squeal_t *)st;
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

/* the worst case: every contact at full AMOUNT, GRIT and GROWL — GRIT 127 = constant slipping, so all
 * eight rub at the top of the range at once */
static const char SCENE_MAX[] =
    TX_TEXT("0 particles 8\n0 param AMOUNT 127\n0 param GRIT 127\n0 param GROWL 127\n"
    "0 on 53 127\n0 on 57 127\n0 on 60 127\n0 on 64 127\n0 on 67 127\n0 on 71 127\n0 on 74 127\n0 on 79 127\n"
    "3000 off 53\n3000 off 57\n3000 off 60\n3000 off 64\n3000 off 67\n3000 off 71\n3000 off 74\n3000 off 79\n"
    "4500 end\n");

const tx_engine_t tx_eng_squeal = {
    "squeal", TX_TEXT("Metal squeal"), NP, PARAMS, NS, NS, TX_STATE_SIZE(squeal_t), SCENE_MAX,
    squeal_init, squeal_key, squeal_param, squeal_render, squeal_stats,
};

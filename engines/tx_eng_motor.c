/* SPDX-License-Identifier: GPL-3.0-only */
/* Textura Motor: a distant electric motor — the hum through a wall, the wobble of the load.
 *
 * A held key = one motor (up to NS = 8 at once); release is a power cut — the hum stops at once
 * (no flywheel tail through the wall). Idle is exact digital zero (the motor is off).
 *   hum      the key's note is the rotor's speed frequency, F3 = 30 Hz (1800 rpm) .. G5 = 60 Hz
 *            (3600 rpm), log across the range. The magnetized core pulls at the supply, so the
 *            hum carries its 2nd (strong) and 3rd harmonics (HARM sets their level over the
 *            fundamental).
 *   whine    one high partial at f0 x N (N 8 .. 20: the bearing's race geometry, drawn per motor)
 *            at low level — the "is that motor squeaking?" edge.
 *   wobble   the load's cycle: the amplitude wobbles at 0.5 .. 4 Hz (a per-motor random rate),
 *            WOB sets its depth (0 = steady .. +-30 % at the top). A motor's speed under load is
 *            never exactly nominal: each start-up draws +-5 % on its steady f0 (a different load each
 *            time) and arrives from a +-7 % start-up slip, settling in ~0.3 s; the partials' weights
 *            and the phases are drawn per press too — no two hums alike.
 * Integers only: per sample 4 sine lookups per motor (the wobble is at block rate: 4 Hz << 172 Hz).
 * ~2.5 KB of state. */
#include "tx_engine.h"
#include "tx_core_trim.h"
#include "tx_core_vary.h"
#include "tx_core_math.h"

#define OUT_TRIM 1120              /* output gain, Q12 (-11.3 dB): the hold's peak ~-12.5 dBFS on the sustained
                                     * sounds' convention, the max scene's raw peak inside the overflow budget
                                     * (measured by render) */

/* no two presses alike (tx_core_vary.h): the start-up's level VARY_LO .. VARY_HI (tenths of a dB),
 * tilt +-VARY_TILT (fundamental vs harmonics), drift +-VARY_DRIFT */
#define VARY_LO -40
#define VARY_HI 40
#define VARY_TILT 20
#define VARY_DRIFT 30
#define VARY_SPLIT 4               /* the split's pole ~0.45 kHz (the hum under, the whine over) */

#define NS 8u                      /* motors at once */
#define F0_INC_L2 1407396          /* (32 + log2(30) - log2(44100)) x 65536: the speed frequency at F3 = 30 Hz */
#define F0_SEMI_Q16 2521u          /* one semitone = 1 octave / 26: 65536 / 26, Q16 (F3 .. G5 = 30 .. 60 Hz) */

enum { P_LOAD, P_WOB, P_HARM, NP };

static const tx_param_t PARAMS[NP] = {
    {"LOAD", 127, 64, TX_TEXT("the motor's level through the wall: off .. full")},
    {"WOB", 127, 48, TX_TEXT("the load's cycle: how deep the hum wobbles: 0 = steady .. breathing")},
    {"HARM", 127, 80, TX_TEXT("the magnet's harmonics and the bearing's whine over the fundamental: 0 = a pure drone .. the full buzz")},
};

typedef struct {
    uint8_t note, vel, held;
    uint8_t wN;                    /* the bearing's whine multiple (8 .. 20, drawn per press) */
    uint16_t pad;
    uint32_t ph1, ph2, ph3, phW;   /* the partials' phases (random per start-up) */
    uint32_t inc1_nom;             /* the note's nominal f0 increment */
    uint32_t jit;                  /* this start-up's speed factor now, Q16 (settling toward jit_t) */
    uint32_t jit_t;                /* its steady speed factor, Q16 (the load's draw) */
    uint32_t wph, winc;            /* the wobble's phase and increment (0.5 .. 4 Hz, drawn per motor) */
    int32_t hum_amp;               /* the fundamental's amplitude, Q15 (0 when off) */
    uint32_t w2, w3, wW;           /* the 2nd / 3rd / whine's weights over the 1st, Q15 (drawn per press) */
} mo_src_t;

typedef struct {
    mo_src_t src[NS];
    tx_vary_t vy;
    tx_rng_t rng;
    int32_t buf[TX_BLOCK];
    int32_t load_q15;              /* LOAD: the motor's level, Q15 (0 = off) */
    uint8_t harm_q8;               /* HARM: the harmonics' level over the fundamental, Q8 */
    int32_t wob_amp;               /* WOB: the wobble's depth, Q15 (0 = steady .. 0.3 x the hum at the top) */
    int32_t level;                 /* Q15 */
    uint8_t p[NP], limit, quiet;
    uint16_t last_events, last_dropped;
    uint32_t total;                /* start-ups since init */
} motor_t;

static void set_param(motor_t *s, unsigned id, unsigned v)
{
    if (id >= NP) return;
    if (v > PARAMS[id].max) v = PARAMS[id].max;
    s->p[id] = (uint8_t)v;
    switch (id) {
    case P_LOAD: s->load_q15 = (int32_t)(v * 32768u / 127u); break;
    case P_WOB: s->wob_amp = (int32_t)(v * 9831u / 127u); break;        /* Q15: 0 .. 0.3 */
    case P_HARM: s->harm_q8 = (uint8_t)(v * 255u / 127u); break;
    default: break;
    }
}

static void motor_init(void *st, uint32_t seed)
{
    motor_t *s = (motor_t *)st;
    unsigned i;
    tx_zero(st, sizeof *s);
    tx_rng_seed(&s->rng, seed);
    s->level = tx_level_q15(100);
    s->quiet = 1;
    s->limit = NS;
    for (i = 0; i < NP; i++) set_param(s, i, PARAMS[i].def);
    tx_vary_init(&s->vy, seed, VARY_LO, VARY_HI, VARY_TILT, VARY_DRIFT, VARY_SPLIT);
}

/* the rotor's speed frequency's phase increment for a note (F3 = 30 Hz .. G5 = 60 Hz, log) */
static uint32_t f0_inc(uint8_t note)
{
    return tx_exp2(F0_INC_L2 + (int32_t)(note - 53) * F0_SEMI_Q16);
}

static void motor_key(void *st, uint8_t note, uint8_t vel, uint8_t on)
{
    motor_t *s = (motor_t *)st;
    unsigned i, pick = NS;
    if (on && vel) tx_vary_press(&s->vy);
    if (!on) {
        for (i = 0; i < NS; i++)
            if (s->src[i].held && s->src[i].note == note) {
                s->src[i].held = 0;
                s->src[i].hum_amp = 0;                     /* the power cuts: no tail through the wall */
            }
        return;
    }
    if (!vel) vel = 1;
    {   /* only under the PARTICLES limit */
        unsigned lim = s->limit < NS ? s->limit : NS;
        for (i = 0; i < lim && pick == NS; i++)
            if (s->src[i].held && s->src[i].note == note) pick = i;
        for (i = 0; i < lim && pick == NS; i++)
            if (!s->src[i].held) pick = i;
    }
    if (pick == NS) return;
    {
        mo_src_t *e = &s->src[pick];
        /* this start-up's own speed: its steady speed +-5 % off the note's nominal (a different load, a
         * different line voltage, each time) and its start-up slip +-7 % (the load's inertia), settling
         * over ~0.3 s: no two start-ups alike */
        e->jit_t = 62260u + (tx_rand(&s->rng) % 6553u);          /* Q16: 0.95 .. 1.05 (the load's draw) */
        e->jit = 60950u + (tx_rand(&s->rng) % 9175u);            /* Q16: 0.93 .. 1.07 (the start-up's slip) */
        e->inc1_nom = f0_inc(note);
        e->wN = (uint8_t)(8u + (tx_rand(&s->rng) % 13u));        /* the bearing's whine: f0 x 8 .. 20 */
        e->note = note; e->held = 1; e->vel = (uint8_t)vel;
        e->w2 = 16384u + (tx_rand(&s->rng) % 16384u);            /* the 2nd's weight, Q15: 0.5 .. 1.0 */
        e->w3 = 4096u + (tx_rand(&s->rng) % 8192u);              /* the 3rd's weight, Q15: 0.125 .. 0.375 */
        e->wW = 2048u + (tx_rand(&s->rng) % 6144u);              /* the whine's weight, Q15: 0.03 .. 0.125 */
        e->ph1 = tx_rand(&s->rng); e->ph2 = tx_rand(&s->rng); e->ph3 = tx_rand(&s->rng); e->phW = tx_rand(&s->rng);
        {   /* the load's cycle: 0.5 .. 4 Hz (2^32 x rate_Hz / fs, rate_Hz = rate/100: the house constant 97391
             * ~ 2^32/44100, as chain's and vent's f x 97391 - the 64-bit / wants libgcc, the device has none) */
            uint32_t rate = 50u + (tx_rand(&s->rng) % 351u);     /* 0.01 Hz units */
            e->winc = (97391u * rate) / 100u;
            e->wph = tx_rand(&s->rng);
        }
        {   /* the fundamental's amplitude: LOAD x LEVEL x the press's velocity (capped at Q15 full scale:
             * keeps the partials' 32-bit products under 2^31 at the max scene) */
            uint32_t vf = ((uint32_t)vel * 256u) / 100u;
            int32_t a = (int32_t)((((uint64_t)s->load_q15 * (uint32_t)s->level) >> 15) * vf >> 8);
            e->hum_amp = a > 32767 ? 32767 : a;
        }
        s->total++;
    }
}

static void motor_param(void *st, uint8_t id, uint8_t val)
{
    motor_t *s = (motor_t *)st;
    unsigned i;
    if (id == TX_PID_PARTICLES) {
        uint8_t lim = (uint8_t)(val < 1u ? 1u : val > NS ? NS : val);
        s->limit = lim;
        /* the limit shrank: the highest motors out (the power cuts: no tail to declick) */
        for (i = NS; i-- > lim; )
            if (s->src[i].held) {
                s->src[i].held = 0;
                s->src[i].hum_amp = 0;
            }
    } else if (id == TX_PID_LEVEL) {
        s->level = tx_level_q15(val > 127u ? 127u : val);
    } else
        set_param(s, id, val);
}

TX_AUDIO_CODE static void motor_render(void *st, int32_t *mix, unsigned n)
{
    motor_t *s = (motor_t *)st;
    unsigned i, j, any = 0;
    int32_t *buf = s->buf;
    if (n > TX_BLOCK) n = TX_BLOCK;
    for (i = 0; i < n; i++) buf[i] = 0;
    for (i = 0; i < NS; i++) {
        mo_src_t *e = &s->src[i];
        if (!e->held || !e->hum_amp) continue;
        any = 1;
        /* this start-up's speed settling toward its steady factor (block rate, TC ~0.3 s: the rotor
         * takes up the load) */
        {
            int64_t d = (int64_t)e->jit_t - (int64_t)e->jit;
            e->jit = (uint32_t)((int64_t)e->jit + (d >> 5) + (d > 0 ? 1 : (d < 0 ? -1 : 0)));
        }
        {
            uint32_t inc1 = (uint32_t)(((uint64_t)e->inc1_nom * e->jit) >> 16);
            uint32_t inc2 = inc1 + inc1, inc3 = inc1 + inc2, incW = inc1 * e->wN;
            /* the load's wobble (block rate: its 0.5 .. 4 Hz is far under the 172 Hz block clock) */
            int32_t g = 32768 + ((s->wob_amp * (int32_t)tx_sin_q15(e->wph)) >> 15);
            e->wph += e->winc;
            int32_t a1 = (int32_t)(((int64_t)e->hum_amp * g) >> 15);
            int32_t a2 = (int32_t)(((int64_t)a1 * e->w2 * s->harm_q8) >> 23);
            int32_t a3 = (int32_t)(((int64_t)a1 * e->w3 * s->harm_q8) >> 23);
            int32_t aW = (int32_t)(((int64_t)a1 * e->wW * s->harm_q8) >> 23);
            uint32_t p1 = e->ph1, p2 = e->ph2, p3 = e->ph3, pW = e->phW;
            for (j = 0; j < n; j++) {
                buf[j] += (a1 * tx_sin_q15(p1)) >> 7;
                p1 += inc1;
                buf[j] += (a2 * tx_sin_q15(p2)) >> 7;
                p2 += inc2;
                buf[j] += (a3 * tx_sin_q15(p3)) >> 7;
                p3 += inc3;
                buf[j] += (aW * tx_sin_q15(pW)) >> 7;
                pW += incW;
            }
            e->ph1 = p1; e->ph2 = p2; e->ph3 = p3; e->phW = pW;
        }
    }
    tx_vary_block(&s->vy, buf, n);
    tx_trim(buf, n, OUT_TRIM);
    for (j = 0; j < n; j++) mix[j] += buf[j];
    s->quiet = (uint8_t)(!any);
}

static void motor_stats(const void *st, tx_stats_t *o)
{
    const motor_t *s = (const motor_t *)st;
    unsigned i, nh = 0;
    for (i = 0; i < NS; i++) nh += s->src[i].held;
    o->particles = (uint16_t)nh;
    o->limit = s->limit;
    o->events = s->last_events;
    o->dropped = 0;
    o->steals = 0;
    o->total = s->total;
    o->quiet = s->quiet;
}

/* the worst case: every motor at full LOAD / WOB / HARM, all held */
static const char SCENE_MAX[] =
    TX_TEXT("0 particles 8\n0 param LOAD 127\n0 param WOB 127\n0 param HARM 127\n"
    "0 on 53 127\n0 on 57 127\n0 on 60 127\n0 on 64 127\n0 on 67 127\n0 on 71 127\n0 on 74 127\n0 on 79 127\n"
    "3000 off 53\n3000 off 57\n3000 off 60\n3000 off 64\n3000 off 67\n3000 off 71\n3000 off 74\n3000 off 79\n"
    "4000 end\n");

const tx_engine_t tx_eng_motor = {
    "motor", TX_TEXT("Motor hum"), NP, PARAMS, NS, NS, TX_STATE_SIZE(motor_t), SCENE_MAX,
    motor_init, motor_key, motor_param, motor_render, motor_stats,
};

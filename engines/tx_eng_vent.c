/* SPDX-License-Identifier: GPL-3.0-only */
/* Textura Vent: a heavy axial extractor fan — the air moving past the grille, the blade-pass pulses,
 * the rotor's low hum.
 *
 * A held key = one fan (up to NS = 8 at once); release = the fan off (the bed and the hum cut at once,
 * the roar path clears its state at gain 0). Idle is exact digital zero.
 *   bed      the air: a broadband low band (the NOISE core's roar path, ~300 Hz, wide), one shared band
 *            over the held fans (the air in one duct). Its level = FLOW x each fan's gain x (1 +- BLADE x
 *            sin(f_pass t)): the blade-pass's amplitude wobble, at block rate (the wobble is broad: tens of
 *            ms, a heavy fan's long blades — an amplitude change, not a click).
 *   hum      the rotor: the motor's electrical frequency = the rotation frequency f_rot = f_pass / N,
 *            plus its 2nd (the magnet's pull). N = 3 .. 6 blades per fan, drawn per press (different fans,
 *            different blade counts).
 * The key's note is the blade-pass frequency: F3 = 8 Hz .. G5 = 64 Hz (log), +-4 % drawn per press (no two
 * fans cast alike). Integers only: the AM's sin is per block per fan (control rate); per sample the roar
 * path + 2 sine lookups per fan. ~2 KB of state. */
#include "tx_engine.h"
#include "tx_rate.h"
#include "tx_core_trim.h"
#include "tx_core_noise.h"
#include "tx_core_math.h"

#define OUT_TRIM 1600              /* output gain, Q12 (-7.2 dB): the hold's peak ~-12 .. -13 dBFS on the sustained
                                     * sounds' convention, the max scene's raw peak inside the overflow budget
                                     * (measured by render) */

#define NS 8u                      /* fans at once */
#define F0_L2 196608               /* log2(8 Hz) x 65536: the blade-pass at F3 (G5 = 64 Hz) */
#define F0_SEMI_Q16 7563u          /* one semitone = log2(64 / 8) / 26 = 3 oct / 26, Q16 */
#define BED_FC 300u                /* the air band's centre, Hz */
#define BED_Q 24u                  /* the air band's quality x 16 (Q 1.5: wide, under the roar path's Q <= 2) */

enum { P_FLOW, P_BLADE, P_HUM, NP };

static const tx_param_t PARAMS[NP] = {
    {"FLOW", 127, 100, TX_TEXT("the air's level: how much air the fan moves (and how loud the bed is)")},
    {"BLADE", 127, 64, TX_TEXT("the blade-pass: how hard each blade pulses the air: 0 = smooth .. the full wobble")},
    {"HUM", 127, 40, TX_TEXT("the rotor's hum: the motor's electrical tone at the rotation frequency (and its 2nd)")},
};

typedef struct {
    uint8_t note, vel, on;
    uint8_t nblades;             /* 3 .. 6 (drawn per press) */
    uint32_t f_pass;             /* the blade-pass frequency, Hz (the note's, +-4 %) */
    uint32_t ph_rot;             /* the rotor's phase (sample rate) */
    uint32_t ph_pass;            /* the blade-pass's phase (block-rate advance) */
    uint32_t inc_rot;            /* 2^32 x f_rot / fs */
    uint16_t gain_share;         /* this fan's air share, Q8 x0.60 .. x1.39 (drawn per press: no two alike) */
} vent_fan_t;

typedef struct {
    vent_fan_t f[NS];
    tx_noise_t bed;              /* the shared air band (the roar path: the caller's gain per block) */
    tx_rng_t rng;
    int32_t buf[TX_BLOCK];
    int32_t flow_q15;            /* FLOW, Q15 (0 = no air) */
    int32_t blade_q15;           /* BLADE: the AM's depth, Q15 (0 .. ~26214 = 0.8) */
    int32_t hum_q15;             /* HUM, Q15 */
    int32_t level;               /* Q15 */
    int32_t air;                 /* the duct's airflow surge, Q15 (AR(1), the held texture's level drift) */
    uint32_t keep;               /* DIVIDE below x1 (TX_PID_RATE): the surge's walk steps once every 2^32 / keep
                                  * blocks (tx_slow_tick). 0: x1 */
    uint32_t sacc;               /* (DIVIDE below x1: the surge's carry) */
    uint32_t now;                /* the sample clock (wraps) */
    uint8_t p[NP], limit, quiet;
    uint16_t last_events;
    uint32_t total;              /* fan press-counts since init */
} vent_t;

static void set_param(vent_t *s, unsigned id, unsigned v)
{
    if (id >= NP) return;
    if (v > PARAMS[id].max) v = PARAMS[id].max;
    s->p[id] = (uint8_t)v;
    switch (id) {
    case P_FLOW: s->flow_q15 = (int32_t)(v * 32768u / 127u); break;
    case P_BLADE: s->blade_q15 = (int32_t)(v * 26214u / 127u); break;   /* 0 .. 0.8 */
    case P_HUM: s->hum_q15 = (int32_t)(v * 32768u / 127u); break;
    default: break;
    }
}

static void vent_init(void *st, uint32_t seed)
{
    vent_t *s = (vent_t *)st;
    unsigned i;
    tx_zero(st, sizeof *s);
    tx_rng_seed(&s->rng, seed);
    tx_noise_init(&s->bed, seed ^ 0xBEEFu);
    tx_noise_band(&s->bed, BED_FC, BED_Q, TX_NOISE_BAND);
    s->level = tx_level_q15(100);
    s->quiet = 1;
    s->limit = NS;
    for (i = 0; i < NP; i++) set_param(s, i, PARAMS[i].def);
}

static void vent_key(void *st, uint8_t note, uint8_t vel, uint8_t on)
{
    vent_t *s = (vent_t *)st;
    unsigned i, pick = NS;
    if (!on) {
        for (i = 0; i < NS; i++)
            if (s->f[i].on && s->f[i].note == note) {
                s->f[i].on = 0;                                /* the fan off at once (the roar path's gain follows
                                                                * the held sum: no tail, nothing to cut) */
                break;
            }
        return;
    }
    if (!vel) vel = 1;
    {   /* only under the PARTICLES limit */
        unsigned lim = s->limit < NS ? s->limit : NS;
        for (i = 0; i < lim && pick == NS; i++)
            if (s->f[i].on && s->f[i].note == note) pick = i;
        for (i = 0; i < lim && pick == NS; i++)
            if (!s->f[i].on) pick = i;
    }
    if (pick == NS) return;
    {
        vent_fan_t *e = &s->f[pick];
        /* this fan's own speed (+-4 % off the note's nominal: no two fans cast alike) */
        uint32_t det = 62259u + (tx_rand(&s->rng) % 6554u);      /* Q16: 0.95 .. 1.05 */
        e->note = note; e->on = 1; e->vel = (uint8_t)vel;
        e->f_pass = (uint32_t)(((uint64_t)tx_exp2(F0_L2 + (int32_t)(note - 53) * F0_SEMI_Q16) * det) >> 16);
        if (e->f_pass < 1u) e->f_pass = 1u;
        e->nblades = (uint8_t)(3u + (tx_rand(&s->rng) % 4u));   /* 3 .. 6 blades */
        e->gain_share = (uint16_t)(154u + (tx_rand(&s->rng) % 202u));  /* the fan's efficiency: x0.60 .. x1.39 */
        /* this fan's airflow regime shifts the air band's centre a little (the shared band is retuned) */
        {
            uint32_t fc = (300u * (170u + (tx_rand(&s->rng) % 151u))) >> 8;   /* 199 .. 375 Hz */
            tx_noise_band(&s->bed, fc ? fc : 300u, BED_Q, TX_NOISE_BAND);
        }
        {
            uint32_t f_rot = e->f_pass / e->nblades;
            if (f_rot < 1u) f_rot = 1u;
            e->inc_rot = f_rot * 97391u;                        /* 2^32 x f_rot / fs */
        }
        e->ph_rot = tx_rand(&s->rng);                           /* random phase at start-up */
        e->ph_pass = tx_rand(&s->rng);
        s->last_events++;
    }
}

static void vent_param(void *st, uint8_t id, uint8_t val)
{
    vent_t *s = (vent_t *)st;
    unsigned i;
    if (id == TX_PID_PARTICLES) {
        uint8_t lim = (uint8_t)(val < 1u ? 1u : val > NS ? NS : val);
        s->limit = lim;
        for (i = NS; i-- > lim; ) s->f[i].on = 0;               /* the limit shrank: the highest fans off */
    } else if (id == TX_PID_LEVEL) {
        s->level = tx_level_q15(val > 127u ? 127u : val);
    } else if (id == TX_PID_RATE) s->keep = tx_slow_of(val) ? tx_slow_keep(tx_slow_of(val)) : 0u;   /* (DIVIDE below
                                  * x1: the airflow's surge that much slower) */
    else
        set_param(s, id, val);
}

TX_AUDIO_CODE static void vent_render(void *st, int32_t *mix, unsigned n)
{
    vent_t *s = (vent_t *)st;
    unsigned i, j;
    int32_t *buf = s->buf;
    uint32_t held = 0;
    if (n > TX_BLOCK) n = TX_BLOCK;
    for (i = 0; i < n; i++) buf[i] = 0;
    /* the duct's airflow surges (block-rate AR(1), ~3 s: a held texture never loops), +-50 % at the extremes */
    if (tx_slow_tick(&s->sacc, s->keep)) {   /* (DIVIDE below x1: the surge that much slower) */
        s->air += (tx_rand_s15(&s->rng) * 1420) >> 15;
        s->air -= s->air >> 9;
        if (s->air > 16384) s->air = 16384;
        if (s->air < -16384) s->air = -16384;
    }
    /* the shared air band's gain this block (roar units): FLOW x the held fans' sum of (vel x the fan's air
     * share x the blade-pass wobble), x the surge, the sum clamped at 2.0 (the max scene stays inside the
     * overflow budget) */
    {
        int32_t g = 0;
        for (i = 0; i < NS; i++) {
            vent_fan_t *e = &s->f[i];
            if (!e->on) continue;
            held++;
            /* the wobble at block rate: the pass phase over this block's 256 samples (2^32 = one cycle) */
            e->ph_pass += e->f_pass * 97391u * 256u;
            {
                int32_t w = 32768 + (int32_t)(((int64_t)s->blade_q15 * tx_sin_q15(e->ph_pass)) >> 15);   /* 1 +- BLADE*sin */
                uint32_t vf = ((uint32_t)e->vel * 256u) / 100u;
                if (w < 0) w = 0;
                g += (int32_t)(((((uint64_t)s->flow_q15 * vf) >> 8) * (uint32_t)w * (uint32_t)e->gain_share) >> 23);
            }
        }
        g = (int32_t)(((int64_t)g * (32768 + s->air)) >> 15);
        g = (int32_t)(((int64_t)g * (uint64_t)s->level) >> 15);
        if (g > 65536) g = 65536;
        tx_noise_roar_add(&s->bed, g, buf, n);                          /* (gain 0 clears the state: idle = exact zero) */
    }
    /* the rotors' hum (f_rot + 2 f_rot), per fan: its level follows the fan's own air share and the duct's
     * surge (the motor's load is the air it moves) */
    for (i = 0; i < NS; i++) {
        vent_fan_t *e = &s->f[i];
        if (!e->on || !s->hum_q15) continue;
        {
            int32_t a = (int32_t)(((uint64_t)s->hum_q15 * (uint32_t)s->level) >> 15);
            uint32_t vf = ((uint32_t)e->vel * 256u) / 100u;
            a = (int32_t)(((uint64_t)a * vf) >> 8);
            a = (int32_t)(((uint64_t)a * (uint32_t)e->gain_share) >> 8);
            a = (int32_t)(((int64_t)a * (32768 + s->air)) >> 15);
            if (a > 16384) a = 16384;                           /* the hum stays under the air (the air is the sound) */
            if (!a) continue;
            {
                uint32_t p1 = e->ph_rot, p2 = p1 + 0x80000000u;  /* (2 x the phase, for the 2nd) */
                int32_t a2 = a >> 2;
                for (j = 0; j < n; j++) {
                    buf[j] += (a * tx_sin_q15(p1)) >> 7;
                    buf[j] += (a2 * tx_sin_q15(p2)) >> 7;
                    p1 += e->inc_rot;
                    p2 += e->inc_rot + e->inc_rot;
                }
                e->ph_rot = p1;
            }
        }
    }
    tx_trim(buf, n, OUT_TRIM);
    for (j = 0; j < n; j++) mix[j] += buf[j];
    s->now += n;
    s->quiet = (uint8_t)(!held && tx_noise_quiet(&s->bed) && !s->bed.gain);
}

static void vent_stats(const void *st, tx_stats_t *o)
{
    const vent_t *s = (vent_t *)st;
    unsigned i, nc = 0;
    for (i = 0; i < NS; i++) nc += s->f[i].on;
    o->particles = (uint16_t)nc;
    o->limit = s->limit;
    o->events = s->last_events;
    o->dropped = 0;
    o->steals = 0;
    o->total = s->total;
    o->quiet = s->quiet;
}

/* the worst case: every fan at full FLOW, the wobble full, the hum full */
static const char SCENE_MAX[] =
    TX_TEXT("0 particles 8\n0 param FLOW 127\n0 param BLADE 127\n0 param HUM 127\n"
    "0 on 53 127\n0 on 57 127\n0 on 60 127\n0 on 64 127\n0 on 67 127\n0 on 71 127\n0 on 74 127\n0 on 79 127\n"
    "3000 off 53\n3000 off 57\n3000 off 60\n3000 off 64\n3000 off 67\n3000 off 71\n3000 off 74\n3000 off 79\n"
    "4000 end\n");

const tx_engine_t tx_eng_vent = {
    "vent", TX_TEXT("Vent / extractor fan"), NP, PARAMS, NS, NS, TX_STATE_SIZE(vent_t), SCENE_MAX,
    vent_init, vent_key, vent_param, vent_render, vent_stats,
};

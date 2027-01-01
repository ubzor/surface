/* SPDX-License-Identifier: GPL-3.0-only */
/* Textura Relay: an electromechanical relay (an automation's contactor) switching on and off.
 *
 * A held key = one relay in the scene (up to NSRC = 8 at once), cycling at its own rate: a key's
 * note is the relay's speed (x2 per octave up, the geiger rule: high notes cycle faster). One cycle
 * is the armature's travel:
 *   make     the contacts close — the sharp snap (an N-wave transient ~0.5 ms, energy 2-5 kHz: the
 *            geiger counter's clicker family, smaller plates),
 *   break    the contacts open — the softer snap (-6 dB, ~0.7 ms) at +GAP (4 .. 60 ms, log: coil
 *            travel + the controller's timing).
 * Chattered contacts (CHATTER) rebound before seating: with a probability per cycle a small third
 * click ~2 ms after the make. The make click also kicks the housing — the relay's plastic body ring
 * at ~2.8 kHz (TONE: 0 = dry snaps alone .. the full clack; a decaying oscillator kicked at the
 * click's own sample, the geiger cabinet's pattern).
 * A relay that is ON (made, not yet broken) when its key releases sounds its break click at once
 * (the coil collapses). Idle is exact digital zero (no power, no sound).
 * Integers only: the Poisson cycle draws are -log2(u) times the mean gap (64-bit, per event); per
 * sample just the pulse bank and the housing oscillator. ~1.5 KB of state. */
#include "tx_engine.h"
#include "tx_rate.h"
#include "tx_core_trim.h"
#include "tx_core_vary.h"
#include "tx_core_pulse.h"
#include "tx_core_cloud.h"

#define OUT_TRIM 45300             /* output gain, Q12 (+33 dB): tap (one velocity-100 press) peak -13.4 dBFS
                                     * (the click sounds' convention, as geiger); the max scene's raw peak +7.6
                                     * dBFS stays inside the overflow budget (the raw check's +24.1) */

/* no two cycles alike (tx_core_vary.h): press level VARY_LO .. VARY_HI (tenths of a dB), tilt +-VARY_TILT
 * (snap vs housing), drift +-VARY_DRIFT */
#define VARY_LO -30
#define VARY_HI 20
#define VARY_TILT 30
#define VARY_DRIFT 20
#define VARY_SPLIT 2                /* the split's pole ~2 kHz (the snaps' energy under, the housing over) */

#define MAKE_DUR 20u                /* the make snap's length, samples (~0.5 ms: steel plates, a hard strike) */
#define BREAK_DUR 30u               /* the break snap (~0.7 ms: the contacts parting slower than they strike) */
#define CHATTER_DUR 14u             /* a bounce click's length */
#define MAKE_L2 (11 << 16)          /* the make snap's amplitude, log2 Q16 (2^11 Q15 at velocity 100) */
#define BREAK_L2 (9 << 16)          /* the break snap: -6 dB under the make */
#define CHATTER_L2 (6 << 16)        /* a bounce click: -18 dB under the make */
#define CHATTER_OFF_MS 2u           /* the bounce lands ~2 ms after the make (the contact's rebound) */
#define CH_MAX (1 << 15)           /* the housing ring's saturation (Q23): ch_amp <= 2^15 keeps ch_amp x BODY_DECAY16
                                     * under 2^31 (the geiger cabinet's rule) */
#define BODY_INC 272696336u         /* 2^32 x 2800 / 44100: the housing ring (plastic relay body, by ear) */
#define BODY_DECAY16 65350u         /* the per-sample decay factor, Q16: tau ~8 ms (the ring dies in ~30 ms) */
#define NSRC 8u                     /* relays at once */
#define GAP_OCT 256172              /* the GAP knob's span, log2 Q16: 4 .. 60 ms = log2(15) oct */
#define RATE_OCT 348765             /* the RATE knob's span, log2 Q16: 0.5 .. 20 /s = log2(40) oct */

enum { P_RATE, P_GAP, P_TONE, P_CHATTER, NP };

static const tx_param_t PARAMS[NP] = {
    {"RATE", 127, 40, TX_TEXT("the reference relay's cycle rate (C4): 0.5 .. 20 /s (log; keys x2 per octave up)")},
    {"GAP", 127, 64, TX_TEXT("the make click to the break click: 4 .. 60 ms (log)")},
    {"TONE", 127, 96, TX_TEXT("the housing's ring (~2.8 kHz, the plastic body): 0 = dry snaps alone .. the full clack")},
    {"CHATTER", 127, 24, TX_TEXT("worn contacts: 0 .. 40 % of cycles, a bounce click ~2 ms after the make")},
};

typedef struct {
    uint8_t note, vel, held, state;   /* state: 0 = broken (off), 1 = made (on, its break pending) */
    uint8_t pad[3];
    uint32_t next;                    /* the next make click's sample time (absolute) */
    uint32_t mean;                    /* the mean cycle gap, samples */
} relay_src_t;

typedef struct {
    tx_pulses_t clicks;               /* the snap voices (8 slots; the snaps last <1 ms, so they never pile) */
    tx_vary_t vy;
    tx_dcblock_t hp;
    relay_src_t src[NSRC];
    tx_rng_t rng;                     /* the Poisson cycle draws + the chatter + the characters */
    int32_t buf[TX_BLOCK];
    uint32_t now;                     /* the sample clock (wraps at 2^32; compared by difference) */
    int32_t rate_q8;                  /* RATE at C4, Q8 cycles/s */
    uint32_t gap_s;                   /* GAP: make -> break, samples */
    int32_t tone_wet;                 /* Q15 (0 = the dry snaps alone) */
    int32_t chatter_q16;              /* the bounce's probability, Q16 (0 .. 40 %) */
    uint32_t keep;                    /* DIVIDE below x1 (TX_PID_RATE): a cycle's make kept with this chance (Q32; a
                                       * thinned Poisson stream stays Poisson at the slower rate). 0: x1 */
    uint32_t ch_phase;                /* the housing oscillator's phase */
    int32_t ch_amp;                   /* the housing's amplitude (Q23) */
    int32_t ch_kick;                  /* the kicks waiting for their make click's sample (same-block strikes sum) */
    uint16_t ch_wait;                 /* that make click's sample in the block, +1 (0 = none) */
    int32_t level;                    /* Q15 */
    uint8_t p[NP], limit, quiet;
    uint16_t last_events, last_dropped;
    uint32_t total;                   /* cycles fired since init */
} relay_t;

/* an exponential draw of mean mean (samples): -ln(u) x mean */
static uint32_t relay_exp(relay_t *s, uint32_t mean)
{
    uint32_t ln = (tx_neglog2_q12(tx_rand(&s->rng)) * TX_LN2_Q12) >> 12;
    uint64_t d = ((uint64_t)ln * mean) >> 12;
    return d > 0x7FFFFFFFu ? 0x7FFFFFFFu : (uint32_t)d + 1u;
}

static void set_param(relay_t *s, unsigned id, unsigned v)
{
    if (id >= NP) return;
    if (v > PARAMS[id].max) v = PARAMS[id].max;
    s->p[id] = (uint8_t)v;
    switch (id) {
    case P_RATE: s->rate_q8 = (int32_t)tx_knob_exp(v, 128u, RATE_OCT); break;   /* 0.5 /s Q8 .. 20 /s */
    case P_GAP: {
        uint32_t ms = tx_knob_exp(v, 4u, GAP_OCT);
        s->gap_s = (ms * TX_FS) / 1000u;                     /* 4 .. 60 ms: the product under 2^32 */
        break;
    }
    case P_TONE: s->tone_wet = (int32_t)(v * 32768u / 127u); break;
    case P_CHATTER: s->chatter_q16 = (int32_t)((v * 26214u) / 127u); break;   /* v/127 x 40 %, Q16 (32-bit: under 2^32) */
    default: break;
    }
}

static void relay_init(void *st, uint32_t seed)
{
    relay_t *s = (relay_t *)st;
    unsigned i;
    tx_zero(st, sizeof *s);
    tx_rng_seed(&s->rng, seed);
    tx_pulses_init(&s->clicks);
    s->level = tx_level_q15(100);
    s->quiet = 1;
    s->limit = NSRC;
    for (i = 0; i < NP; i++) set_param(s, i, PARAMS[i].def);
    tx_vary_init(&s->vy, seed, VARY_LO, VARY_HI, VARY_TILT, VARY_DRIFT, VARY_SPLIT);
}

/* the relay's mean cycle gap for a note: the base rate x 2 per octave up (the geiger rule). The 64-bit product is
 * bounded (rate_q8 <= 5120 x 2^(1 + 67/12) ~ 475k, Q8 cycles/s), so the division itself stays 32-bit (no libgcc
 * on the device: no 64-bit /) */
static uint32_t src_mean(const relay_t *s, uint8_t note)
{
    uint64_t r64 = ((uint64_t)s->rate_q8 * tx_exp2((16 << 16) + (int32_t)(note - 60) * 5461)) >> 16;
    uint32_t rate = (uint32_t)r64;
    if (!rate) return 0;
    return ((uint32_t)TX_FS * 256u) / rate + 1u;   /* 44100 x 256 = 11289600 < 2^32 */
}

static void relay_key(void *st, uint8_t note, uint8_t vel, uint8_t on)
{
    relay_t *s = (relay_t *)st;
    unsigned i, pick = NSRC;
    if (on && vel) tx_vary_press(&s->vy);
    if (!on) {
        for (i = 0; i < NSRC; i++)
            if (s->src[i].held && s->src[i].note == note) {
                relay_src_t *e = &s->src[i];
                e->held = 0;
                if (e->state) {                        /* the coil collapses: the break click at once (it had made) */
                    uint32_t vf = ((uint32_t)e->vel * 256u) / 100u;
                    int32_t amp = (int32_t)(((uint64_t)(1u << 9) * vf * (uint32_t)s->level) >> 25);
                    tx_pulse_start(&s->clicks, TX_PULSE_SHAPE_NWAVE, BREAK_DUR, amp > 32767 ? 32767 : amp, 0);
                }
                e->state = 0;
            }
        return;
    }
    {   /* the same key again, else a free relay (only under the PARTICLES limit) */
        unsigned lim = s->limit < NSRC ? s->limit : NSRC;
        for (i = 0; i < lim && pick == NSRC; i++)
            if (s->src[i].held && s->src[i].note == note) pick = i;
        for (i = 0; i < lim && pick == NSRC; i++)
            if (!s->src[i].held) pick = i;
    }
    if (pick == NSRC) return;                            /* the limit's relays are all busy: no more controllers */
    {
        relay_src_t *e = &s->src[pick];
        e->note = note; e->vel = vel ? vel : 1u; e->held = 1; e->state = 0;
        e->mean = src_mean(s, note);
        e->next = s->now;                                /* its first make at once (the coil is energized on the press) */
    }
}

static void relay_param(void *st, uint8_t id, uint8_t val)
{
    relay_t *s = (relay_t *)st;
    unsigned i;
    if (id == TX_PID_PARTICLES) {
        uint8_t lim = (uint8_t)(val < 1u ? 1u : val > NSRC ? NSRC : val);
        s->limit = lim;
        /* the limit shrank: the highest relays out (no click: a relay only sounds at its events) */
        for (i = NSRC; i-- > lim; )
            if (s->src[i].held) { s->src[i].held = 0; s->src[i].state = 0; }
    } else if (id == TX_PID_LEVEL) {
        s->level = tx_level_q15(val > 127u ? 127u : val);
    } else if (id == TX_PID_RATE) {
        s->keep = tx_slow_of(val) ? tx_slow_keep(tx_slow_of(val)) : 0u;   /* (DIVIDE below x1: the cycles that much
                                                                           * rarer) */
        tx_vary_rate(&s->vy, val);                            /* (the drift slower too) */
    } else
        set_param(s, id, val);
}

/* fire one cycle at sample offset off into the block: the make + the break + (maybe) the bounce,
 * and the housing's kick at the make's own sample. Amplitudes: base (Q15) x the velocity's fraction
 * (Q8 of 100) x the level (Q15), the product >> 25 back to Q15 */
static void fire_cycle(relay_t *s, unsigned off, relay_src_t *e)
{
    uint32_t vf = ((uint32_t)e->vel * 256u) / 100u;
    int32_t a_make = (int32_t)(((uint64_t)(1u << 11) * vf * (uint32_t)s->level) >> 25);
    int32_t a_break = (int32_t)(((uint64_t)(1u << 9) * vf * (uint32_t)s->level) >> 25);
    int32_t a_ch = (int32_t)(((uint64_t)(1u << 6) * vf * (uint32_t)s->level) >> 25);
    tx_pulse_start(&s->clicks, TX_PULSE_SHAPE_NWAVE, MAKE_DUR, a_make > 32767 ? 32767 : a_make, off);
    tx_pulse_start(&s->clicks, TX_PULSE_SHAPE_NWAVE, BREAK_DUR, a_break > 32767 ? 32767 : a_break,
                   (uint32_t)off + s->gap_s);
    if (s->chatter_q16 && (int32_t)(tx_rand(&s->rng) >> 16) < s->chatter_q16)
        tx_pulse_start(&s->clicks, TX_PULSE_SHAPE_NWAVE, CHATTER_DUR, a_ch,
                       (uint32_t)off + (CHATTER_OFF_MS * TX_FS) / 1000u);
    if (s->tone_wet) {                                 /* the housing, kicked at the make's own sample */
        uint32_t kick = ((uint32_t)s->tone_wet * e->vel) / 192u;  /* full TONE at velocity 100: ~-24 dBFS raw (32-bit: under 2^32) */
        if (s->ch_wait) s->ch_kick += kick;            /* a second make in the same block: the energy sums
                                                         at the first's sample (the geiger cabinet's pattern) */
        else { s->ch_kick = (int32_t)kick; s->ch_wait = (uint16_t)(off + 1u); }
        if (s->ch_kick > (int32_t)CH_MAX) s->ch_kick = (int32_t)CH_MAX;
    }
    e->state = 1;
}

TX_AUDIO_CODE static void relay_render(void *st, int32_t *mix, unsigned n)
{
    relay_t *s = (relay_t *)st;
    unsigned i, j, ev = 0;
    if (n > TX_BLOCK) n = TX_BLOCK;
    {   /* the cycles whose make falls in this block */
        for (i = 0; i < NSRC; i++) {
            relay_src_t *e = &s->src[i];
            unsigned guard = 0;
            if (!e->held || !e->mean) continue;
            while ((int32_t)(e->next - s->now) < (int32_t)n && guard++ < 32u) {
                if (s->keep && tx_rand(&s->rng) >= s->keep) {    /* (DIVIDE below x1: the candidate cycle lost, the
                                                                  * next make waits) */
                    e->next += relay_exp(s, e->mean);
                    continue;
                }
                uint32_t off = e->next - s->now;
                ev++;
                fire_cycle(s, off, e);
                e->next += relay_exp(s, e->mean);
            }
        }
    }
    s->now += n;
    s->last_events = (uint16_t)ev;
    s->total += ev;
    if (!ev && !tx_pulses_active(&s->clicks) && !s->ch_amp && !s->ch_wait && !s->hp.x1 && !s->hp.y1) return;
    for (j = 0; j < n; j++) s->buf[j] = 0;
    tx_pulses_add(&s->clicks, s->buf, n);
    for (j = 0; j < n; j++) {
        if (s->ch_wait && (uint16_t)(j + 1u) == s->ch_wait) {   /* the make click's own sample */
            s->ch_wait = 0;
            s->ch_amp += s->ch_kick;
            s->ch_kick = 0;
            if (s->ch_amp > CH_MAX) s->ch_amp = CH_MAX;
        }
        s->buf[j] += (s->ch_amp * tx_sin_q15(s->ch_phase)) >> 15;
        s->ch_phase += BODY_INC;
        s->ch_amp = (s->ch_amp * (int32_t)BODY_DECAY16) >> 16;
    }
    tx_vary_block(&s->vy, s->buf, n);
    tx_trim(s->buf, n, OUT_TRIM);
    tx_dcblock_add(&s->hp, s->buf, mix, n);
    s->quiet = (uint8_t)(!s->ch_amp && !s->ch_wait && !s->hp.x1 && !s->hp.y1 && !tx_pulses_active(&s->clicks));
}

static void relay_stats(const void *st, tx_stats_t *o)
{
    const relay_t *s = (const relay_t *)st;
    unsigned i, nheld = 0;
    for (i = 0; i < NSRC; i++) nheld += s->src[i].held;
    o->particles = (uint16_t)nheld;
    o->limit = s->limit;
    o->events = s->last_events;
    o->dropped = 0;
    o->steals = 0;
    o->total = s->total;
    o->quiet = s->quiet;
}

/* the worst case: every relay at the fastest rate, the break on top of the make (GAP minimum), the
 * housing ringing full, the contacts bouncing every cycle */
static const char SCENE_MAX[] =
    TX_TEXT("0 particles 8\n0 param RATE 127\n0 param GAP 0\n0 param TONE 127\n0 param CHATTER 127\n"
    "0 on 53 127\n0 on 57 127\n0 on 60 127\n0 on 64 127\n0 on 67 127\n0 on 71 127\n0 on 74 127\n0 on 79 127\n"
    "3000 off 53\n3000 off 57\n3000 off 60\n3000 off 64\n3000 off 67\n3000 off 71\n3000 off 74\n3000 off 79\n"
    "4000 end\n");

const tx_engine_t tx_eng_relay = {
    "relay", TX_TEXT("Relay click"), NP, PARAMS, NSRC, NSRC, TX_STATE_SIZE(relay_t), SCENE_MAX,
    relay_init, relay_key, relay_param, relay_render, relay_stats,
};

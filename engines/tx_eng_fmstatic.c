/* SPDX-License-Identifier: GPL-3.0-only */
/* Textura FM static: an FM receiver on an empty part of the dial — the hiss, the crackle, the squelch barks.
 *
 * A held key = one receiver on at that place on the dial (F3 .. G5 = 87.5 .. 108 MHz); release turns it off.
 * Idle is exact digital zero (a receiver that is off emits nothing). What you hear from a receiver on an empty
 * part of the dial:
 *   hiss     the receiver's noise floor: the front-end's white noise through its IF band and the FM demodulator.
 *            One shared band (the dial's hiss); the held receivers' shares add into its level. It swells (a
 *            slow random gain dip, down to -6 dB, redrawn every block and smoothed) as the receiver drifts.
 *   crackle  outside impulsive interference (ignition, contactors, electronics): the events arrive as a Poisson
 *            process (the rate is the CRACKLE knob, live for the receivers on), each event a burst of pops,
 *            tens of ms long. The independent channels superpose: the sum of Poisson processes is one Poisson
 *            process at the sum of the rates (the Geiger counter's rule).
 *   squelch  the receiver's muting gate (SQUELCH): the gate hears the total noise now (the hiss's effective
 *            level + the pops sounding this block); when it falls below the threshold the receiver closes
 *            (digital silence, a 2-block hold-off, no chatter) and noise bursts break it open again. 0 = the
 *            gate off; at the top the threshold sits above the noise floor and the receiver mutes itself
 *            unless the loudest bursts push through: the barking.
 * The key's note is the place on the dial: each has its own interference signature (drawn once from the note:
 * x0.5 .. x2 the crackle activity, x0.7 .. x1.4 the hiss share). The press velocity is the receiver's
 * sensitivity (25 % .. 200 % of its hiss and its event rate — a sensitive receiver hears more, so its noise
 * breaks the gate open more often).
 * Integers only: the Poisson draws are -ln(u) (one table lookup) times the mean gap (64-bit, per event);
 * per sample just the noise band and the pulse bank. ~1.5 KB of state. */
#include "tx_engine.h"
#include "tx_rate.h"
#include "tx_core_noise.h"
#include "tx_core_pulse.h"
#include "tx_core_trim.h"

#define OUT_TRIM 17900              /* output gain, Q12 (+12.8 dB): hold (C4 held at the defaults) peak -11.6 dBFS
                                     * (RMS -37.0 over the file) at LEVEL 100; the tap's peak -28.0, the max scene's raw
                                     * peak +18.8 (under the overflow check's +24; the limiter keeps the renders at -2) */

#define POP_DUR 16u                 /* one pop: a full NWAVE cycle at fs / 16 (~2.8 kHz) — rounder and lower than
                                     * the counter's ~3.4 kHz snap (a radio's crackle, not a clicker's) */
#define POP_L2 (10 << 16)           /* a pop's amplitude, log2 Q16 (2^10 = 1024 Q15 at LEVEL 100, ~-30 dBFS before
                                     * the trim; +-3 dB across pops) */
#define NCH 8u                      /* receivers at once (held keys) */

#define HISS_OCT 983040             /* the HISS knob: 15 octaves of the bed's gain (Q15 1 .. 32768) */
#define CRACK_OCT 452650            /* the CRACKLE knob: x120 of the event rate (0.2 .. 24 /s, the Geiger's RATE law) */
#define SQ_OCT 905000               /* the SQUELCH knob: the gate's threshold in bed units (2 .. ~27700) */
#define BR_OCT 241396               /* the BRIGHT knob: the band's centre (700 .. 9000 Hz) */
#define BED_Q 13u                   /* the band's Q x 16 (Q 0.8: wide, an IF band) */
#define FLICK_DEPTH 16384           /* the hiss's swell: a random gain dip down to -6 dB, per block, smoothed */
#define SQ_HOLD 2u                  /* the gate's hold-off: the energy below the half threshold this many blocks
                                      * before it closes (no chatter on the block's grid) */

enum { P_HISS, P_CRACKLE, P_SQUELCH, P_BRIGHT, NP };

static const tx_param_t PARAMS[NP] = {
    {"HISS", 127, 64, TX_TEXT("the receiver's noise floor: the hiss's level (log; 0 = off .. 127 = full)")},
    {"CRACKLE", 127, 40, TX_TEXT("the outside interference: the crackle bursts' rate, live for the receivers on: 0 = none .. ~24 /s (log)")},
    {"SQUELCH", 127, 50, TX_TEXT("the muting gate: 0 = off (always open) .. 127 = the threshold above the noise floor (the receiver mutes itself; only the loudest bursts break through: the barking)")},
    {"BRIGHT", 127, 96, TX_TEXT("the receiver's filter: muffled .. bright (the hiss's band centre, 700 .. 9000 Hz, log)")},
};

typedef struct {
    uint32_t next;        /* the next interference event's absolute sample time (wraps at 2^32) */
    uint32_t mean;        /* the events' mean gap, samples (0 = no interference: CRACKLE 0) */
    uint32_t burst_until; /* the current burst's end (absolute sample time) */
    uint32_t next_pop;    /* the next pop's time (absolute sample time) */
    uint32_t pop_mean;    /* the pops' mean gap inside the burst, samples */
    uint16_t n_left;      /* the pops still in the current burst */
    uint16_t hiss_mul;    /* the note's hiss share, Q8 (0.7 .. 1.4: over 1.0, so not a uint8) */
    uint16_t crack_mul;   /* the note's crackle activity, Q8 (0.5 .. 2.0) */
    uint8_t note, held, vel;   /* vel 1..127 */
} fm_ch_t;

typedef struct {
    tx_pulses_t pops;          /* the crackle's pops (8 slots; the PARTICLES limit) */
    tx_noise_t bed;            /* the hiss: one shared band, the held receivers' sum of shares */
    fm_ch_t ch[NCH];
    tx_rng_t rng_e;            /* the Poisson draws (the events' and the pops' gap times) */
    tx_rng_t rng_c;            /* the bursts' character (the length, the count, the pops' amplitudes) */
    int32_t buf[TX_BLOCK];     /* this instance's sum, before the gate */
    uint32_t now;              /* the sample clock (wraps; compared by unsigned difference) */
    int32_t bed_target;        /* Q15: the bed's gain target (the held receivers' sum of shares) */
    int32_t thresh;            /* the squelch's open threshold (Q15 bed units; 0 = the gate off) */
    uint32_t pop_energy;       /* the pops' energy sounding this block (into the gate's E) */
    uint32_t rate_base_q8;     /* CRACKLE: the reference event rate, Q8 events/s (0 = none) */
    uint32_t keep;             /* DIVIDE below x1 (TX_PID_RATE): an interference event kept with this chance (Q32;
                                 * a thinned Poisson stream stays Poisson at the slower rate). 0: x1 */
    int32_t level;             /* Q15 */
    uint8_t open;              /* the squelch's state now (1 = passing sound) */
    uint8_t low_blocks;        /* the blocks the energy has been below the half threshold */
    uint8_t p[NP], limit, quiet, rr, koff;
    uint16_t last_events, last_dropped;
    uint32_t total;            /* pops fired since init */
    uint32_t denied;           /* pops denied by the PARTICLES limit (since init) */
} fmstatic_t;

/* an exponential draw of mean mean (samples): -ln(u) x mean (event rate: 64-bit product) */
static uint32_t fm_exp(fmstatic_t *s, uint32_t mean)
{
    uint32_t ln = (tx_neglog2_q12(tx_rand(&s->rng_e)) * TX_LN2_Q12) >> 12;   /* -ln u, Q12 (<= 22.2) */
    uint64_t d = ((uint64_t)ln * mean) >> 12;
    return d > 0x7FFFFFFFu ? 0x7FFFFFFFu : (uint32_t)d;
}

/* the note's interference signature, deterministic from the note (the place on the dial) */
static void note_char(uint8_t note, uint16_t *hiss_mul, uint16_t *crack_mul)
{
    tx_rng_t r;
    tx_rng_seed(&r, note);
    *hiss_mul = 179u + (tx_rand(&r) >> 9) % 180u;                /* Q8: 0.70 .. 1.39 */
    *crack_mul = 128u + (tx_rand(&r) >> 9) % 385u;               /* Q8: 0.50 .. 1.99 */
}

/* the held receivers' sum of shares into the bed's gain target (Q15): each = HISS x the note's share x
 * the sensitivity (vel / 64) */
static void bed_recompute(fmstatic_t *s)
{
    uint32_t g_base = s->p[P_HISS] ? tx_knob_exp(s->p[P_HISS], 1u, HISS_OCT) : 0u;
    int32_t g = 0;
    unsigned i;
    for (i = 0; i < NCH; i++) {
        fm_ch_t *c = &s->ch[i];
        if (!c->held) continue;
        g += (int32_t)(((uint64_t)g_base * (uint32_t)c->hiss_mul * ((uint32_t)c->vel << 2)) >> 16);
    }
    s->bed_target = g > 32768 ? 32768 : g;
    tx_noise_level(&s->bed, s->bed_target);
}

/* each held receiver's events' mean gap, from CRACKLE x the note's activity x the sensitivity (vel / 64) */
static void ch_rates(fmstatic_t *s)
{
    unsigned i;
    for (i = 0; i < NCH; i++) {
        fm_ch_t *c = &s->ch[i];
        uint64_t r8;
        if (!c->held) continue;
        r8 = ((uint64_t)s->rate_base_q8 * (uint32_t)c->crack_mul * ((uint32_t)c->vel << 2)) >> 16;
        c->mean = r8 ? (TX_FS << 8) / (uint32_t)r8 : 0u;
    }
}

/* an interference event at block-relative time off: a burst of pops (a new event takes over the channel's
 * burst: at high rates the bursts merge, as dense interference does) */
static void start_burst(fmstatic_t *s, fm_ch_t *c, uint32_t off)
{
    uint32_t dur_ms = 5u + (tx_rand(&s->rng_c) >> 16) % 56u;      /* 5 .. 60 ms */
    c->burst_until = s->now + off + dur_ms * 44u;                 /* (x 44 ~ fs / 1000) */
    c->n_left = (uint16_t)(2u + (tx_rand(&s->rng_c) >> 16) % 47u); /* 2 .. 48 pops */
    c->pop_mean = 22u + (tx_rand(&s->rng_c) >> 16) % 133u;         /* 0.5 .. 3.5 ms */
    c->next_pop = s->now + off;
}

/* one pop of a burst (denied when every slot of the bank is already sounding) */
static void fire_pop(fmstatic_t *s, uint32_t off)
{
    int32_t amp_l2, a;
    if (tx_pulses_active(&s->pops) >= s->limit) { s->denied++; return; }   /* PARTICLES: pops at once */
    amp_l2 = POP_L2 + (int32_t)(((int64_t)32768 * tx_rand_s15(&s->rng_c)) >> 15);   /* +-3 dB across pops */
    a = (int32_t)(((uint64_t)tx_exp2(amp_l2) * (uint32_t)s->level) >> 15);   /* per event: 64-bit product */
    if (!a) return;
    tx_pulse_start(&s->pops, TX_PULSE_SHAPE_NWAVE, POP_DUR, a, off);
    s->pop_energy += (uint32_t)a;    /* a pop of amplitude a sounds as loud as the bed at gain a: it counts in full */
    s->total++;
    s->last_events++;
}

static void set_param(fmstatic_t *s, unsigned id, unsigned v)
{
    if (id >= NP) return;
    if (v > PARAMS[id].max) v = PARAMS[id].max;
    s->p[id] = (uint8_t)v;
    switch (id) {
    case P_HISS: bed_recompute(s); break;
    case P_CRACKLE:
        s->rate_base_q8 = v ? tx_knob_exp(v, 51u, CRACK_OCT) : 0u;   /* Q8 events/s: 0.2 .. ~24 */
        ch_rates(s);                                                /* live: the receivers on follow the knob */
        break;
    case P_SQUELCH: s->thresh = v ? (int32_t)tx_knob_exp(v, 2u, SQ_OCT) : 0; break;
    case P_BRIGHT: tx_noise_band(&s->bed, tx_knob_exp(v, 700u, BR_OCT), BED_Q, TX_NOISE_BAND); break;
    default: break;
    }
}

static void fm_init(void *st, uint32_t seed)
{
    fmstatic_t *s = (fmstatic_t *)st;
    uint8_t *b = (uint8_t *)st;
    unsigned i;
    tx_zero(b, sizeof *s);
    tx_pulses_init(&s->pops);
    tx_noise_init(&s->bed, seed ^ 0xA5A5u);
    tx_noise_flicker(&s->bed, FLICK_DEPTH);
    tx_rng_seed(&s->rng_e, seed);
    tx_rng_seed(&s->rng_c, seed ^ 0x5E155Eu);
    for (i = 0; i < NP; i++) set_param(s, i, PARAMS[i].def);
    s->level = tx_level_q15(100);
    s->limit = NCH;
    s->open = 1;
    s->quiet = 1;
}

static void fm_key(void *st, uint8_t note, uint8_t vel, uint8_t on)
{
    fmstatic_t *s = (fmstatic_t *)st;
    unsigned i, pick = NCH;
    fm_ch_t *c;
    if (!on) {
        for (i = 0; i < NCH; i++)
            if (s->ch[i].held && s->ch[i].note == note) {
                s->ch[i].held = 0;
                s->ch[i].n_left = 0;           /* the receiver off: its burst is over too */
            }
        bed_recompute(s);                      /* the dial's hiss without it */
        return;
    }
    if (!vel) vel = 1;
    for (i = 0; i < NCH && pick == NCH; i++)   /* the same key again, else a free receiver */
        if (s->ch[i].held && s->ch[i].note == note) pick = i;
    for (i = 0; i < NCH && pick == NCH; i++)
        if (!s->ch[i].held) pick = i;
    if (pick == NCH) pick = s->rr++ % NCH;     /* all receivers in: the next in turn */
    c = &s->ch[pick];
    c->note = note; c->held = 1; c->vel = (uint8_t)vel;
    note_char(note, &c->hiss_mul, &c->crack_mul);
    {   /* its events' rate: CRACKLE x the note's activity x the sensitivity */
        uint64_t r8 = ((uint64_t)s->rate_base_q8 * (uint32_t)c->crack_mul * ((uint32_t)vel << 2)) >> 16;
        c->mean = r8 ? (TX_FS << 8) / (uint32_t)r8 : 0u;
    }
    /* the first event waits the honest exponential time (mean 1 / R) */
    c->next = s->now + s->koff + (c->mean ? fm_exp(s, c->mean) : 0u);
    s->koff = 0;
    bed_recompute(s);
}

static void fm_param(void *st, uint8_t id, uint8_t val)
{
    fmstatic_t *s = (fmstatic_t *)st;
    if (id == TX_PID_KEYAT) { s->koff = val; return; }                   /* (a press's own sample) */
    if (id == TX_PID_PARTICLES) s->limit = (uint8_t)(val < 1u ? 1u : val > TX_PULSES ? TX_PULSES : val);
    else if (id == TX_PID_LEVEL) s->level = tx_level_q15(val > 127u ? 127u : val);
    else if (id == TX_PID_RATE) s->keep = tx_slow_of(val) ? tx_slow_keep(tx_slow_of(val)) : 0u;   /* (DIVIDE below x1:
                                                                            * the crackle's events that much rarer) */
    else
        set_param(s, id, val);
}

TX_AUDIO_CODE static void fm_render(void *st, int32_t *mix, unsigned n)
{
    fmstatic_t *s = (fmstatic_t *)st;
    unsigned i, j, any = 0;
    uint32_t den0;
    int32_t *buf = s->buf;
    if (n > TX_BLOCK) n = TX_BLOCK;
    for (i = 0; i < n; i++) buf[i] = 0;

    /* the interference: the events' arrivals (the Poisson processes of the receivers on), the bursts' pops */
    for (i = 0; i < NCH; i++) any |= s->ch[i].held;
    s->last_events = 0;
    s->pop_energy = 0;
    den0 = s->denied;
    for (i = 0; i < NCH; i++) {
        fm_ch_t *c = &s->ch[i];
        unsigned guard = 0;
        if (!c->held) continue;
        if (c->mean) {
            if (c->next < s->now) c->next = s->now;      /* (the guard ran out once: re-anchor, never lose a receiver) */
            while ((c->next - s->now) < n && guard++ < 8u) {
                if (s->keep && tx_rand(&s->rng_e) >= s->keep) {   /* (DIVIDE below x1: the candidate lost, its successor
                                                                    * waits: the crackle that much rarer) */
                    c->next += fm_exp(s, c->mean) + 1u;
                    continue;
                }
                start_burst(s, c, c->next - s->now);
                c->next += fm_exp(s, c->mean) + 1u;      /* (+1: a zero gap would not advance) */
            }
        }
        if (c->n_left) {
            guard = 0;
            while (c->n_left && (c->next_pop - s->now) < n && guard++ < 32u) {
                fire_pop(s, c->next_pop - s->now);
                c->n_left--;
                c->next_pop += fm_exp(s, c->pop_mean) + 1u;
                if (c->next_pop >= c->burst_until) c->n_left = 0;
            }
            if (c->next_pop >= c->burst_until) c->n_left = 0;
        }
    }
    s->now += n;

    /* the receiver's output: the hiss band and the pops. The band always advances (its gain's glide and the
     * flicker) so the gate hears the noise building while closed: the hiss pops in when it reopens */
    tx_noise_add(&s->bed, buf, n);
    tx_pulses_add(&s->pops, buf, n);
    if (!s->open) {
        for (j = 0; j < n; j++) buf[j] = 0;              /* the gate closed: digital silence */
    } else {
        tx_trim(buf, n, OUT_TRIM);
        for (j = 0; j < n; j++) mix[j] += buf[j];
    }

    /* the squelch: the gate's decision for the next block (the total noise this block: the bed's effective
     * gain + the pops sounding) */
    {
        uint32_t e = (uint32_t)(((uint64_t)(uint32_t)s->bed.gain * (uint32_t)s->bed.flick) >> 15) + s->pop_energy;
        if (!s->thresh) s->open = 1;
        else if (e >= (uint32_t)s->thresh) { s->open = 1; s->low_blocks = 0; }
        else if (e < (uint32_t)(s->thresh >> 1)) {
            if (s->low_blocks < 255u) s->low_blocks++;
            if (s->low_blocks >= SQ_HOLD) s->open = 0;
        } else
            s->low_blocks = 0;
    }
    s->last_dropped = (uint16_t)(s->denied - den0);
    s->quiet = (uint8_t)(!any && tx_noise_quiet(&s->bed) && !tx_pulses_active(&s->pops));
}

static void fm_stats(const void *st, tx_stats_t *o)
{
    const fmstatic_t *s = (const fmstatic_t *)st;
    o->particles = (uint16_t)tx_pulses_active(&s->pops);
    o->limit = s->limit;
    o->events = s->last_events;
    o->dropped = s->last_dropped;
    o->steals = 0;
    o->total = s->total;
    o->quiet = s->quiet;
}

/* the worst case: every receiver on at the loudest hiss, the fastest crackle, the gate off (always open),
 * nothing to spare against the pulse bank */
static const char SCENE_MAX[] =
    TX_TEXT("0 particles 8\n0 param HISS 127\n0 param CRACKLE 127\n0 param SQUELCH 0\n0 param BRIGHT 127\n"
    "0 on 53 127\n0 on 57 127\n0 on 60 127\n0 on 64 127\n0 on 67 127\n0 on 71 127\n0 on 74 127\n0 on 79 127\n"
    "3000 off 53\n3000 off 57\n3000 off 60\n3000 off 64\n3000 off 67\n3000 off 71\n3000 off 74\n3000 off 79\n"
    "4000 end\n");

const tx_engine_t tx_eng_fmstatic = {
    "fmstatic", TX_TEXT("FM static"), NP, PARAMS, TX_PULSES, TX_PULSES, TX_STATE_SIZE(fmstatic_t), SCENE_MAX,
    fm_init, fm_key, fm_param, fm_render, fm_stats,
};

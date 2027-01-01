/* SPDX-License-Identifier: GPL-3.0-only */
/* Textura Boil: boiling liquid. Keys place nucleation sites, each one bubbles at its own size.
 *
 * A key press makes the site gulp (a burst of 3 bubbles); a held key keeps bubbling at RATE, the rate
 * surging (SURGE: two random processes, ~0.5 and ~4 Hz, the rate's log2 modulated exponentially, as
 * stream's EDDY). Each key is a bubble size: the radius at C4 is SIZE (at VISCOSITY 0), one semitone
 * higher = a 2^(1/12) smaller bubble (pitch f0 = 3.28 m/s / a). Each bubble is a BUBBLE hero: a Minnaert
 * ring at f0 with the core's damping, amplitude ~ a^0.5 (the references' energy is dominated by the bubbles
 * near the site's own size; a^1.5 made the rare biggest bubbles the sound's loudest part: the "muffled
 * tank"). The bubbles that do not become heroes (too quiet, or every hero louder) deposit
 * energy A^2 fs / (4d) into a band at the bubbles' mean Minnaert frequency (Campbell: sum A^2 / 4d):
 * the overlap field. Dense boiling saturates the hero pool and the bed becomes the sound; sparse
 * boiling has a nearly silent bed and individual gurgles.
 * VISCOSITY: 0 = water .. 127 = a viscous liquid. Gas escapes a viscous liquid in bigger, rarer
 * bubbles: the radius x1 .. x8 (pitch down up to ~2 octaves, the bubbles louder and slower), the rate
 * x1 .. /10, the bed's gain x1 .. x0.25 (microbubble collapse is rare in a viscous liquid), the surface
 * rise dying out (a big bubble climbing slowly through a thick liquid keeps its pitch: no "oo-to-ah").
 * Measured against the references (boiling water): both live in the 200-1000 Hz band (3 .. 16 mm
 * bubbles), the active one's 546 Hz peak = a ~6 mm bubble, ~6-8 gurgles/s with clustered onsets
 * (the surges), no energy above 1 kHz past 2 %. */
#include "tx_engine.h"
#include "tx_core_trim.h"
#include "tx_core_vary.h"
#include "tx_core_cloud.h"
#include "tx_core_bubble.h"
#include "tx_core_noise.h"

#define OUT_TRIM 16384              /* output gain, Q12 (+12 dB): a held key at the defaults integrated ~ -27 LUFS
                                     * (the loudness convention: ~ -26 LUFS sustained, as stream and fluor) */

/* no two presses alike (tx_core_vary.h): press level VARY_LO .. VARY_HI, tilt +-VARY_TILT, drift +-VARY_DRIFT
 * (tenths of a dB), the tilt's corner VARY_SPLIT. OUT_TRIM is trimmed back so the mean of 8 presses
 * stays on its loudness */
#define VARY_LO -60
#define VARY_HI 10
#define VARY_TILT 60
#define VARY_DRIFT 20
#define VARY_SPLIT 1

enum { P_SIZE, P_VIS, P_RATE, P_SPREAD, P_SURGE, NP };

static const tx_param_t PARAMS[NP] = {
    {"SIZE", 127, 75, TX_TEXT("bubble radius at C4 (VISCOSITY 0): 0.5 .. 32 mm (log): pitch 6.5 kHz .. 100 Hz (keys: a semitone smaller each)")},
    {"VISCOSITY", 127, 0, TX_TEXT("the liquid: 0 = water .. 127 = viscous: the bubbles bigger (x8: pitch down 3 oct, louder) and rarer (x/10), the bed quieter (x0.25), the gurgles' rise dying out (the pitch stays)")},
    {"RATE", 127, 105, TX_TEXT("bubbles per second per site while a key is held: 0.5 .. 30 (log)")},
    {"SPREAD", 127, 64, TX_TEXT("bubble size law gamma: 0.5 (many big bubbles) .. 2.3 (mostly small), over 2 octaves (the site radius /2 .. x2)")},
    {"SURGE", 127, 48, TX_TEXT("the boil's surges: a steady rate .. surging (the rate wanders, ~0.5 and ~4 Hz: +-0.16 oct at 30 .. +-2.8 oct at 127)")},
};

#define AMP_L2 (26 << 16)           /* a bubble of the SIZE radius at C4, velocity 100: 2^26 Q30 = -14 dBFS */
#define AMP_MAX_L2 (29 << 16)       /* the loudest single gurgle (the size law + velocity + the press's gulp, capped):
                                     * 2^29 Q30. The heroes stay at their physical levels; the dense-boil worst case
                                     * is tamed by the bed's gain cap (see below), not by muting the gurgles */
#define BED_CAP 20000u              /* the bed's gain cap (Q15, ~0.6x): in a dense boil the bed (the overlap field of
                                     * the non-hero bubbles) is the max scene's loudest part (the biggest bubbles
                                     * deposit the most energy and ring the longest), so its gain is capped to keep the
                                     * worst case inside the overflow budget with OUT_TRIM in it; a sparse boil's bed
                                     * never reaches the cap, so the default sound is untouched */
#define XI_Q16 17000               /* the rise near the surface at VISCOSITY 0 (water), xi ~0.26: the measured gurgles
                                    * sweep from the site's Minnaert frequency up to the core's 2x cap (an octave)
                                    * in ~100 ms at the default size (the "oo-to-ah" of a boiling bloop, measured on
                                    * the pasta reference: 450-650 Hz start -> 800-1200 Hz end, 50-150 ms); xi 1/32
                                    * was inaudible (the "no transition" verdict). gurgle() scales it down with the
                                    * viscosity (at 127: ~1/9 of it, a hint) */
#define L2_FC(a_l2) (765600 - (a_l2))   /* log2 of the Minnaert frequency 3280 Hz / a_mm, Q16 (as stream) */

#define NH TX_POOL_MAX

typedef struct {
    tx_cloud_t cloud;
    tx_pool_t pool;
    tx_declick_t dc;
    tx_dcblock_t hp;
    tx_noise_t bed;
    tx_bubble_t b[NH];
    tx_event_t ev[TX_CLOUD_EV_MAX];
    int32_t buf[TX_BLOCK];
    uint8_t p[NP], limit, quiet, pad;
    int32_t level;                 /* Q15 */
    int32_t size_l2;               /* log2(a_C4 / 1 mm), Q16 (at VISCOSITY 0) */
    int32_t vis_l2;                /* the viscosity's radius multiplier, log2 Q16 (0 .. 3 oct) */
    int32_t vis_rate_l2;           /* .. the rate's multiplier, log2 Q16 (0 .. -3.32 oct) */
    int32_t bed_vis_q15;           /* .. the bed's gain multiplier, Q15 (32768 .. 8192) */
    uint32_t rate_q8;              /* the base rate, bubbles/s Q8 */
    int32_t surge_d;               /* SURGE^2: the surges' depth (as stream's EDDY) */
    int32_t e1, e2;                /* the surges' walks */
    int32_t a_mean;                /* the bubbles' mean radius lately (log2 mm, Q16): the bed's centre */
    uint32_t bed_e;                /* this block's bed energy (sum A^2 fs / 4d, in 2^-20 FS^2 s) */
    int32_t bed_s;                 /* the bed's energy per sample, smoothed over the bubbles' ring (~25 ms), Q8 */
    uint16_t dropped;
    tx_vary_t vy;
} boil_t;

static uint32_t isqrt32(uint32_t x)                          /* floor(sqrt(x)), control rate */
{
    uint32_t r = 0, bit = 1u << 30;
    while (bit > x) bit >>= 2;
    while (bit) {
        if (x >= r + bit) { x -= r + bit; r = (r >> 1) + bit; } else r >>= 1;
        bit >>= 2;
    }
    return r;
}

static void set_param(boil_t *s, unsigned id, unsigned v)
{
    if (id >= NP) return;
    if (v > PARAMS[id].max) v = PARAMS[id].max;
    s->p[id] = (uint8_t)v;
    switch (id) {
    case P_SIZE: s->size_l2 = -65536 + (int32_t)(v * 3096u); s->a_mean = s->size_l2; break;   /* log2(0.5 mm) + v x 6 oct / 127 */
    case P_VIS:
        s->vis_l2 = (int32_t)(v * 1548u);                       /* the radius x1 .. x8 (3 oct) */
        s->vis_rate_l2 = -(int32_t)(((uint32_t)v * 217700u) / 127u);   /* the rate x1 .. x/10 (log2 10 Q16) (32-bit: under 2^32) */
        s->bed_vis_q15 = 32768 - (int32_t)(((uint32_t)v * 24576u) / 127u);   /* the bed's gain x1 .. x0.25 */
        break;
    case P_RATE: s->rate_q8 = tx_knob_exp(v, 128u, 387121); break;   /* 0.5/s Q8 x 2^(5.90689 v / 127); the render applies it
                                                                     * every block with the surges and the viscosity in it */
    case P_SPREAD: tx_cloud_sizes(&s->cloud, 6144u + v * 58u, 2u << 12); break;   /* gamma 0.5 .. 2.3 over 2 oct (site radius /2 .. x2:
                                                                                   * the slow-ringing biggest tail is the "tank") */
    case P_SURGE: s->surge_d = (int32_t)(v * v); break;
    default: break;
    }
}

static void boil_init(void *st, uint32_t seed)
{
    boil_t *s = (boil_t *)st;
    uint8_t *b = (uint8_t *)st;
    unsigned i;
    tx_zero(b, sizeof *s);
    tx_cloud_init(&s->cloud, seed);
    tx_cloud_burst(&s->cloud, 3, 60);                     /* a press: a gulp of 3 bubbles over ~60 ms */
    tx_cloud_release(&s->cloud, 6);                       /* release: the site cools (tau 0.37 s) */
    tx_noise_init(&s->bed, seed ^ 0xB011E5u);
    s->limit = 16;
    tx_pool_init(&s->pool, NH, s->limit);
    for (i = 0; i < NP; i++) set_param(s, i, PARAMS[i].def);
    s->level = tx_level_q15(100);
    s->quiet = 1;
    tx_vary_init(&((boil_t *)st)->vy, seed, VARY_LO, VARY_HI, VARY_TILT, VARY_DRIFT, VARY_SPLIT);
}

static void boil_key(void *st, uint8_t note, uint8_t vel, uint8_t on)
{
    if (on && vel) tx_vary_press(&((boil_t *)st)->vy);
    tx_cloud_key(&((boil_t *)st)->cloud, note, vel, on);
}

static void boil_param(void *st, uint8_t id, uint8_t val)
{
    boil_t *s = (boil_t *)st;
    if (id == TX_PID_RATE) tx_vary_rate(&s->vy, val);       /* (DIVIDE: the drift slower too) */
    if (tx_cloud_keyat(&s->cloud, id, val) || tx_cloud_rateat(&s->cloud, id, val)) return;   /* (TX_PID_KEYAT, TX_PID_RATE) */
    if (id == TX_PID_PARTICLES) {
        uint32_t cut, i;
        s->limit = (uint8_t)(val < 1u ? 1u : val > NH ? NH : val);
        cut = tx_pool_set_limit(&s->pool, s->limit);
        for (i = 0; i < NH; i++) if (cut & (1u << i)) tx_declick_add(&s->dc, s->b[i].last);
    } else if (id == TX_PID_LEVEL) {
        int32_t nl = tx_level_q15(val > 127u ? 127u : val);
        tx_bubbles_rescale(s->b, &s->pool, s->level, nl);
        s->level = nl;
    } else
        set_param(s, id, val);
}

/* one bubble of the site: its radius from the key's centre and the power-law draw, its amplitude ~ a^0.5 */
static void gurgle(boil_t *s, const tx_event_t *e)
{
    int32_t c_l2 = s->size_l2 + s->vis_l2 - ((int32_t)e->note - 60) * 5461;   /* the site's centre radius (log2 mm, Q16) */
    int32_t a_l2 = c_l2 - (1 << 16) + e->size_l2 * 16;       /* from centre / 2 upward (power law: big ones rarer) */
    if (a_l2 < TX_BUBBLE_A_MIN_L2) a_l2 = TX_BUBBLE_A_MIN_L2;
    else if (a_l2 > TX_BUBBLE_A_MAX_EXT_L2) a_l2 = TX_BUBBLE_A_MAX_EXT_L2;   /* the core's range: the sound's range
                                                                               * (the biggest bubble the liquid gives) */
    int32_t l2a = a_l2 - s->size_l2;                        /* log2(a / a_ref) against the SIZE radius at C4 */
    int32_t amp = AMP_L2 + (l2a / 2) + ((int32_t)e->vel - 100) * 1000;         /* ~ a^0.5 x the velocity: the references'
                                                                                * sound is dominated by the bubbles near
                                                                                * the site's own size (500-1000 Hz), not by
                                                                                * the biggest ones (a^1.5 put 92 % of the
                                                                                * energy in the low tail: the "muffled
                                                                                * tank") */
    uint32_t env, stolen, xi;
    int slot;
    s->a_mean += (a_l2 - s->a_mean) >> 6;
    if (e->kind != TX_EV_STREAM) amp += 32768;              /* the press's gulp: half an octave louder */
    amp = amp > AMP_MAX_L2 ? AMP_MAX_L2 : amp;              /* the loudest gurgle: the dense-boil worst case (the heroes'
                                                             * coherent sum + the bed) must stay in the overflow budget */
    env = tx_exp2(amp);
    env = (uint32_t)(((uint64_t)env * (uint32_t)s->level) >> 15);
    xi = ((uint32_t)XI_Q16 * (142u - (uint32_t)s->p[P_VIS])) / 142u;   /* the surface rise, dying with the viscosity:
                                                                        * water (0) keeps the measured sweep, at 127
                                                                        * ~1/9 of it (a big bubble in a thick liquid
                                                                        * climbs slowly and keeps its pitch) */
    if (env > TX_BUBBLE_FLOOR) {
        slot = tx_pool_take(&s->pool, env, &stolen);
        if (slot >= 0) {
            if (stolen) tx_declick_add(&s->dc, s->b[slot].last);
            tx_bubble_start_ext(&s->b[slot], a_l2, xi, env, e->offset);   /* the viscous end rings past 16 mm */
            return;
        }
        s->dropped++;
    }
    {   /* into the bed (A^2 fs / 4d, in 2^-20 FS^2 s) */
        uint32_t d = tx_bubble_damp_ext_q8(a_l2) >> 8;      /* 1/s */
        int32_t a2 = 2 * (amp - (30 << 16)) + (20 << 16);   /* log2(A^2 / 2^-20), A in Q30 of full scale */
        uint32_t e2 = a2 < 0 ? 0u : tx_exp2(a2 > (30 << 16) ? (30 << 16) : a2);
        s->bed_e += (e2 / (d ? d : 1u)) * 11u;              /* x fs / 4 = 11025: x 11 (k samples) */
    }
}

TX_AUDIO_CODE static void boil_render(void *st, int32_t *mix, unsigned n)
{
    boil_t *s = (boil_t *)st;
    tx_rng_t *r = &s->cloud.rng;
    unsigned k, i, j;
    uint32_t lvq;
    int32_t *buf = s->buf, z;
    uint16_t d0 = s->dropped;
    if (n > TX_BLOCK) n = TX_BLOCK;
    lvq = tx_cloud_level(&s->cloud);                        /* held keys and the released ones cooling, Q15 */
    {   /* the surges: the boil's rate wanders (two low-passed random processes, as stream's EDDY) */
        int32_t m;
        if (tx_cloud_tick(&s->cloud)) {                     /* (DIVIDE below x1: the surges that much slower) */
            s->e1 += (tx_rand_s15(r) - s->e1) >> 6;         /* ~0.4 Hz */
            s->e2 += (tx_rand_s15(r) - s->e2) >> 3;         /* ~3.5 Hz */
        }
        /* the rate's log2 (Q16), sd ~0.4 octave at SURGE 48, ~2.8 at 127 (clamped at +-3 oct): the boil surges and slackens */
        m = (int32_t)(((int64_t)(s->e1 * 4 + s->e2 * 2) * s->surge_d) >> 10);
        m = m > (3 << 16) ? (3 << 16) : m < -(3 << 16) ? -(3 << 16) : m;
        tx_cloud_rate(&s->cloud, (uint32_t)(((uint64_t)s->rate_q8 * tx_exp2((16 << 16) + m + s->vis_rate_l2)) >> 16));
    }
    k = tx_cloud_block(&s->cloud, s->ev, n);
    if (!k && s->quiet && !lvq) return;                     /* silent and nothing new */
    for (j = 0; j < n; j++) buf[j] = 0;
    s->bed_e = 0;
    tx_pool_tick(&s->pool);
    for (i = 0; i < k; i++) gurgle(s, &s->ev[i]);
    {   /* the events over the per-block cap: as average bubbles into the bed */
        uint32_t over = s->cloud.last_dropped;
        if (over) {
            uint32_t d = tx_bubble_damp_ext_q8(s->a_mean) >> 8;
            uint32_t e2 = tx_exp2(2 * (AMP_L2 - (30 << 16) - (4 << 16)) + (20 << 16));   /* a typical one, a bit smaller */
            s->bed_e += over * (e2 / (d ? d : 1u)) * 11u;
        }
    }
    {   /* the bed: a band at the bubbles' mean size, gain sqrt(energy per sample) x the viscosity's multiplier */
        uint32_t fc = tx_exp2(L2_FC(s->a_mean));
        uint32_t g;
        s->bed_s += (int32_t)(((s->bed_e > (1u << 22) ? (1u << 22) : s->bed_e) << 8) / n - (uint32_t)s->bed_s) >> 2;
        g = isqrt32((uint32_t)s->bed_s << 8);               /* sqrt(sum / n) x 32: in 2^-15 FS */
        g = (uint32_t)(((uint64_t)g * 28000u * (uint32_t)s->level) >> 23);
        g = (uint32_t)(((uint64_t)g * (uint32_t)s->bed_vis_q15) >> 15);
        tx_noise_band(&s->bed, fc, 16, TX_NOISE_BAND);
        tx_noise_tilt(&s->bed, fc * 2u);                    /* no bubble smaller than half the centre: -12 dB/oct above */
        tx_noise_roar_add(&s->bed, (int32_t)(g > BED_CAP ? BED_CAP : g), buf, n);
    }
    tx_bubbles_render(s->b, &s->pool, &s->dc, buf, n);
    tx_declick_run(&s->dc, buf, n);
    tx_vary_block(&s->vy, buf, n);
    tx_trim(buf, n, OUT_TRIM);
    tx_dcblock_add(&s->hp, buf, mix, n);
    s->cloud.last_dropped = (uint16_t)(s->cloud.last_dropped + (uint16_t)(s->dropped - d0));
    z = s->hp.x1 | s->hp.y1 | s->dc.v | (int32_t)s->pool.alive | s->bed.gain | s->bed_s;
    s->quiet = (uint8_t)(tx_cloud_idle(&s->cloud) && !z);
}

static void boil_stats(const void *st, tx_stats_t *o)
{
    const boil_t *s = (const boil_t *)st;
    o->particles = (uint16_t)tx_pool_count(&s->pool);
    o->limit = s->pool.limit;
    o->events = s->cloud.last_events;
    o->dropped = s->cloud.last_dropped;
    o->steals = s->pool.steals;
    o->total = s->cloud.total;
    o->quiet = s->quiet;
}

/* the worst case: the big (longest-ringing) bubbles at the full rate saturating the hero pool, the surges at the top
 * (the rate's excursion up to +3 oct), every key slot; then the small (shortest-ringing) ones at the same rate,
 * over the big ones' ring-out */
static const char SCENE_MAX[] =
    TX_TEXT("0 particles 32\n0 param RATE 127\n0 param SIZE 127\n0 param VISCOSITY 0\n0 param SURGE 127\n"
    "0 on 53 127\n0 on 57 127\n0 on 60 127\n0 on 64 127\n0 on 67 127\n0 on 71 127\n0 on 74 127\n0 on 79 127\n"
    "500 on 53 127\n500 on 60 127\n500 on 67 127\n500 on 74 127\n"
    "1000 on 57 127\n1000 on 64 127\n1000 on 71 127\n1000 on 79 127\n"
    "2000 param SIZE 0\n"
    "3000 off 53\n3000 off 57\n3000 off 60\n3000 off 64\n3000 off 67\n3000 off 71\n3000 off 74\n3000 off 79\n"
    "4000 end\n");

const tx_engine_t tx_eng_boil = {
    "boil", TX_TEXT("Boil (boiling liquid)"), NP, PARAMS, NH, 16, TX_STATE_SIZE(boil_t), SCENE_MAX,
    boil_init, boil_key, boil_param, boil_render, boil_stats,
};

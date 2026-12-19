#include "twid.h"

#include <math.h>
#include <string.h>

#ifndef TWID_PI
#define TWID_PI 3.14159265358979323846
#endif

#ifndef TWID_TWO_PI
#define TWID_TWO_PI 6.28318530717958647692
#endif

/* Cross-plane 90-degree V8 firing angles (4-stroke, 720-degree cycle).
 * Firing order: 1-8-4-3-6-5-7-2 (standard cross-plane Jaguar/Ford-style).
 * Left Bank  (1, 3, 5, 7): 0, 270, 450, 540 deg -> gaps 270-180-90-180
 * Right Bank (2, 4, 6, 8): 90, 180, 360, 630 deg -> gaps 90-180-270-180
 * Uneven per-bank spacing creates the signature V8 half-order rumble. */
static const float k_cyl_angle_deg[TWID_NUM_CYLINDERS] = {
    0.0f, 270.0f, 450.0f, 540.0f,   /* Bank A / Left  (cyl 1, 3, 5, 7) */
    90.0f, 180.0f, 360.0f, 630.0f   /* Bank B / Right (cyl 8, 4, 6, 2) */
};

/* Unequal primary header runner phase offsets (degrees) and physical tube
 * arrival delays (ms), calibrated against exhaust.wav 9-13s so non-octave
 * F-Type chord orders (2x, 2.5x, 3x, 5x, 5.5x, 6x, 6.5x, 7x, 8x) sing loudly
 * instead of cancelling down to sterile 4x/8x/12x octave buzz. */
static const float k_cyl_deg_off[TWID_NUM_CYLINDERS] = {
     0.0f,   0.4f,  13.7f,  -7.6f,
    15.7f, -15.4f, -12.2f, -10.1f
};

static const float k_cyl_ms_off[TWID_NUM_CYLINDERS] = {
    0.000f, 0.307f, 0.606f, 0.575f,
    0.521f, 0.005f, 0.606f, 0.278f
};

static const float k_cyl_trim[TWID_NUM_CYLINDERS] = {
    1.07f, 1.06f, 0.71f, 0.93f,
    1.19f, 0.77f, 1.06f, 1.21f
};

/* Low-RPM crank-plane rumble trim (matching exhaust.wav 7-9s & 106-108s):
 * coherent 4x baritone fundamental with a booming 2x cross-plane subharmonic. */
static const float k_cyl_trim_low[TWID_NUM_CYLINDERS] = {
    1.30f, 0.74f, 0.74f, 1.28f,   /* Left:  0, 270, 450, 540 */
    0.74f, 1.28f, 1.26f, 0.74f    /* Right: 90, 180, 360, 630 */
};

/* ZF S6-45 gear ratios (index = gear + 1: R, N, 1..6). */
static const float k_gear_ratios[8] = {
    3.73f, /* Reverse */
    0.00f, /* Neutral */
    4.11f, /* 1st */
    2.32f, /* 2nd */
    1.54f, /* 3rd */
    1.18f, /* 4th */
    1.00f, /* 5th */
    0.85f  /* 6th */
};

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static float smoothstep01(float x) {
    float t = clampf(x, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

static float sanitizef(float x, float fallback, float lo, float hi) {
    if (!isfinite(x)) return fallback;
    return clampf(x, lo, hi);
}

static twid_gear_t sanitize_gear(twid_gear_t gear) {
    int g = (int)gear;
    if (g < (int)TWID_GEAR_REVERSE || g > (int)TWID_GEAR_6) {
        return TWID_GEAR_NEUTRAL;
    }
    return (twid_gear_t)g;
}

/* Fast deterministic xorshift32 PRNG. */
static uint32_t rng_next_u32(uint32_t *state) {
    uint32_t x = *state;
    if (x == 0u) x = 0x6D2B79F5u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

/* Uniform float in [0.0f, 1.0f). */
static float rng_unif(uint32_t *state) {
    return (float)(rng_next_u32(state) >> 8) * (1.0f / 16777216.0f);
}

/* Uniform float in [-1.0f, 1.0f]. */
static float rng_bipolar(uint32_t *state) {
    return rng_unif(state) * 2.0f - 1.0f;
}

/* Fast soft saturation using rational Padé-like tanh approximation. */
static float fast_tanh(float x) {
    if (x < -3.0f) return -1.0f;
    if (x >  3.0f) return  1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

/* Asymmetric waveshaper to add even-order exhaust pipe harmonics. */
static float pipe_saturate(float x, float drive, float bias) {
    float y = fast_tanh((x + bias) * drive) - fast_tanh(bias * drive);
    return y;
}

/* Smooth soft-knee ceiling limiter keeping output strictly inside [-1, 1]. */
static float soft_limit(float x) {
    const float knee = 0.76f;
    const float head = 0.22f; /* Asymptote at 0.98. */
    float ax = fabsf(x);
    if (ax <= knee) return x;
    float over = (ax - knee) / head;
    float lim = knee + head * fast_tanh(over);
    if (lim > 0.99f) lim = 0.99f;
    return (x < 0.0f) ? -lim : lim;
}

/* Biquad helpers (RBJ Audio EQ Cookbook). */
static void biquad_set_highpass(twid_biquad_t *b, float sr, float freq, float q) {
    float f = clampf(freq, 5.0f, sr * 0.45f);
    float w0 = (float)(TWID_TWO_PI * (double)f / (double)sr);
    float cw = cosf(w0);
    float sw = sinf(w0);
    float alpha = sw / (2.0f * q);
    float inv_a0 = 1.0f / (1.0f + alpha);
    b->b0 = (1.0f + cw) * 0.5f * inv_a0;
    b->b1 = -(1.0f + cw) * inv_a0;
    b->b2 = b->b0;
    b->a1 = (-2.0f * cw) * inv_a0;
    b->a2 = (1.0f - alpha) * inv_a0;
}

static void biquad_set_lowpass(twid_biquad_t *b, float sr, float freq, float q) {
    float f = clampf(freq, 40.0f, sr * 0.45f);
    float w0 = (float)(TWID_TWO_PI * (double)f / (double)sr);
    float cw = cosf(w0);
    float sw = sinf(w0);
    float alpha = sw / (2.0f * q);
    float inv_a0 = 1.0f / (1.0f + alpha);
    b->b0 = (1.0f - cw) * 0.5f * inv_a0;
    b->b1 = (1.0f - cw) * inv_a0;
    b->b2 = b->b0;
    b->a1 = (-2.0f * cw) * inv_a0;
    b->a2 = (1.0f - alpha) * inv_a0;
}

static void biquad_set_peaking(twid_biquad_t *b, float sr, float freq, float q, float gain_db) {
    float f = clampf(freq, 20.0f, sr * 0.45f);
    float A = powf(10.0f, gain_db * 0.025f);
    float w0 = (float)(TWID_TWO_PI * (double)f / (double)sr);
    float cw = cosf(w0);
    float sw = sinf(w0);
    float alpha = sw / (2.0f * q);
    float inv_a0 = 1.0f / (1.0f + alpha / A);
    b->b0 = (1.0f + alpha * A) * inv_a0;
    b->b1 = (-2.0f * cw) * inv_a0;
    b->b2 = (1.0f - alpha * A) * inv_a0;
    b->a1 = b->b1;
    b->a2 = (1.0f - alpha / A) * inv_a0;
}

static float biquad_process(twid_biquad_t *b, float x) {
    float y = b->b0 * x + b->z1;
    b->z1 = b->b1 * x - b->a1 * y + b->z2;
    b->z2 = b->b2 * x - b->a2 * y;
    return y;
}

/* Peaky two-component exhaust blowdown pulse for one cylinder.
 * Combines a sharp, narrow primary blowdown spike (which gives a real F-Type V8
 * its snarly harmonic richness, high kurtosis, and ripping crest factor) with
 * a deeper body lobe and negative scavenging dip.
 * dist_deg in [0, 720): distance elapsed since this cylinder's firing angle. */
static float cylinder_pulse(float dist_deg, float width_deg, float load) {
    if (dist_deg < 0.0f || dist_deg >= width_deg) {
        return 0.0f;
    }
    float u = dist_deg / width_deg; /* 0..1 */

    /* Sharp primary blowdown spike (first ~50% of pulse width). */
    float spike = 0.0f;
    if (u < 0.52f) {
        float us = u / 0.52f;
        float attack_end = 0.16f - 0.06f * load;
        if (us < attack_end) {
            float t = us / attack_end;
            spike = 0.5f * (1.0f - cosf((float)TWID_PI * t));
        } else {
            float t = (us - attack_end) / (1.0f - attack_end);
            spike = expf(-3.4f * t) * (1.0f - t);
        }
        /* Sharpen peak further under throttle/load for aggressive WOT snarl. */
        float peaky = spike * spike;
        spike = spike * (0.55f - 0.25f * load) + peaky * (0.65f + 0.55f * load);
    }

    /* Deeper lower-pressure body lobe + negative scavenging trough. */
    float body = sinf((float)TWID_PI * u) * (1.0f - 0.55f * u);
    float trough = -0.30f * sinf((float)TWID_PI * u) * u * (0.6f + 0.4f * load);
    return spike * (0.78f + 0.52f * load) + body * 0.48f + trough;
}

/* Spawn one crank-synchronous in-pipe overrun blast/pop into bank (0=A, 1=B).
 *   kind = 0: Type 1 (exhaust.wav 37-39s) heavy in-pipe brap-BANG; ~38% add a
 *             violent clipped tailpipe-exit shock crack.
 *   kind = 1: Type 2 (exhaust.wav 27-29s) tight staccato popcorn train pop.
 *   kind = 2: Deep rolling low-RPM V8 deceleration burble. */
static void trigger_pop_voice_ex(twid_engine_t *e, float intensity, int kind, int bank) {
    if (intensity <= 0.01f) return;

    /* Find an inactive voice, or steal the oldest active one. */
    int slot = -1;
    float oldest_age = -1.0f;
    for (int i = 0; i < TWID_MAX_POP_VOICES; ++i) {
        if (!e->pops[i].active) {
            slot = i;
            break;
        }
        if (e->pops[i].age > oldest_age) {
            oldest_age = e->pops[i].age;
            slot = i;
        }
    }
    if (slot < 0) return;

    twid_pop_voice_t *v = &e->pops[slot];
    v->active = 1;
    v->bank = (bank & 1);
    v->kind = kind;
    v->age = 0.0f;
    v->polarity = (rng_unif(&e->rng_state) < 0.35f) ? -1.0f : 1.0f;
    v->crack_lp = 0.0f;
    v->crack_hp = 0.0f;
    v->boom_lp1 = 0.0f;
    v->boom_lp2 = 0.0f;

    float dyn = 0.58f + 0.52f * rng_unif(&e->rng_state);
    if (kind == 0) {
        /* Type 1 (37-39s): fat throaty in-pipe blast; ~38% get a violent crack. */
        int violent = (rng_unif(&e->rng_state) < 0.38f);
        v->pulse_width = 0.0012f + 0.0014f * rng_unif(&e->rng_state);
        v->pipe_gain   = 3.2f + 1.6f * rng_unif(&e->rng_state);
        v->crack_gain  = violent ? (0.55f + 0.30f * rng_unif(&e->rng_state))
                                 : (0.08f + 0.14f * rng_unif(&e->rng_state));
        v->crack_decay = violent ? (0.0045f + 0.0045f * rng_unif(&e->rng_state))
                                 : (0.0030f + 0.0025f * rng_unif(&e->rng_state));
        v->boom_decay  = 0.018f + 0.014f * rng_unif(&e->rng_state);
        v->amplitude   = intensity * dyn * (violent ? 1.15f : 0.96f);
    } else if (kind == 1) {
        /* Type 2 (27-29s): tight punchy staccato popcorn exhaust pop. */
        v->pulse_width = 0.0008f + 0.0008f * rng_unif(&e->rng_state);
        v->pipe_gain   = 2.6f + 1.2f * rng_unif(&e->rng_state);
        v->crack_gain  = 0.25f + 0.20f * rng_unif(&e->rng_state);
        v->crack_decay = 0.0032f + 0.0032f * rng_unif(&e->rng_state);
        v->boom_decay  = 0.016f + 0.012f * rng_unif(&e->rng_state);
        v->amplitude   = intensity * dyn * 0.90f;
    } else {
        /* Low-RPM warm rolling deceleration burble. */
        v->pulse_width = 0.0020f + 0.0016f * rng_unif(&e->rng_state);
        v->pipe_gain   = 2.0f + 1.0f * rng_unif(&e->rng_state);
        v->crack_gain  = 0.04f + 0.06f * rng_unif(&e->rng_state);
        v->crack_decay = 0.0035f + 0.0025f * rng_unif(&e->rng_state);
        v->boom_decay  = 0.022f + 0.014f * rng_unif(&e->rng_state);
        v->amplitude   = intensity * dyn * 0.78f;
    }

    /* Momentarily open the exhaust valve LP so closed-throttle blasts roar out. */
    float open_amt = (kind == 0) ? 1.0f : (kind == 1 ? 0.78f : 0.45f);
    if (open_amt > e->pop_valve_env) {
        e->pop_valve_env = open_amt;
    }
}

static void trigger_pop_voice(twid_engine_t *e, float intensity, int force_boom) {
    int bank = (rng_unif(&e->rng_state) < 0.5f) ? 0 : 1;
    int kind = force_boom ? 0 : 1;
    trigger_pop_voice_ex(e, intensity, kind, bank);
}

/* Smoothly-fronted, heavily skewed in-pipe exhaust blast pulse. */
static float in_pipe_blast_pulse(float age, float width) {
    if (age < 0.0f || width <= 1e-6f) return 0.0f;
    float u = age / width;
    if (u < 0.22f) {
        float t = u / 0.22f;
        return 0.5f * (1.0f - cosf((float)TWID_PI * t));
    }
    if (u < 1.0f) {
        float t = (u - 0.22f) / 0.78f;
        return 0.5f * (1.0f + cosf((float)TWID_PI * t)) * (1.0f - 0.25f * t);
    }
    if (u < 1.55f) {
        float t = (u - 1.0f) / 0.55f;
        return -0.34f * sinf((float)TWID_PI * t) * expf(-1.2f * t);
    }
    return 0.0f;
}

twid_config_t twid_default_config(float sample_rate) {
    twid_config_t cfg;
    float sr = sanitizef(sample_rate, 44100.0f, 8000.0f, 192000.0f);
    cfg.sample_rate = sr;
    cfg.idle_rpm = 780.0f;
    cfg.redline_rpm = 6600.0f;
    cfg.crackle_intensity = 1.0f;
    cfg.gearbox_volume = 1.0f;
    cfg.master_gain = 0.85f;
    return cfg;
}

void twid_reset(twid_engine_t *engine) {
    if (!engine) return;
    twid_config_t saved = engine->config;
    float sr = saved.sample_rate;
    memset(engine, 0, sizeof(*engine));
    engine->config = saved;
    engine->inv_sample_rate = 1.0f / sr;
    engine->sr_scale = sr / 44100.0f;
    engine->rng_state = 0x1F8A3C7Du;
    engine->exhaust_heat = 0.45f; /* Start warm like a ready track car. */
    engine->prev_gear = TWID_GEAR_NEUTRAL;

    for (int i = 0; i < TWID_NUM_CYLINDERS; ++i) {
        engine->cyl_jitter[i] = 1.0f;
        engine->cyl_width_jit[i] = 1.0f;
        engine->cyl_deg_jit[i] = 0.0f;
        engine->cyl_prev_dist[i] = 360.0f;
    }

    /* Scale bank delay lines to preserve acoustic lengths across sample rates.
     * ~4.1 ms (Bank A) and ~5.3 ms (Bank B) match short dual-exhaust paths. */
    int len_a = (int)(0.0041f * sr + 0.5f);
    int len_b = (int)(0.0053f * sr + 0.5f);
    if (len_a < 16) len_a = 16;
    if (len_b < 20) len_b = 20;
    if (len_a >= TWID_DELAY_MAX_SAMPLES) len_a = TWID_DELAY_MAX_SAMPLES - 1;
    if (len_b >= TWID_DELAY_MAX_SAMPLES) len_b = TWID_DELAY_MAX_SAMPLES - 1;
    engine->delay_len_a = len_a;
    engine->delay_len_b = len_b;

    /* Exhaust body resonant EQ (dynamically swept with RPM in twid_generate_core):
     *   low RPM (7-9s, 106-108s): deep 95/180 Hz baritone rumble
     *   high RPM (9-13s):         screaming 540 Hz throat formant */
    biquad_set_highpass(&engine->dc_hp, sr, 26.0f, 0.707f);
    biquad_set_peaking(&engine->eq_sub,   sr, 95.0f,   1.05f,  8.5f);
    biquad_set_peaking(&engine->eq_body,  sr, 180.0f,  1.10f,  9.0f);
    biquad_set_peaking(&engine->eq_snarl, sr, 540.0f,  1.10f,  1.5f);
    biquad_set_peaking(&engine->eq_rasp,  sr, 1450.0f, 1.20f, -1.5f);
    biquad_set_lowpass(&engine->active_lp, sr, 650.0f, 0.80f);
    engine->filter_countdown = 0;
}

void twid_init(twid_engine_t *engine, const twid_config_t *config) {
    if (!engine) return;
    twid_config_t cfg = config ? *config : twid_default_config(44100.0f);
    cfg.sample_rate = sanitizef(cfg.sample_rate, 44100.0f, 8000.0f, 192000.0f);
    cfg.idle_rpm = sanitizef(cfg.idle_rpm, 780.0f, 300.0f, 2500.0f);
    cfg.redline_rpm = sanitizef(cfg.redline_rpm, 6600.0f, cfg.idle_rpm + 1000.0f, 12000.0f);
    cfg.crackle_intensity = sanitizef(cfg.crackle_intensity, 1.0f, 0.0f, 2.5f);
    cfg.gearbox_volume = sanitizef(cfg.gearbox_volume, 1.0f, 0.0f, 2.5f);
    cfg.master_gain = sanitizef(cfg.master_gain, 0.85f, 0.0f, 2.0f);
    engine->config = cfg;
    twid_reset(engine);
}

void twid_init_default(twid_engine_t *engine, float sample_rate) {
    twid_config_t cfg = twid_default_config(sample_rate);
    twid_init(engine, &cfg);
}

static void twid_generate_core(twid_engine_t *engine,
                               float rpm,
                               float throttle,
                               float vehicle_speed,
                               float clutch,
                               twid_gear_t gear,
                               float *out_f32,
                               int16_t *out_s16,
                               size_t num_samples) {
    if (!engine || (!out_f32 && !out_s16) || num_samples == 0) {
        return;
    }

    float t_rpm = sanitizef(rpm, engine->config.idle_rpm, 0.0f, 12000.0f);
    float t_thr = sanitizef(throttle, 0.0f, 0.0f, 1.0f);
    float t_spd = sanitizef(vehicle_speed, 0.0f, 0.0f, 150.0f);
    float t_clu = sanitizef(clutch, 1.0f, 0.0f, 1.0f);
    twid_gear_t t_gear = sanitize_gear(gear);

    /* Snap previous state on first call to avoid ramping from 0 RPM. */
    if (!engine->initialized) {
        engine->prev_rpm = t_rpm;
        engine->prev_throttle = t_thr;
        engine->prev_speed = t_spd;
        engine->prev_clutch = t_clu;
        engine->prev_gear = t_gear;
        engine->smoothed_load = t_thr;
        engine->initialized = 1;
    }

    float sr = engine->config.sample_rate;
    float inv_sr = engine->inv_sample_rate;
    float block_dt = (float)num_samples * inv_sr;
    if (block_dt < inv_sr) block_dt = inv_sr;

    /* Block-level event detection (handles 100 ms chunks as well as 1 ms). */
    float d_thr = t_thr - engine->prev_throttle;
    float d_thr_dt = d_thr / block_dt;
    float d_rpm_dt = (t_rpm - engine->prev_rpm) / block_dt;
    float peak_rpm_blk = (t_rpm > engine->prev_rpm) ? t_rpm : engine->prev_rpm;

    /* Sharp throttle lift-off triggers signature pre-2018 F-Type crackles. */
    if (d_thr < -0.18f && peak_rpm_blk > 1700.0f && engine->config.crackle_intensity > 0.0f) {
        float lift_strength = clampf((-d_thr) * 1.15f, 0.0f, 1.0f);
        float rate_bonus = clampf((-d_thr_dt) * 0.25f, 0.0f, 0.5f);
        float rpm_factor = clampf((peak_rpm_blk - 1500.0f) / 3800.0f, 0.15f, 1.0f);
        float heat_factor = 0.45f + 0.55f * engine->exhaust_heat;
        float spike = (lift_strength + rate_bonus) * rpm_factor * heat_factor;
        if (spike > engine->overrun_energy) {
            engine->overrun_energy = clampf(spike, 0.0f, 1.4f);
        } else {
            engine->overrun_energy = clampf(engine->overrun_energy + spike * 0.45f, 0.0f, 1.4f);
        }
        /* Fire an initial crisp pop almost immediately on big lift-offs. */
        if (peak_rpm_blk > 2600.0f && (-d_thr) > 0.35f) {
            engine->pop_cooldown = 0.020f + 0.025f * rng_unif(&engine->rng_state);
            engine->burst_remaining = 2 + (int)(rng_unif(&engine->rng_state) * 2.0f);
        }
    }

    /* Gear change events: upshift bark, downshift overrun, shift clunk. */
    if (t_gear != engine->prev_gear) {
        /* Mechanical shift clunk. */
        engine->shift_clunk_active = 1.0f;
        engine->shift_clunk_age = 0.0f;
        engine->shift_clunk_phase = 0.0f;
        engine->shift_clunk_amp = (t_gear == TWID_GEAR_NEUTRAL) ? 0.14f : 0.24f;

        /* Upshift under load -> ~85 ms ignition-cut bark + 1-2 exhaust pops. */
        if ((int)engine->prev_gear >= 1 && (int)t_gear > (int)engine->prev_gear &&
            (engine->prev_throttle > 0.35f || t_thr > 0.35f) && peak_rpm_blk > 2500.0f) {
            engine->upshift_cut_timer = 0.085f;
            if (engine->config.crackle_intensity > 0.0f) {
                float pop_int = clampf((0.65f + 0.35f * engine->exhaust_heat) *
                                       engine->config.crackle_intensity, 0.0f, 1.5f);
                trigger_pop_voice(engine, pop_int, 1);
                engine->pop_cooldown = 0.032f + 0.022f * rng_unif(&engine->rng_state);
                engine->burst_remaining = 1;
                engine->overrun_energy = clampf(engine->overrun_energy + 0.45f, 0.0f, 1.3f);
            }
        }
        /* Downshift into lower gear -> boost overrun crackle energy. */
        else if ((int)t_gear >= 1 && (int)engine->prev_gear > (int)t_gear &&
                 peak_rpm_blk > 2000.0f && engine->config.crackle_intensity > 0.0f) {
            float boost = clampf((peak_rpm_blk - 1800.0f) / 3600.0f, 0.25f, 1.0f);
            engine->overrun_energy = clampf(engine->overrun_energy + 0.65f * boost, 0.0f, 1.4f);
            engine->pop_cooldown = 0.018f + 0.025f * rng_unif(&engine->rng_state);
            engine->burst_remaining = 2 + (int)(rng_unif(&engine->rng_state) * 2.0f);
        }
    }

    float inv_n = 1.0f / (float)num_samples;
    float s_rpm = engine->prev_rpm;
    float s_thr = engine->prev_throttle;
    float s_spd = engine->prev_speed;
    float s_clu = engine->prev_clutch;
    float d_rpm_step = (t_rpm - s_rpm) * inv_n;
    float d_thr_step = (t_thr - s_thr) * inv_n;
    float d_spd_step = (t_spd - s_spd) * inv_n;
    float d_clu_step = (t_clu - s_clu) * inv_n;

    float idle_rpm = engine->config.idle_rpm;
    float redline_rpm = engine->config.redline_rpm;
    float gear_ratio = k_gear_ratios[(int)t_gear + 1];
    int in_gear = (t_gear != TWID_GEAR_NEUTRAL);
    int is_reverse = (t_gear == TWID_GEAR_REVERSE);
    float crackle_scale = engine->config.crackle_intensity;
    float gearbox_vol = engine->config.gearbox_volume;
    float master_gain = engine->config.master_gain;

    float decel_bonus = (d_rpm_dt < -500.0f) ? clampf((-d_rpm_dt - 500.0f) / 2500.0f, 0.0f, 0.45f) : 0.0f;

    for (size_t n = 0; n < num_samples; ++n) {
        s_rpm += d_rpm_step;
        s_thr += d_thr_step;
        s_spd += d_spd_step;
        s_clu += d_clu_step;

        float cur_rpm = clampf(s_rpm, 0.0f, 12000.0f);
        float cur_thr = clampf(s_thr, 0.0f, 1.0f);
        float cur_spd = clampf(s_spd, 0.0f, 150.0f);
        float cur_clu = clampf(s_clu, 0.0f, 1.0f);

        float rpm_norm = clampf((cur_rpm - idle_rpm) / (redline_rpm - idle_rpm), 0.0f, 1.2f);
        float load = cur_thr * (0.35f + 0.65f * cur_clu * (in_gear ? 1.0f : 0.30f));
        engine->smoothed_load += (load - engine->smoothed_load) * 0.002f;
        float sm_load = engine->smoothed_load;

        /* Exhaust heat builds slowly under throttle/RPM and cools over ~9s. */
        float heat_target = clampf(cur_thr * 0.85f + rpm_norm * 0.35f, 0.15f, 1.0f);
        float heat_rate = (heat_target > engine->exhaust_heat) ? (inv_sr * 0.28f) : (inv_sr * 0.11f);
        engine->exhaust_heat += (heat_target - engine->exhaust_heat) * heat_rate;

        /* Overrun crackle energy sustains longer during closed-throttle
         * engine braking (close chase-cam presence, no distant fade-out). */
        if (cur_thr > 0.25f) {
            engine->overrun_energy *= (1.0f - inv_sr * 6.5f);
            engine->burst_remaining = 0;
        } else if (cur_rpm > 1400.0f) {
            float decay_rate = (cur_rpm > 2200.0f) ? 0.38f : 0.62f;
            engine->overrun_energy *= (1.0f - inv_sr * decay_rate);
            /* Livelier coasting burble floor while engine-braking off-throttle. */
            float burble_floor = (cur_rpm < 3800.0f && cur_rpm > 1550.0f && cur_thr < 0.08f)
                                     ? (0.22f + decel_bonus) * (0.45f + 0.55f * engine->exhaust_heat)
                                     : 0.0f;
            if (engine->overrun_energy < burble_floor) {
                engine->overrun_energy += (burble_floor - engine->overrun_energy) * (inv_sr * 3.0f);
            }
        } else {
            engine->overrun_energy *= (1.0f - inv_sr * 2.5f);
        }

        /* Ignition cut for upshift bark and rev-limiter bounce. */
        float cut_gain = 1.0f;
        if (engine->upshift_cut_timer > 0.0f) {
            engine->upshift_cut_timer -= inv_sr;
            /* Deep stuttered torque cut during upshift. */
            float u = engine->upshift_cut_timer / 0.085f;
            cut_gain = (u > 0.35f) ? 0.22f : 0.65f;
        }
        if (cur_rpm > redline_rpm * 0.985f && cur_thr > 0.2f) {
            engine->limiter_phase += 16.5f * inv_sr;
            if (engine->limiter_phase >= 1.0f) engine->limiter_phase -= 1.0f;
            if (engine->limiter_phase < 0.42f) {
                cut_gain *= 0.14f;
                /* Fuel-cut bounce can produce occasional exhaust pops. */
                if (engine->limiter_phase < inv_sr * 20.0f && crackle_scale > 0.0f) {
                    trigger_pop_voice(engine, 0.55f * crackle_scale, 1);
                }
            }
        } else {
            engine->limiter_phase = 0.0f;
        }

        /* Engine running envelope fades smoothly near stall/0 RPM. */
        float run_env = clampf(cur_rpm / 220.0f, 0.0f, 1.0f);

        /* Advance crankshaft (6 degrees per revolution * rpm / 60 = rpm * 0.1 -> wait:
         * 1 RPM = 360 deg / 60 s = 6.0 deg/s). */
        engine->crank_deg += (double)cur_rpm * 6.0 * (double)inv_sr;
        while (engine->crank_deg >= 720.0) engine->crank_deg -= 720.0;

        /* Smooth acoustic transition from deep coherent low-RPM V8 rumble
         * (exhaust.wav 7-9s & 106-108s) to howling multi-order high-RPM roar
         * (exhaust.wav 9-13s). */
        float hi_blend = smoothstep01((cur_rpm - 2100.0f) / 1800.0f);
        float deg_off_scale = 0.20f + 0.80f * hi_blend;
        float deg_jit_amt = 1.1f + 5.9f * hi_blend;
        float idle_lope = smoothstep01((1300.0f - cur_rpm) / 500.0f);
        float jitter_amt = 0.14f + 0.05f * idle_lope;
        float base_width = 114.0f - 10.0f * hi_blend - 18.0f * sm_load * hi_blend;
        /* Keep sharp blowdown edge across all RPMs for mean, snarly bite. */
        float snarl_amt = 0.35f + 0.65f * sm_load;
        /* Close-cam off-throttle engine-braking presence (stays loud right
         * behind the car instead of fading like a distant drive-by mic). */
        float overrun_presence = (1.0f - sm_load) *
                                 smoothstep01((cur_rpm - 1400.0f) / 2200.0f) *
                                 (in_gear ? (0.45f + 0.55f * cur_clu) : 0.65f);
        float deg_per_ms = cur_rpm * 0.006f;

        float bank_a = 0.0f;
        float bank_b = 0.0f;
        float cdeg = (float)engine->crank_deg;
        int fired_cyl = -1;

        for (int c = 0; c < TWID_NUM_CYLINDERS; ++c) {
            float runner_deg = k_cyl_angle_deg[c] +
                               deg_off_scale * (k_cyl_deg_off[c] + k_cyl_ms_off[c] * deg_per_ms);
            float base_dist = cdeg - runner_deg;
            while (base_dist < 0.0f) base_dist += 720.0f;
            while (base_dist >= 720.0f) base_dist -= 720.0f;

            /* Re-seed cylinder jitter at mid-cycle (360 deg, pulse strictly 0)
             * so timing arrival jitter never causes a mid-firing jump/click. */
            if (engine->cyl_prev_dist[c] < 360.0f && base_dist >= 360.0f) {
                engine->cyl_jitter[c] = 1.0f + jitter_amt * rng_bipolar(&engine->rng_state);
                engine->cyl_width_jit[c] = 1.0f + (0.06f + 0.06f * hi_blend) * rng_bipolar(&engine->rng_state);
                engine->cyl_deg_jit[c] = deg_jit_amt * rng_bipolar(&engine->rng_state);
            }
            /* Detect new cylinder exhaust stroke for crank-synchronous pops. */
            if (base_dist < engine->cyl_prev_dist[c]) {
                fired_cyl = c;
            }
            engine->cyl_prev_dist[c] = base_dist;

            float dist = base_dist - engine->cyl_deg_jit[c];
            if (dist < 0.0f) dist += 720.0f;
            else if (dist >= 720.0f) dist -= 720.0f;

            float trim_c = k_cyl_trim_low[c] * (1.0f - hi_blend) + k_cyl_trim[c] * hi_blend;
            float width = base_width * engine->cyl_width_jit[c];
            float p = cylinder_pulse(dist, width, snarl_amt) * trim_c * engine->cyl_jitter[c];
            if (c < 4) {
                bank_a += p;
            } else {
                bank_b += p;
            }
        }

        /* Apply rev-limiter / upshift cut and close-cam level curve so
         * off-throttle engine braking stays menacingly close to WOT while
         * leaving headroom for explosive overrun pops above the limiter knee. */
        float rpm_gain = 0.82f + 0.16f * clampf(rpm_norm, 0.0f, 1.0f);
        float thr_gain = 0.70f + 0.40f * sm_load + 0.16f * overrun_presence;
        float cyl_scale = run_env * cut_gain * rpm_gain * thr_gain * 0.32f;
        bank_a *= cyl_scale;
        bank_b *= cyl_scale;

        /* Track both smoothed blowdown envelope and fast firing-locked rasp
         * envelope (fast ~2 ms attack / ~6 ms release) for snarly WOT roar. */
        float abs_pulse = fabsf(bank_a) + fabsf(bank_b);
        engine->blowdown_env += (abs_pulse - engine->blowdown_env) * (inv_sr * 180.0f);
        float rasp_rate = (abs_pulse > engine->rasp_env) ? (inv_sr * 520.0f) : (inv_sr * 170.0f);
        engine->rasp_env += (abs_pulse - engine->rasp_env) * clampf(rasp_rate, 0.005f, 0.45f);

        /* Crank-synchronous two-mode overrun pop/bang scheduler.
         *   Type 1 (37-39s): heavy brap-BANG burst on sharp lift-off / downshift
         *   Type 2 (27-29s): lively staccato popcorn overrun train
         *   Burble:          deep low-RPM deceleration puffs */
        engine->pop_valve_env *= (1.0f - inv_sr * 13.0f);
        if (engine->pop_cooldown > 0.0f) {
            engine->pop_cooldown -= inv_sr;
        }
        if (crackle_scale > 0.0f && engine->overrun_energy > 0.08f &&
            cur_thr < 0.14f && cur_rpm > 1350.0f &&
            engine->pop_cooldown <= 0.0f && fired_cyl >= 0) {
            float e_ov = clampf(engine->overrun_energy, 0.0f, 1.35f);
            float rpm_p = clampf((cur_rpm - 1350.0f) / 3600.0f, 0.30f, 1.0f);
            float amp = crackle_scale * (0.48f + 0.56f * e_ov) * (0.55f + 0.45f * rpm_p);
            int bank = (fired_cyl < 4) ? 0 : 1;
            int kind;
            if (e_ov > 0.55f) {
                kind = 0; /* Type 1 heavy blast/bang */
            } else if (e_ov > 0.15f && cur_rpm > 1900.0f) {
                kind = 1; /* Type 2 staccato popcorn pop */
            } else {
                kind = 2; /* Deep low-RPM burble */
            }
            trigger_pop_voice_ex(engine, amp, kind, bank);

            if (engine->burst_remaining > 0) {
                engine->burst_remaining--;
                /* Locked to cylinder exhaust strokes with short refractory floor. */
                engine->pop_cooldown = (kind == 0) ? (0.016f + 0.022f * rng_unif(&engine->rng_state))
                                                   : (0.018f + 0.032f * rng_unif(&engine->rng_state));
            } else {
                if (kind == 0) {
                    engine->pop_cooldown = 0.055f + 0.095f * rng_unif(&engine->rng_state);
                    engine->burst_remaining = 2 + (int)(rng_unif(&engine->rng_state) * 3.0f);
                } else if (kind == 1) {
                    engine->pop_cooldown = 0.055f + 0.085f * rng_unif(&engine->rng_state);
                    engine->burst_remaining = 3 + (int)(rng_unif(&engine->rng_state) * 3.5f);
                } else {
                    engine->pop_cooldown = 0.075f + 0.120f * rng_unif(&engine->rng_state);
                    engine->burst_remaining = 1 + (int)(rng_unif(&engine->rng_state) * 2.0f);
                }
            }
        }

        /* Synthesize active pop voices: heavy in-pipe blast goes DIRECTLY into
         * bank_a / bank_b before saturation, X-pipe delays & 540 Hz throat EQ! */
        float pop_direct = 0.0f;
        float pop_pipe_a = 0.0f;
        float pop_pipe_b = 0.0f;

        for (int i = 0; i < TWID_MAX_POP_VOICES; ++i) {
            twid_pop_voice_t *v = &engine->pops[i];
            if (!v->active) continue;

            float age = v->age;
            v->age += inv_sr;
            if (age > 0.015f + v->boom_decay * 5.5f) {
                v->active = 0;
                continue;
            }

            /* 1) In-pipe exhaust blast pressure wave (routed into engine bank!). */
            float bpulse = in_pipe_blast_pulse(age, v->pulse_width) * v->polarity;
            float pipe_sig = bpulse * v->pipe_gain * v->amplitude;
            if (v->bank == 0) pop_pipe_a += pipe_sig;
            else              pop_pipe_b += pipe_sig;

            /* 2) Optional pitch-free tailpipe-exit shock crack + warm blast body. */
            float wn_crack = rng_bipolar(&engine->rng_state);
            float wn_boom  = rng_bipolar(&engine->rng_state);

            float env_crack = expf(-age / v->crack_decay);
            float c_lp_c = clampf((float)(TWID_TWO_PI * 4200.0 * (double)inv_sr), 0.10f, 0.72f);
            float c_hp_c = clampf((float)(TWID_TWO_PI * 550.0  * (double)inv_sr), 0.02f, 0.22f);
            v->crack_lp += (wn_crack - v->crack_lp) * c_lp_c;
            v->crack_hp += (v->crack_lp - v->crack_hp) * c_hp_c;
            float crack = fast_tanh((v->crack_lp - v->crack_hp) * 2.6f) * env_crack * v->crack_gain;

            float env_boom = expf(-age / v->boom_decay) * (age < 0.0012f ? (age / 0.0012f) : 1.0f);
            float b_lp_c = clampf((float)(TWID_TWO_PI * 180.0 * (double)inv_sr), 0.008f, 0.12f);
            v->boom_lp1 += (wn_boom - v->boom_lp1) * b_lp_c;
            v->boom_lp2 += (v->boom_lp1 - v->boom_lp2) * b_lp_c;
            float boom = v->boom_lp2 * env_boom * (3.6f + 2.4f * v->crack_gain);

            pop_direct += (crack * 0.72f + boom * 0.34f) * v->amplitude;
        }

        /* Mix in-pipe overrun blasts directly into their exhaust banks! */
        bank_a += pop_pipe_a * 0.58f;
        bank_b += pop_pipe_b * 0.58f;

        /* Mild asymmetric saturation *per bank* before summing preserves the
         * cross-plane 2nd-order and half-order subharmonics physically. */
        float pipe_drive = 1.45f + 0.95f * sm_load + 0.45f * overrun_presence + 0.55f * engine->pop_valve_env;
        float sat_a = pipe_saturate(bank_a, pipe_drive, 0.24f);
        float sat_b = pipe_saturate(bank_b, pipe_drive * 0.96f, -0.18f);

        /* Slight Bank B lowpass asymmetry models unequal dual-pipe routing. */
        engine->lp_bank_b += (sat_b - engine->lp_bank_b) * 0.62f;
        sat_b = engine->lp_bank_b * 0.74f;

        /* Dual-bank exhaust manifold delay lines with X-pipe cross-coupling. */
        float del_a = engine->delay_a[engine->delay_idx_a];
        float del_b = engine->delay_b[engine->delay_idx_b];

        float in_a = sat_a + 0.22f * del_a + 0.09f * del_b;
        float in_b = sat_b + 0.19f * del_b + 0.09f * del_a;

        engine->delay_a[engine->delay_idx_a] = fast_tanh(in_a);
        engine->delay_b[engine->delay_idx_b] = fast_tanh(in_b);

        if (++engine->delay_idx_a >= engine->delay_len_a) engine->delay_idx_a = 0;
        if (++engine->delay_idx_b >= engine->delay_len_b) engine->delay_idx_b = 0;

        float exhaust = (sat_a * 0.58f + sat_b * 0.48f) + (del_a * 0.28f + del_b * 0.24f);

        /* Periodic update of close-cam body formants, stainless header rasp
         * (1.9-2.35 kHz), and open active-exhaust valve LP so low RPM, WOT, and
         * off-throttle overrun all keep raw close-mic bite. */
        if (--engine->filter_countdown <= 0) {
            engine->filter_countdown = 32;
            float sub_db   = 8.0f * (1.0f - hi_blend) + 3.0f * hi_blend;
            float body_db  = 8.0f * (1.0f - hi_blend) + 1.5f * hi_blend;
            float snarl_db = 2.5f * (1.0f - hi_blend) + 8.0f * hi_blend;
            float rasp_hz  = 1900.0f + 450.0f * hi_blend;
            float rasp_db  = 2.5f + 4.0f * sm_load + 1.5f * overrun_presence;

            biquad_set_peaking(&engine->eq_sub,   sr,  95.0f,  1.05f, sub_db);
            biquad_set_peaking(&engine->eq_body,  sr, 180.0f,  1.10f, body_db);
            biquad_set_peaking(&engine->eq_snarl, sr, 540.0f,  1.10f, snarl_db);
            biquad_set_peaking(&engine->eq_rasp,  sr, rasp_hz, 1.15f, rasp_db);

            float lp_hz = 1550.0f + 1250.0f * clampf(rpm_norm, 0.0f, 1.0f)
                                  + 1600.0f * sm_load
                                  + 1050.0f * overrun_presence;
            lp_hz += 1200.0f * engine->pop_valve_env;
            lp_hz = clampf(lp_hz, 1200.0f, 5400.0f);
            biquad_set_lowpass(&engine->active_lp, sr, lp_hz, 0.85f);
        }

        /* Exhaust body EQ chain. */
        exhaust = biquad_process(&engine->dc_hp, exhaust);
        exhaust = biquad_process(&engine->eq_sub, exhaust);
        exhaust = biquad_process(&engine->eq_body, exhaust);
        exhaust = biquad_process(&engine->eq_snarl, exhaust);
        exhaust = biquad_process(&engine->eq_rasp, exhaust);
        exhaust = biquad_process(&engine->active_lp, exhaust);

        /* Mean asymmetric pipe bite across WOT and off-throttle overrun. */
        float final_drive = 1.35f + 0.95f * sm_load + 0.35f * overrun_presence;
        exhaust = pipe_saturate(exhaust, final_drive, 0.11f * (0.4f + 0.6f * sm_load));

        /* High-band (>650 Hz) asymmetric harmonic snarl exciter: adds pure
         * firing-locked 1.2-5.5 kHz stainless-pipe harmonics across ALL RPMs
         * and off-throttle overrun without muddying the 60-260 Hz bass rumble. */
        float g_hp_c = clampf((float)(TWID_TWO_PI * 650.0 * (double)inv_sr), 0.02f, 0.25f);
        engine->grit_hp += (exhaust - engine->grit_hp) * g_hp_c;
        float exhaust_hi = exhaust - engine->grit_hp;
        float grit = fast_tanh((exhaust_hi + 0.14f) * 2.8f) - fast_tanh(0.14f * 2.8f);
        exhaust += grit * (0.22f + 0.24f * sm_load + 0.14f * overrun_presence);

        /* Firing-locked churning jet-exhaust roar (600-3800 Hz 2-pole LP
         * turbulence active at low RPM, WOT, and close-cam overrun). */
        float wn_rasp = rng_bipolar(&engine->rng_state);
        float r_lp_c = clampf((float)(TWID_TWO_PI * 3800.0 * (double)inv_sr), 0.14f, 0.78f);
        float r_hp_c = clampf((float)(TWID_TWO_PI * 600.0 * (double)inv_sr), 0.02f, 0.26f);
        engine->rasp_lp  += (wn_rasp - engine->rasp_lp) * r_lp_c;
        engine->rasp_lp2 += (engine->rasp_lp - engine->rasp_lp2) * r_lp_c;
        engine->rasp_hp  += (engine->rasp_lp2 - engine->rasp_hp) * r_hp_c;
        float rasp_bp = engine->rasp_lp2 - engine->rasp_hp;
        float rasp_rpm_scale = 0.40f + 0.60f * hi_blend;
        float rasp_gain = run_env * (0.08f + 0.34f * sm_load + 0.22f * overrun_presence)
                                  * rasp_rpm_scale * engine->rasp_env * 2.5f;
        float rasp_sig = fast_tanh(rasp_bp * rasp_gain * 1.35f);

        /* Synchronized exhaust gas-flow turbulence noise (warm lower rush). */
        float wn_turb = rng_bipolar(&engine->rng_state);
        float t_lp_c = clampf(0.18f / engine->sr_scale, 0.04f, 0.46f);
        engine->turb_lp1 += (wn_turb - engine->turb_lp1) * t_lp_c;
        engine->turb_lp2 += (engine->turb_lp1 - engine->turb_lp2) * t_lp_c;
        engine->turb_hp1 += (engine->turb_lp2 - engine->turb_hp1) * clampf(0.022f / engine->sr_scale, 0.005f, 0.08f);
        float turb_bp = engine->turb_lp2 - engine->turb_hp1;
        float turb_gain = run_env * (0.032f + 0.085f * sm_load + 0.045f * overrun_presence)
                                  * (0.45f + 0.75f * engine->blowdown_env);
        float turbulence = turb_bp * turb_gain + rasp_sig * 0.78f;

        /* 2-pole ~4.4 kHz lowpass on direct pop-crack bus keeps close-cam bangs
         * crisp and immediate without thin 5-12 kHz aluminum-can crinkle. */
        float p_lp_c = clampf((float)(TWID_TWO_PI * 4400.0 * (double)inv_sr), 0.16f, 0.72f);
        engine->pop_lp1 += (pop_direct - engine->pop_lp1) * p_lp_c;
        engine->pop_lp2 += (engine->pop_lp1 - engine->pop_lp2) * p_lp_c;
        float pop_with_tail = engine->pop_lp2;

        /* Subtle Roots supercharger whine under positive throttle (F-Type V8). */
        float sc_sig = 0.0f;
        if (cur_thr > 0.12f && cur_rpm > 1400.0f) {
            float sc_hz = cur_rpm * (2.5f * 4.0f / 60.0f); /* 4-lobe Eaton TVS-style. */
            if (sc_hz < sr * 0.42f) {
                engine->sc_phase += (double)sc_hz * (double)inv_sr;
                if (engine->sc_phase >= 1.0) engine->sc_phase -= 1.0;
                float sc_gain = run_env * (cur_thr - 0.12f) * clampf(rpm_norm, 0.0f, 1.0f) * 0.026f;
                sc_sig = sinf((float)(TWID_TWO_PI * engine->sc_phase)) * sc_gain;
            }
        }

        /* ZF 6S-45 gearbox layer: distinct reverse whine, subtle forward whirr,
         * and mechanical shift clunk transient. */
        float gbx_sig = 0.0f;
        if (gearbox_vol > 0.0f) {
            if (in_gear && cur_spd > 0.3f) {
                float spd_norm = clampf(cur_spd / 25.0f, 0.0f, 2.0f);
                float base_hz = cur_spd * (is_reverse ? 52.0f : 11.5f) * (gear_ratio / 2.2f);
                base_hz = clampf(base_hz, 80.0f, sr * 0.40f);
                engine->gear_phase += (double)base_hz * (double)inv_sr;
                if (engine->gear_phase >= 1.0) engine->gear_phase -= 1.0;
                float ph = (float)(TWID_TWO_PI * engine->gear_phase);

                if (is_reverse) {
                    /* Straight-cut reverse gear whine (fundamental + 2nd harmonic). */
                    float r_amp = gearbox_vol * clampf(cur_spd / 8.0f, 0.0f, 1.0f) *
                                  (0.055f + 0.065f * cur_clu * (0.35f + 0.65f * cur_thr));
                    gbx_sig += (sinf(ph) * 0.72f + sinf(ph * 2.0f) * 0.28f) * r_amp;
                } else {
                    /* Subtle helical/race forward gearbox whirr under load. */
                    float f_amp = gearbox_vol * clampf(spd_norm * 0.5f, 0.0f, 0.85f) *
                                  (0.006f + 0.014f * cur_clu * (0.25f + 0.75f * cur_thr));
                    gbx_sig += (sinf(ph) * 0.80f + sinf(ph * 2.0f) * 0.20f) * f_amp;
                }
            }

            if (engine->shift_clunk_active > 0.0f) {
                engine->shift_clunk_age += inv_sr;
                if (engine->shift_clunk_age > 0.055f) {
                    engine->shift_clunk_active = 0.0f;
                } else {
                    float ce = expf(-engine->shift_clunk_age / 0.011f);
                    engine->shift_clunk_phase += (float)(TWID_TWO_PI * 195.0 / (double)sr);
                    float c_wn = rng_bipolar(&engine->rng_state);
                    gbx_sig += (sinf(engine->shift_clunk_phase) * 0.75f + c_wn * 0.25f) *
                               ce * engine->shift_clunk_amp * gearbox_vol;
                }
            }
        }

        /* Sum all layers, remove residual asymmetric DC, and soft-limit. */
        float mixed = exhaust * 0.80f + pop_with_tail * 1.55f + turbulence + sc_sig + gbx_sig;
        float dc_y = mixed - engine->dc_prev_x + 0.996f * engine->dc_prev_y;
        engine->dc_prev_x = mixed;
        engine->dc_prev_y = dc_y;
        float sample = soft_limit(dc_y * master_gain);
        if (out_f32) {
            out_f32[n] = sample;
        }
        if (out_s16) {
            int32_t s = (int32_t)(sample * 32767.0f + (sample >= 0.0f ? 0.5f : -0.5f));
            if (s > 32767) s = 32767;
            if (s < -32768) s = -32768;
            out_s16[n] = (int16_t)s;
        }
    }

    engine->prev_rpm = t_rpm;
    engine->prev_throttle = t_thr;
    engine->prev_speed = t_spd;
    engine->prev_clutch = t_clu;
    engine->prev_gear = t_gear;
}

void twid_generate(twid_engine_t *engine,
                   float rpm,
                   float throttle,
                   float vehicle_speed,
                   float clutch,
                   twid_gear_t gear,
                   float *out_samples,
                   size_t num_samples) {
    twid_generate_core(engine, rpm, throttle, vehicle_speed, clutch, gear,
                       out_samples, NULL, num_samples);
}

void twid_generate_s16(twid_engine_t *engine,
                       float rpm,
                       float throttle,
                       float vehicle_speed,
                       float clutch,
                       twid_gear_t gear,
                       int16_t *out_samples,
                       size_t num_samples) {
    twid_generate_core(engine, rpm, throttle, vehicle_speed, clutch, gear,
                       NULL, out_samples, num_samples);
}

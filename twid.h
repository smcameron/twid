#ifndef TWID_H
#define TWID_H

/*
 * twid - "That Which I Desire"
 *
 * Procedural pre-2018 Jaguar F-Type 5.0L cross-plane V8 engine & exhaust audio
 * synthesizer in pure C99 with zero dynamic allocation.
 *
 * Models:
 *   - 90-degree cross-plane V8 8-cylinder firing order with uneven per-bank
 *     intervals (90-180-270-180 deg) producing authentic 2nd-order rumble,
 *     4th-order firing fundamental, and half-order burble.
 *   - Dual-bank exhaust manifold delay lines with X-pipe cross-coupling,
 *     active-valve lowpass filtering, and resonant body formants calibrated
 *     against real F-Type exhaust recordings.
 *   - Polyphonic overrun pops, crackles, and rolling burbles on throttle
 *     lift-off and downshifts, plus ignition-cut upshift barks.
 *   - ZF S6-45 6-speed gearbox layer (straight-cut reverse whine, subtle
 *     forward-gear whirr, and mechanical shift clunks).
 *   - Subtle gas-flow turbulence and supercharger whine under load.
 *   - Smooth per-sample block interpolation so large buffers (e.g. 100 ms at
 *     10 Hz) have zero boundary clicks or pitch stepping.
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TWID_DELAY_MAX_SAMPLES 512
#define TWID_MAX_POP_VOICES    6
#define TWID_NUM_CYLINDERS     8

/* Gearbox selection for the 6-speed ZF 6S-45 gearbox. */
typedef enum twid_gear {
    TWID_GEAR_REVERSE = -1,
    TWID_GEAR_NEUTRAL = 0,
    TWID_GEAR_1       = 1,
    TWID_GEAR_2       = 2,
    TWID_GEAR_3       = 3,
    TWID_GEAR_4       = 4,
    TWID_GEAR_5       = 5,
    TWID_GEAR_6       = 6
} twid_gear_t;

/* Synthesizer configuration parameters. */
typedef struct twid_config {
    float sample_rate;       /* Output sample rate in Hz (default 44100.0f). */
    float idle_rpm;          /* Warm idle speed in RPM (default 780.0f). */
    float redline_rpm;       /* Fuel/ignition cut RPM (default 6600.0f). */
    float crackle_intensity; /* 0.0f = off, 1.0f = pre-2018 F-Type (default). */
    float gearbox_volume;    /* 0.0f = off, 1.0f = default. */
    float master_gain;       /* Output gain before soft limiter (default 0.85f). */
} twid_config_t;

/* Direct Form II Transposed biquad filter state. */
typedef struct twid_biquad {
    float b0, b1, b2;
    float a1, a2;
    float z1, z2;
} twid_biquad_t;

/* Single polyphonic in-pipe exhaust blast / overrun pop voice.
 * Fires directly inside the same cylinder exhaust bank (before manifold
 * saturation, X-pipe delays, and the 540 Hz throat formant) so pops sound
 * like real retarded-ignition blasts through the Jaguar exhaust system,
 * optionally paired with a pitch-free tailpipe-exit shock crack. */
typedef struct twid_pop_voice {
    int   active;
    int   bank;          /* 0 = Bank A (left), 1 = Bank B (right). */
    int   kind;          /* 0 = Type 1 heavy blast, 1 = Type 2 popcorn, 2 = burble. */
    float age;           /* Seconds elapsed since trigger. */
    float polarity;      /* +1.0f or -1.0f pressure front polarity. */
    float amplitude;     /* Peak voice amplitude. */
    float pulse_width;   /* In-pipe pressure blast duration (s). */
    float pipe_gain;     /* Strong in-pipe drive routed into bank_a/bank_b. */
    float crack_gain;    /* Tailpipe-exit shock crack gain (post-EQ). */
    float crack_decay;   /* Fast broadband crack decay constant (s). */
    float boom_decay;    /* Warm low-end blast body decay constant (s). */
    float crack_lp;      /* Sweeping LP state for broadband crack. */
    float crack_hp;      /* Gentle HP state (~550 Hz) for crack edge. */
    float boom_lp1;      /* 2-pole ~180 Hz LP state 1 for blast body. */
    float boom_lp2;      /* 2-pole ~180 Hz LP state 2 for blast body. */
} twid_pop_voice_t;

/* Per-instance synthesizer state. No heap allocation; safe to stack/embed. */
typedef struct twid_engine {
    twid_config_t config;
    float inv_sample_rate;
    float sr_scale;          /* sample_rate / 44100.0f */

    /* PRNG state (xorshift32) for deterministic synthesis. */
    uint32_t rng_state;

    /* Previous call parameters for click-free linear block interpolation. */
    int         initialized;
    float       prev_rpm;
    float       prev_throttle;
    float       prev_speed;
    float       prev_clutch;
    twid_gear_t prev_gear;

    /* Crankshaft and per-cylinder combustion state. */
    double crank_deg;                         /* 0..720 degrees (4-stroke cycle). */
    float  cyl_jitter[TWID_NUM_CYLINDERS];    /* Per-firing amplitude jitter. */
    float  cyl_width_jit[TWID_NUM_CYLINDERS]; /* Per-firing pulse width jitter. */
    float  cyl_deg_jit[TWID_NUM_CYLINDERS];   /* Per-firing timing arrival jitter. */
    float  cyl_prev_dist[TWID_NUM_CYLINDERS]; /* Mid-cycle trigger for re-seeding. */

    /* Exhaust thermal / overrun / rev-limiter / shift states. */
    float exhaust_heat;      /* 0..1 slow heat accumulator (~8-10s decay). */
    float overrun_energy;    /* 0..1.5 crackle drive energy on lift-off. */
    float pop_cooldown;      /* Minimum refractory time between pops (s). */
    float pop_valve_env;     /* Opens active_lp momentarily on in-pipe blasts. */
    int   burst_remaining;   /* Remaining pops inside current rapid cluster. */
    float upshift_cut_timer; /* Remaining ignition-cut upshift bark time (s). */
    float limiter_phase;     /* Rev-limiter rhythmic cut phase. */
    float blowdown_env;      /* Fast envelope following exhaust pulses. */
    float smoothed_load;     /* Smoothed engine load for tone/filter. */

    /* Dual-bank exhaust manifold delay lines + X-pipe feedback. */
    float delay_a[TWID_DELAY_MAX_SAMPLES];
    float delay_b[TWID_DELAY_MAX_SAMPLES];
    int   delay_len_a;
    int   delay_len_b;
    int   delay_idx_a;
    int   delay_idx_b;
    float lp_bank_b;         /* Slight tone asymmetry between exhaust banks. */

    /* Exhaust body EQ & active valve filter chain. */
    twid_biquad_t dc_hp;
    twid_biquad_t eq_sub;      /* ~105 Hz chest resonance. */
    twid_biquad_t eq_body;     /* ~185 Hz primary body formant. */
    twid_biquad_t eq_snarl;    /* ~430 Hz midrange snarl formant. */
    twid_biquad_t eq_rasp;     /* ~1200 Hz load-dependent upper rasp. */
    twid_biquad_t active_lp;   /* Dynamic active-exhaust lowpass filter. */
    int           filter_countdown;

    /* Gas-flow turbulence, firing-locked rasp & output polish filters. */
    float turb_lp1;
    float turb_lp2;
    float turb_hp1;
    float rasp_lp;
    float rasp_lp2;
    float rasp_hp;
    float rasp_env;
    float grit_hp;
    float pop_lp1;
    float pop_lp2;
    float dc_prev_x;
    float dc_prev_y;

    /* Supercharger whine & gearbox / driveline phases. */
    double sc_phase;
    double gear_phase;
    float  shift_clunk_age;
    float  shift_clunk_amp;
    float  shift_clunk_phase;
    float  shift_clunk_active;

    /* Polyphonic overrun pop/crackle voices. */
    twid_pop_voice_t pops[TWID_MAX_POP_VOICES];
} twid_engine_t;

/* Return sensible pre-2018 Jaguar F-Type V8 defaults for the given rate. */
twid_config_t twid_default_config(float sample_rate);

/* Initialize an engine instance. If config is NULL, uses 44100 Hz defaults. */
void twid_init(twid_engine_t *engine, const twid_config_t *config);

/* Convenience initializer using default configuration at sample_rate Hz. */
void twid_init_default(twid_engine_t *engine, float sample_rate);

/* Reset all audio/DSP state while preserving configuration. */
void twid_reset(twid_engine_t *engine);

/*
 * Generate mono float32 audio samples in [-1.0f, 1.0f].
 *
 * Parameters:
 *   engine        - initialized engine instance (maintains state across calls)
 *   rpm           - current engine speed in revolutions per minute [0..12000]
 *   throttle      - throttle pedal position [0.0f = closed, 1.0f = WOT]
 *   vehicle_speed - vehicle forward/reverse speed magnitude in m/s [0..150]
 *   clutch        - clutch engagement [0.0f = pedal fully depressed /
 *                   disengaged, 1.0f = pedal fully released / engaged]
 *   gear          - current ZF 6S-45 gear (TWID_GEAR_REVERSE, NEUTRAL, 1..6)
 *   out_samples   - destination buffer for mono float32 samples
 *   num_samples   - number of samples to write (e.g. 4410 for 100 ms @ 44.1 kHz)
 */
void twid_generate(twid_engine_t *engine,
                   float rpm,
                   float throttle,
                   float vehicle_speed,
                   float clutch,
                   twid_gear_t gear,
                   float *out_samples,
                   size_t num_samples);

/* Convenience wrapper outputting signed 16-bit PCM samples. */
void twid_generate_s16(twid_engine_t *engine,
                       float rpm,
                       float throttle,
                       float vehicle_speed,
                       float clutch,
                       twid_gear_t gear,
                       int16_t *out_samples,
                       size_t num_samples);

#ifdef __cplusplus
}
#endif

#endif /* TWID_H */

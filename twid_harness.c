#include "twid.h"

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

/* Realistic ZF S6-45 6-speed manual ratios paired with F-Type final drive. */
static const float k_zf_ratios[8] = {
    3.73f, /* R */
    0.00f, /* N */
    4.11f, /* 1 */
    2.32f, /* 2 */
    1.54f, /* 3 */
    1.18f, /* 4 */
    1.00f, /* 5 */
    0.85f  /* 6 */
};
static const float k_final_drive = 3.31f;
static const float k_wheel_radius_m = 0.34f;
static const float k_idle_rpm = 780.0f;
static const float k_redline_rpm = 6600.0f;

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* Simple 16-bit mono PCM WAV writer. */
static void write_u16_le(FILE *fp, uint16_t v) {
    uint8_t b[2];
    b[0] = (uint8_t)(v & 0xFFu);
    b[1] = (uint8_t)((v >> 8) & 0xFFu);
    fwrite(b, 1, 2, fp);
}

static void write_u32_le(FILE *fp, uint32_t v) {
    uint8_t b[4];
    b[0] = (uint8_t)(v & 0xFFu);
    b[1] = (uint8_t)((v >> 8) & 0xFFu);
    b[2] = (uint8_t)((v >> 16) & 0xFFu);
    b[3] = (uint8_t)((v >> 24) & 0xFFu);
    fwrite(b, 1, 4, fp);
}

static int write_wav_s16(const char *path, const int16_t *samples, size_t count, uint32_t sr) {
    FILE *fp = fopen(path, "wb");
    if (!fp) {
        fprintf(stderr, "Error opening %s for write: %s\n", path, strerror(errno));
        return -1;
    }
    uint32_t data_bytes = (uint32_t)(count * sizeof(int16_t));
    fwrite("RIFF", 1, 4, fp);
    write_u32_le(fp, 36u + data_bytes);
    fwrite("WAVE", 1, 4, fp);
    fwrite("fmt ", 1, 4, fp);
    write_u32_le(fp, 16u);         /* PCM fmt chunk size */
    write_u16_le(fp, 1u);          /* PCM format */
    write_u16_le(fp, 1u);          /* Mono */
    write_u32_le(fp, sr);
    write_u32_le(fp, sr * 2u);     /* Byte rate */
    write_u16_le(fp, 2u);          /* Block align */
    write_u16_le(fp, 16u);         /* Bits per sample */
    fwrite("data", 1, 4, fp);
    write_u32_le(fp, data_bytes);
    fwrite(samples, sizeof(int16_t), count, fp);
    fclose(fp);
    return 0;
}

/* Simple 1D car + drivetrain simulation state. */
typedef struct car_sim {
    float       rpm;
    float       speed_ms;
    float       throttle;
    float       brake;
    float       clutch; /* 0 = depressed/disengaged, 1 = released/engaged */
    twid_gear_t gear;
} car_sim_t;

static void car_init(car_sim_t *c) {
    c->rpm = k_idle_rpm;
    c->speed_ms = 0.0f;
    c->throttle = 0.0f;
    c->brake = 0.0f;
    c->clutch = 1.0f;
    c->gear = TWID_GEAR_NEUTRAL;
}

static float wheel_rpm_from_speed(float speed_ms, twid_gear_t gear) {
    if (gear == TWID_GEAR_NEUTRAL) return k_idle_rpm;
    float ratio = k_zf_ratios[(int)gear + 1] * k_final_drive;
    float wheel_rps = fabsf(speed_ms) / (2.0f * 3.14159265f * k_wheel_radius_m);
    return wheel_rps * 60.0f * ratio;
}

static void car_step(car_sim_t *c, float dt) {
    float ratio = (c->gear == TWID_GEAR_NEUTRAL) ? 0.0f : k_zf_ratios[(int)c->gear + 1];
    float total_ratio = ratio * k_final_drive;

    /* Simple V8 torque curve peaking around 500 Nm (~3500-5200 RPM). */
    float rpm_norm = clampf((c->rpm - k_idle_rpm) / (k_redline_rpm - k_idle_rpm), 0.0f, 1.0f);
    float eng_torque = 340.0f + 190.0f * sinf(rpm_norm * 2.5f);
    float net_torque = c->throttle * eng_torque - (1.0f - c->throttle) * (35.0f + 65.0f * rpm_norm);

    /* Free-rev RPM target when in neutral or clutch depressed. */
    if (c->gear == TWID_GEAR_NEUTRAL || c->clutch < 0.1f) {
        float rev_rate = (c->throttle > 0.05f) ? (c->throttle * 6800.0f - 900.0f) : -3200.0f;
        if (c->rpm < k_idle_rpm + 250.0f && rev_rate < 0.0f) {
            rev_rate *= 0.35f;
        }
        c->rpm = clampf(c->rpm + rev_rate * dt, k_idle_rpm, k_redline_rpm + 80.0f);
        /* Vehicle coasts down under drag + brake. */
        float decel = 0.25f + 0.00045f * c->speed_ms * c->speed_ms + c->brake * 11.0f;
        c->speed_ms = clampf(c->speed_ms - decel * dt, 0.0f, 95.0f);
        return;
    }

    /* Drive force through gearbox & clutch engagement. */
    float mass_kg = 1650.0f;
    float wheel_force = (net_torque * total_ratio / k_wheel_radius_m) * c->clutch;
    float drag = 180.0f + 0.42f * c->speed_ms * c->speed_ms;
    float brake_force = c->brake * 16500.0f;
    float accel = (wheel_force - drag - brake_force) / mass_kg;
    c->speed_ms = clampf(c->speed_ms + accel * dt, 0.0f, 95.0f);

    float coupled_rpm = wheel_rpm_from_speed(c->speed_ms, c->gear);
    float free_rpm = c->rpm + ((c->throttle * 5400.0f - 1800.0f) * dt);
    float target_rpm = free_rpm * (1.0f - c->clutch) + coupled_rpm * c->clutch;
    float blend = 1.0f - expf(-dt * (6.0f + 16.0f * c->clutch));
    c->rpm += (target_rpm - c->rpm) * blend;
    c->rpm = clampf(c->rpm, k_idle_rpm, k_redline_rpm + 90.0f);
}

typedef struct rec_buf {
    int16_t *data;
    size_t   len;
    size_t   cap;
    float    max_rpm;
} rec_buf_t;

static void rec_init(rec_buf_t *r, size_t initial_cap) {
    r->cap = initial_cap > 0 ? initial_cap : 44100;
    r->data = (int16_t *)malloc(r->cap * sizeof(int16_t));
    r->len = 0;
    r->max_rpm = 0.0f;
}

static void rec_push(rec_buf_t *r, twid_engine_t *eng, const car_sim_t *c, size_t chunk) {
    if (r->len + chunk > r->cap) {
        r->cap = (r->cap * 2) + chunk;
        r->data = (int16_t *)realloc(r->data, r->cap * sizeof(int16_t));
    }
    twid_generate_s16(eng, c->rpm, c->throttle, c->speed_ms, c->clutch, c->gear,
                      r->data + r->len, chunk);
    r->len += chunk;
    if (c->rpm > r->max_rpm) r->max_rpm = c->rpm;
}

static void rec_finish(rec_buf_t *r, const char *dir, const char *name, uint32_t sr) {
    char path[512];
    snprintf(path, sizeof(path), "%s/%s.wav", dir, name);
    if (write_wav_s16(path, r->data, r->len, sr) == 0) {
        double sum_sq = 0.0;
        int peak = 0;
        for (size_t i = 0; i < r->len; ++i) {
            int a = abs((int)r->data[i]);
            if (a > peak) peak = a;
            double v = (double)r->data[i] / 32768.0;
            sum_sq += v * v;
        }
        double rms = sqrt(sum_sq / (double)(r->len ? r->len : 1));
        double pk_db = 20.0 * log10(((double)peak / 32768.0) + 1e-9);
        double rms_db = 20.0 * log10(rms + 1e-9);
        double dur = (double)r->len / (double)sr;
        printf("  %-28s  %5.1fs  peak=%5.1fdB  rms=%5.1fdB  max_rpm=%4.0f\n",
               path, dur, pk_db, rms_db, r->max_rpm);
    }
    free(r->data);
}

static void run_step(twid_engine_t *eng, car_sim_t *c, rec_buf_t *r,
                     size_t chunk, float dt, float duration_s) {
    int steps = (int)(duration_s / dt + 0.5f);
    if (steps < 1) steps = 1;
    for (int i = 0; i < steps; ++i) {
        car_step(c, dt);
        rec_push(r, eng, c, chunk);
    }
}

static void do_shift(twid_engine_t *eng, car_sim_t *c, rec_buf_t *r,
                     size_t chunk, float dt, twid_gear_t next_gear,
                     float post_throttle, int heel_toe) {
    float saved_rpm = c->rpm;
    c->throttle = heel_toe ? 0.65f : 0.0f;
    c->clutch = 0.0f;
    if (heel_toe) {
        /* Brief throttle blip to rev-match downshift. */
        run_step(eng, c, r, chunk, dt, 0.14f);
    } else {
        run_step(eng, c, r, chunk, dt, 0.12f);
    }
    c->gear = next_gear;
    float matched = wheel_rpm_from_speed(c->speed_ms, next_gear);
    c->rpm = clampf(heel_toe ? matched * 1.02f : (saved_rpm * 0.72f), k_idle_rpm, k_redline_rpm);
    c->clutch = 0.6f;
    c->throttle = post_throttle;
    run_step(eng, c, r, chunk, dt, 0.10f);
    c->clutch = 1.0f;
}

/* Scenario 1: Warm idle + 3 neutral rev blips with overrun crackles. */
static void scenario_idle_and_revs(const char *dir, uint32_t sr, size_t chunk) {
    twid_engine_t eng;
    twid_init_default(&eng, (float)sr);
    car_sim_t c;
    car_init(&c);
    rec_buf_t r;
    rec_init(&r, (size_t)sr * 14);
    float dt = (float)chunk / (float)sr;

    /* Warm idle. */
    c.throttle = 0.0f;
    run_step(&eng, &c, &r, chunk, dt, 2.0f);

    /* Blip 1: ~4000 RPM */
    c.throttle = 0.72f;
    while (c.rpm < 4000.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    c.throttle = 0.0f;
    run_step(&eng, &c, &r, chunk, dt, 2.4f);

    /* Blip 2: ~5500 RPM */
    c.throttle = 0.90f;
    while (c.rpm < 5500.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    c.throttle = 0.0f;
    run_step(&eng, &c, &r, chunk, dt, 2.8f);

    /* Blip 3: Redline bounce & big lift-off crackle cascade */
    c.throttle = 1.0f;
    while (c.rpm < 6580.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    run_step(&eng, &c, &r, chunk, dt, 0.35f);
    c.throttle = 0.0f;
    run_step(&eng, &c, &r, chunk, dt, 3.2f);

    rec_finish(&r, dir, "01_idle_and_revs", sr);
}

/* Scenario 2: Standing start clutch-slip launch -> WOT 1-6 -> lift-off. */
static void scenario_hard_accel_1_to_6(const char *dir, uint32_t sr, size_t chunk) {
    twid_engine_t eng;
    twid_init_default(&eng, (float)sr);
    car_sim_t c;
    car_init(&c);
    rec_buf_t r;
    rec_init(&r, (size_t)sr * 24);
    float dt = (float)chunk / (float)sr;

    /* Idle & staged launch. */
    run_step(&eng, &c, &r, chunk, dt, 1.0f);
    c.clutch = 0.0f;
    c.gear = TWID_GEAR_1;
    c.throttle = 0.45f;
    run_step(&eng, &c, &r, chunk, dt, 0.5f);

    /* Slip clutch smoothly into 1st. */
    c.throttle = 0.95f;
    for (int i = 0; i < 6; ++i) {
        c.clutch = (float)(i + 1) / 6.0f;
        car_step(&c, dt);
        rec_push(&r, &eng, &c, chunk);
    }
    c.throttle = 1.0f;
    c.clutch = 1.0f;

    /* 1st -> 2nd (with brief rev-limiter bounce in 2nd) -> 3 -> 4 -> 5 -> 6 */
    while (c.rpm < 6450.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_2, 1.0f, 0);

    while (c.rpm < 6580.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    run_step(&eng, &c, &r, chunk, dt, 0.45f); /* Rev-limiter bark! */
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_3, 1.0f, 0);

    while (c.rpm < 6400.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_4, 1.0f, 0);

    while (c.rpm < 6100.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_5, 1.0f, 0);

    run_step(&eng, &c, &r, chunk, dt, 2.2f);
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_6, 0.85f, 0);
    run_step(&eng, &c, &r, chunk, dt, 1.4f);

    /* High-speed lift-off coast. */
    c.throttle = 0.0f;
    run_step(&eng, &c, &r, chunk, dt, 3.0f);

    rec_finish(&r, dir, "02_hard_accel_1_to_6", sr);
}

/* Scenario 3: Fast 5th-gear pull -> sharp lift-off -> braking downshifts 5->1. */
static void scenario_lift_off_and_downshifts(const char *dir, uint32_t sr, size_t chunk) {
    twid_engine_t eng;
    twid_init_default(&eng, (float)sr);
    car_sim_t c;
    car_init(&c);
    rec_buf_t r;
    rec_init(&r, (size_t)sr * 16);
    float dt = (float)chunk / (float)sr;

    /* Start already cruising at ~52 m/s in 5th gear. */
    c.gear = TWID_GEAR_5;
    c.speed_ms = 52.0f;
    c.rpm = wheel_rpm_from_speed(c.speed_ms, c.gear);
    c.throttle = 0.90f;
    c.clutch = 1.0f;
    run_step(&eng, &c, &r, chunk, dt, 1.8f);

    /* Sharp throttle lift-off into heavy overrun crackles. */
    c.throttle = 0.0f;
    c.brake = 0.35f;
    run_step(&eng, &c, &r, chunk, dt, 1.8f);

    /* Heel-toe downshifts 5 -> 4 -> 3 -> 2 -> 1 */
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_4, 0.0f, 1);
    run_step(&eng, &c, &r, chunk, dt, 1.6f);

    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_3, 0.0f, 1);
    run_step(&eng, &c, &r, chunk, dt, 1.6f);

    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_2, 0.0f, 1);
    run_step(&eng, &c, &r, chunk, dt, 1.6f);

    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_1, 0.0f, 1);
    run_step(&eng, &c, &r, chunk, dt, 1.3f);

    /* Clutch in to neutral idle stop. */
    c.clutch = 0.0f;
    c.gear = TWID_GEAR_NEUTRAL;
    c.brake = 0.6f;
    run_step(&eng, &c, &r, chunk, dt, 1.8f);

    rec_finish(&r, dir, "03_lift_off_and_downshifts", sr);
}

/* Scenario 4: Canyon run (mixed cruise, overtake downshift, corner lift-off). */
static void scenario_canyon_run(const char *dir, uint32_t sr, size_t chunk) {
    twid_engine_t eng;
    twid_init_default(&eng, (float)sr);
    car_sim_t c;
    car_init(&c);
    rec_buf_t r;
    rec_init(&r, (size_t)sr * 18);
    float dt = (float)chunk / (float)sr;

    c.gear = TWID_GEAR_4;
    c.speed_ms = 28.0f;
    c.rpm = wheel_rpm_from_speed(c.speed_ms, c.gear);
    c.throttle = 0.25f;
    run_step(&eng, &c, &r, chunk, dt, 2.0f);

    /* Downshift to 2nd for aggressive overtake. */
    c.brake = 0.2f;
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_3, 0.0f, 1);
    run_step(&eng, &c, &r, chunk, dt, 0.5f);
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_2, 1.0f, 1);
    c.brake = 0.0f;

    while (c.rpm < 6400.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_3, 1.0f, 0);
    run_step(&eng, &c, &r, chunk, dt, 2.0f);

    /* Lift off entering hairpin, trail brake, crackles echo through canyon. */
    c.throttle = 0.0f;
    c.brake = 0.45f;
    run_step(&eng, &c, &r, chunk, dt, 1.6f);
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_2, 0.0f, 1);
    run_step(&eng, &c, &r, chunk, dt, 1.8f);

    /* Partial throttle balance mid-corner -> full power exit! */
    c.brake = 0.0f;
    c.throttle = 0.38f;
    run_step(&eng, &c, &r, chunk, dt, 1.2f);
    c.throttle = 1.0f;
    while (c.rpm < 6350.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_3, 0.90f, 0);
    run_step(&eng, &c, &r, chunk, dt, 1.8f);

    c.throttle = 0.0f;
    run_step(&eng, &c, &r, chunk, dt, 2.0f);

    rec_finish(&r, dir, "04_canyon_run", sr);
}

/* Scenario 5: Reverse gear straight-cut whine + clutch-slip launch. */
static void scenario_reverse_and_clutch_slip(const char *dir, uint32_t sr, size_t chunk) {
    twid_engine_t eng;
    twid_init_default(&eng, (float)sr);
    car_sim_t c;
    car_init(&c);
    rec_buf_t r;
    rec_init(&r, (size_t)sr * 13);
    float dt = (float)chunk / (float)sr;

    /* Idle -> shift into Reverse -> accelerate backwards. */
    run_step(&eng, &c, &r, chunk, dt, 1.0f);
    c.clutch = 0.0f;
    c.gear = TWID_GEAR_REVERSE;
    run_step(&eng, &c, &r, chunk, dt, 0.3f);

    c.throttle = 0.38f;
    for (int i = 0; i < 8; ++i) {
        c.clutch = (float)(i + 1) / 8.0f;
        car_step(&c, dt);
        rec_push(&r, &eng, &c, chunk);
    }
    c.clutch = 1.0f;
    c.throttle = 0.42f;
    run_step(&eng, &c, &r, chunk, dt, 2.4f);

    /* Lift off in Reverse and brake to stop. */
    c.throttle = 0.0f;
    c.brake = 0.35f;
    run_step(&eng, &c, &r, chunk, dt, 1.8f);

    /* Neutral pause. */
    c.clutch = 0.0f;
    c.gear = TWID_GEAR_NEUTRAL;
    c.speed_ms = 0.0f;
    c.brake = 0.0f;
    run_step(&eng, &c, &r, chunk, dt, 1.0f);

    /* Slow clutch-slip 1st gear pull then coast. */
    c.gear = TWID_GEAR_1;
    c.throttle = 0.50f;
    for (int i = 0; i < 12; ++i) {
        c.clutch = (float)(i + 1) / 12.0f;
        car_step(&c, dt);
        rec_push(&r, &eng, &c, chunk);
    }
    c.clutch = 1.0f;
    c.throttle = 0.70f;
    run_step(&eng, &c, &r, chunk, dt, 2.0f);
    c.throttle = 0.0f;
    run_step(&eng, &c, &r, chunk, dt, 2.0f);

    rec_finish(&r, dir, "05_reverse_and_clutch_slip", sr);
}

/* Scenario 6: Compact ~19s highlight reel. */
static void scenario_demo_showcase(const char *dir, uint32_t sr, size_t chunk) {
    twid_engine_t eng;
    twid_init_default(&eng, (float)sr);
    car_sim_t c;
    car_init(&c);
    rec_buf_t r;
    rec_init(&r, (size_t)sr * 22);
    float dt = (float)chunk / (float)sr;

    /* Idle & one big rev blip. */
    run_step(&eng, &c, &r, chunk, dt, 1.4f);
    c.throttle = 0.92f;
    while (c.rpm < 5600.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    c.throttle = 0.0f;
    run_step(&eng, &c, &r, chunk, dt, 2.0f);

    /* Hard pull 1 -> 2 -> 3 -> 4. */
    c.clutch = 0.0f;
    c.gear = TWID_GEAR_1;
    c.throttle = 0.8f;
    for (int i = 0; i < 5; ++i) {
        c.clutch = (float)(i + 1) / 5.0f;
        car_step(&c, dt);
        rec_push(&r, &eng, &c, chunk);
    }
    c.throttle = 1.0f;
    c.clutch = 1.0f;
    while (c.rpm < 6450.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_2, 1.0f, 0);
    while (c.rpm < 6450.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_3, 1.0f, 0);
    while (c.rpm < 6200.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_4, 1.0f, 0);
    run_step(&eng, &c, &r, chunk, dt, 1.3f);

    /* Big lift-off pops & heel-toe downshifts 4 -> 3 -> 2 -> idle. */
    c.throttle = 0.0f;
    c.brake = 0.4f;
    run_step(&eng, &c, &r, chunk, dt, 1.8f);
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_3, 0.0f, 1);
    run_step(&eng, &c, &r, chunk, dt, 1.5f);
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_2, 0.0f, 1);
    run_step(&eng, &c, &r, chunk, dt, 1.6f);
    c.clutch = 0.0f;
    c.gear = TWID_GEAR_NEUTRAL;
    run_step(&eng, &c, &r, chunk, dt, 1.4f);

    rec_finish(&r, dir, "06_demo_showcase", sr);
}

/* Scenario 7: Direct A/B match for exhaust.wav 9.0s-13.0s acceleration pull
 * (rolling 2nd-gear WOT ~3600->6250 RPM, crisp upshift to 3rd ~4650->6000 RPM,
 * followed by sharp throttle lift-off with heavy exhaust bangs). */
static void scenario_accel_ref_9_to_13s(const char *dir, uint32_t sr, size_t chunk) {
    twid_engine_t eng;
    twid_init_default(&eng, (float)sr);
    car_sim_t c;
    car_init(&c);
    rec_buf_t r;
    rec_init(&r, (size_t)sr * 8);
    float dt = (float)chunk / (float)sr;

    /* Start rolling in 2nd gear at ~3600 RPM. */
    c.gear = TWID_GEAR_2;
    c.clutch = 1.0f;
    c.rpm = 3600.0f;
    c.speed_ms = c.rpm / (60.0f * k_zf_ratios[TWID_GEAR_2 + 1] * k_final_drive)
                 * (2.0f * 3.14159265f * k_wheel_radius_m);
    c.throttle = 1.0f;
    while (c.rpm < 6250.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }

    /* Crisp upshift into 3rd gear (~4650 RPM -> ~6000 RPM). */
    do_shift(&eng, &c, &r, chunk, dt, TWID_GEAR_3, 1.0f, 0);
    c.rpm = 4650.0f;
    c.speed_ms = c.rpm / (60.0f * k_zf_ratios[TWID_GEAR_3 + 1] * k_final_drive)
                 * (2.0f * 3.14159265f * k_wheel_radius_m);
    while (c.rpm < 6000.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }

    /* Sharp lift-off for heavy overrun bangs & thunder tails. */
    c.throttle = 0.0f;
    c.brake = 0.25f;
    run_step(&eng, &c, &r, chunk, dt, 2.2f);

    rec_finish(&r, dir, "07_accel_ref_9_to_13s", sr);
}

/* Scenario 8: Dedicated overrun pops & bangs showcase covering both
 * exhaust.wav reference styles:
 *   0-3.5s:  Hard 2nd-gear pull -> lift-off (Type 1: 37-39s brap-BANG burst)
 *   3.5-8.5s: Sustained 5000->1500 RPM coast-down (Type 2: 27-29s staccato
 *            popcorn overrun train tapering into deep low-RPM burbles)
 *   8.5-11.5s: Neutral rev blip to 6000 RPM -> lift-off cascade to idle. */
static void scenario_overrun_pops_showcase(const char *dir, uint32_t sr, size_t chunk) {
    twid_engine_t eng;
    twid_init_default(&eng, (float)sr);
    car_sim_t c;
    car_init(&c);
    rec_buf_t r;
    rec_init(&r, (size_t)sr * 13);
    float dt = (float)chunk / (float)sr;

    /* Part 1: 2nd-gear hard pull -> sharp lift-off (Type 1 brap-BANG). */
    c.gear = TWID_GEAR_2;
    c.clutch = 1.0f;
    c.rpm = 3800.0f;
    c.speed_ms = c.rpm / (60.0f * k_zf_ratios[TWID_GEAR_2 + 1] * k_final_drive)
                 * (2.0f * 3.14159265f * k_wheel_radius_m);
    c.throttle = 1.0f;
    while (c.rpm < 6200.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    c.throttle = 0.0f;
    c.brake = 0.30f;
    run_step(&eng, &c, &r, chunk, dt, 1.9f);

    /* Part 2: Sustained coast-down 5000 -> 1500 RPM (Type 2 popcorn train). */
    c.gear = TWID_GEAR_3;
    c.rpm = 5000.0f;
    c.speed_ms = c.rpm / (60.0f * k_zf_ratios[TWID_GEAR_3 + 1] * k_final_drive)
                 * (2.0f * 3.14159265f * k_wheel_radius_m);
    c.throttle = 0.65f;
    c.brake = 0.0f;
    run_step(&eng, &c, &r, chunk, dt, 0.35f);
    c.throttle = 0.0f;
    c.brake = 0.35f;
    run_step(&eng, &c, &r, chunk, dt, 4.4f);

    /* Part 3: Neutral rev blip to 6000 RPM -> lift-off cascade to idle. */
    c.gear = TWID_GEAR_NEUTRAL;
    c.clutch = 1.0f;
    c.brake = 0.0f;
    c.speed_ms = 0.0f;
    c.rpm = 1200.0f;
    c.throttle = 0.95f;
    while (c.rpm < 6000.0f) { car_step(&c, dt); rec_push(&r, &eng, &c, chunk); }
    c.throttle = 0.0f;
    run_step(&eng, &c, &r, chunk, dt, 2.5f);

    rec_finish(&r, dir, "08_overrun_pops_showcase", sr);
}

/* Scenario 9: Deep low-RPM rumble reference matching exhaust.wav
 *   0.0-2.4s: Warm idle (780 RPM) with chesty cross-plane V8 lope
 *   2.4-5.6s: Loaded 3rd-gear roll-on 1400->3600 RPM (exhaust.wav 7-9s)
 *   5.6-9.2s: Deep baritone 4th-gear pull/cruise 1800->2900 RPM (106-108s). */
static void scenario_low_rpm_rumble_ref(const char *dir, uint32_t sr, size_t chunk) {
    twid_engine_t eng;
    twid_init_default(&eng, (float)sr);
    car_sim_t c;
    car_init(&c);
    rec_buf_t r;
    rec_init(&r, (size_t)sr * 10);
    float dt = (float)chunk / (float)sr;

    /* Part 1: Warm idle. */
    c.gear = TWID_GEAR_NEUTRAL;
    c.clutch = 1.0f;
    c.throttle = 0.0f;
    c.rpm = k_idle_rpm;
    run_step(&eng, &c, &r, chunk, dt, 2.4f);

    /* Part 2: Loaded 3rd-gear roll-on ~1400 -> ~3600 RPM (7-9s style). */
    c.gear = TWID_GEAR_3;
    c.clutch = 1.0f;
    c.rpm = 1400.0f;
    c.speed_ms = c.rpm / (60.0f * k_zf_ratios[TWID_GEAR_3 + 1] * k_final_drive)
                 * (2.0f * 3.14159265f * k_wheel_radius_m);
    c.throttle = 0.52f;
    while (c.rpm < 3600.0f && r.len < (size_t)sr * 6) {
        car_step(&c, dt);
        rec_push(&r, &eng, &c, chunk);
    }

    /* Part 3: Deep baritone 4th-gear pull ~1800 -> ~2900 RPM (106-108s style). */
    c.gear = TWID_GEAR_4;
    c.rpm = 1800.0f;
    c.speed_ms = c.rpm / (60.0f * k_zf_ratios[TWID_GEAR_4 + 1] * k_final_drive)
                 * (2.0f * 3.14159265f * k_wheel_radius_m);
    c.throttle = 0.55f;
    while (c.rpm < 2900.0f && r.len < (size_t)sr * 10) {
        car_step(&c, dt);
        rec_push(&r, &eng, &c, chunk);
    }
    run_step(&eng, &c, &r, chunk, dt, 0.8f);

    rec_finish(&r, dir, "09_low_rpm_rumble_ref", sr);
}

static void print_usage(const char *prog) {
    printf("Usage: %s [-o dir] [-c chunk_ms] [-r sample_rate] [-s scenario]\n", prog);
    printf("Scenarios: all, idle_and_revs, hard_accel_1_to_6,\n");
    printf("           lift_off_and_downshifts, canyon_run,\n");
    printf("           reverse_and_clutch_slip, demo_showcase,\n");
    printf("           accel_ref_9_to_13s, overrun_pops_showcase,\n");
    printf("           low_rpm_rumble_ref\n");
}

int main(int argc, char **argv) {
    const char *out_dir = "out";
    float chunk_ms = 100.0f;
    uint32_t sr = 44100u;
    const char *scenario = "all";

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "-o") == 0 && i + 1 < argc) {
            out_dir = argv[++i];
        } else if (strcmp(argv[i], "-c") == 0 && i + 1 < argc) {
            chunk_ms = (float)atof(argv[++i]);
        } else if (strcmp(argv[i], "-r") == 0 && i + 1 < argc) {
            sr = (uint32_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "-s") == 0 && i + 1 < argc) {
            scenario = argv[++i];
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            fprintf(stderr, "Unknown option: %s\n", argv[i]);
            print_usage(argv[0]);
            return 1;
        }
    }

    if (chunk_ms < 1.0f || chunk_ms > 500.0f) {
        fprintf(stderr, "chunk_ms must be in [1, 500]\n");
        return 1;
    }
    if (sr < 8000u || sr > 192000u) {
        fprintf(stderr, "sample_rate must be in [8000, 192000]\n");
        return 1;
    }

    if (mkdir(out_dir, 0755) != 0 && errno != EEXIST) {
        fprintf(stderr, "Failed to create directory %s: %s\n", out_dir, strerror(errno));
        return 1;
    }

    size_t chunk = (size_t)((double)sr * (double)chunk_ms / 1000.0 + 0.5);
    if (chunk < 1) chunk = 1;

    printf("=== twid scenario harness ===\n");
    printf("Output: %s | Sample rate: %u Hz | Chunk: %.1f ms (%zu samples, %.1f Hz)\n",
           out_dir, sr, chunk_ms, chunk, (double)sr / (double)chunk);

    int all = (strcmp(scenario, "all") == 0);
    int ran = 0;

    if (all || strcmp(scenario, "idle_and_revs") == 0) {
        scenario_idle_and_revs(out_dir, sr, chunk);
        ran++;
    }
    if (all || strcmp(scenario, "hard_accel_1_to_6") == 0) {
        scenario_hard_accel_1_to_6(out_dir, sr, chunk);
        ran++;
    }
    if (all || strcmp(scenario, "lift_off_and_downshifts") == 0) {
        scenario_lift_off_and_downshifts(out_dir, sr, chunk);
        ran++;
    }
    if (all || strcmp(scenario, "canyon_run") == 0) {
        scenario_canyon_run(out_dir, sr, chunk);
        ran++;
    }
    if (all || strcmp(scenario, "reverse_and_clutch_slip") == 0) {
        scenario_reverse_and_clutch_slip(out_dir, sr, chunk);
        ran++;
    }
    if (all || strcmp(scenario, "demo_showcase") == 0) {
        scenario_demo_showcase(out_dir, sr, chunk);
        ran++;
    }
    if (all || strcmp(scenario, "accel_ref_9_to_13s") == 0) {
        scenario_accel_ref_9_to_13s(out_dir, sr, chunk);
        ran++;
    }
    if (all || strcmp(scenario, "overrun_pops_showcase") == 0) {
        scenario_overrun_pops_showcase(out_dir, sr, chunk);
        ran++;
    }
    if (all || strcmp(scenario, "low_rpm_rumble_ref") == 0) {
        scenario_low_rpm_rumble_ref(out_dir, sr, chunk);
        ran++;
    }

    if (ran == 0) {
        fprintf(stderr, "Unknown scenario: %s\n", scenario);
        print_usage(argv[0]);
        return 1;
    }
    return 0;
}

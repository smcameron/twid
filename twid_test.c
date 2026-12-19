#include "twid.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int g_failures = 0;

#define CHECK(cond, msg)                                                      \
    do {                                                                      \
        if (!(cond)) {                                                        \
            fprintf(stderr, "FAIL: %s (%s:%d)\n", (msg), __FILE__, __LINE__); \
            g_failures++;                                                     \
        } else {                                                              \
            printf("PASS: %s\n", (msg));                                      \
        }                                                                     \
    } while (0)

static float calc_rms(const float *buf, size_t n) {
    double sum = 0.0;
    for (size_t i = 0; i < n; ++i) {
        sum += (double)buf[i] * (double)buf[i];
    }
    return (float)sqrt(sum / (double)n);
}

static float calc_peak(const float *buf, size_t n) {
    float pk = 0.0f;
    for (size_t i = 0; i < n; ++i) {
        float a = fabsf(buf[i]);
        if (a > pk) pk = a;
    }
    return pk;
}

/* Compute Hann-windowed DFT magnitude at a single frequency in Hz. */
static float dft_mag_hz(const float *buf, size_t n, float sr, float freq_hz) {
    double re = 0.0;
    double im = 0.0;
    double w_step = 2.0 * M_PI * (double)freq_hz / (double)sr;
    for (size_t i = 0; i < n; ++i) {
        double win = 0.5 * (1.0 - cos(2.0 * M_PI * (double)i / (double)(n - 1)));
        double x = (double)buf[i] * win;
        double ang = w_step * (double)i;
        re += x * cos(ang);
        im -= x * sin(ang);
    }
    return (float)sqrt(re * re + im * im) / (float)n;
}

static void test_edge_cases_and_safety(void) {
    twid_engine_t eng;
    twid_init_default(&eng, 44100.0f);

    /* Null / zero-length safety. */
    twid_generate(NULL, 1000.0f, 0.5f, 0.0f, 1.0f, TWID_GEAR_NEUTRAL, NULL, 0);
    float one = 0.0f;
    twid_generate(&eng, 1000.0f, 0.5f, 0.0f, 1.0f, TWID_GEAR_NEUTRAL, &one, 0);
    twid_generate(&eng, 1000.0f, 0.5f, 0.0f, 1.0f, TWID_GEAR_NEUTRAL, &one, 1);
    CHECK(isfinite(one) && fabsf(one) <= 1.0f, "single-sample generation finite & bounded");

    /* Extreme & NaN/Inf inputs. */
    size_t n = 4410;
    float *buf = (float *)malloc(n * sizeof(float));
    int bad = 0;
    float nan_v = 0.0f / 0.0f;
    float inf_v = 1.0f / 0.0f;

    twid_generate(&eng, nan_v, inf_v, -50.0f, 5.0f, (twid_gear_t)99, buf, n);
    for (size_t i = 0; i < n; ++i) {
        if (!isfinite(buf[i]) || fabsf(buf[i]) > 1.0f) bad++;
    }
    twid_generate(&eng, -1000.0f, -1.0f, inf_v, nan_v, (twid_gear_t)-99, buf, n);
    for (size_t i = 0; i < n; ++i) {
        if (!isfinite(buf[i]) || fabsf(buf[i]) > 1.0f) bad++;
    }
    twid_generate(&eng, 20000.0f, 1.0f, 200.0f, 1.0f, TWID_GEAR_6, buf, n);
    for (size_t i = 0; i < n; ++i) {
        if (!isfinite(buf[i]) || fabsf(buf[i]) > 1.0f) bad++;
    }
    CHECK(bad == 0, "NaN/Inf/extreme inputs produce finite samples in [-1, 1]");

    /* 64-sample and 44100-sample calls. */
    twid_generate(&eng, 3200.0f, 0.7f, 20.0f, 1.0f, TWID_GEAR_3, buf, 64);
    float *big = (float *)malloc(44100 * sizeof(float));
    twid_generate(&eng, 3200.0f, 0.7f, 20.0f, 1.0f, TWID_GEAR_3, big, 44100);
    int big_bad = 0;
    for (size_t i = 0; i < 44100; ++i) {
        if (!isfinite(big[i]) || fabsf(big[i]) > 1.0f) big_bad++;
    }
    CHECK(big_bad == 0, "1-second (44100-sample) block safe & bounded");

    free(buf);
    free(big);
}

static void test_s16_consistency(void) {
    twid_engine_t e_f, e_s;
    twid_init_default(&e_f, 44100.0f);
    twid_init_default(&e_s, 44100.0f);

    const size_t n = 4410;
    float *fb = (float *)malloc(n * sizeof(float));
    int16_t *sb = (int16_t *)malloc(n * sizeof(int16_t));

    /* Run steady WOT then sharp lift-off to verify event parity too. */
    twid_generate(&e_f, 4800.0f, 1.0f, 25.0f, 1.0f, TWID_GEAR_2, fb, n);
    twid_generate_s16(&e_s, 4800.0f, 1.0f, 25.0f, 1.0f, TWID_GEAR_2, sb, n);

    int max_err = 0;
    for (size_t i = 0; i < n; ++i) {
        int32_t expected = (int32_t)(fb[i] * 32767.0f + (fb[i] >= 0.0f ? 0.5f : -0.5f));
        int err = abs((int)sb[i] - (int)expected);
        if (err > max_err) max_err = err;
    }

    twid_generate(&e_f, 4200.0f, 0.0f, 23.0f, 1.0f, TWID_GEAR_2, fb, n);
    twid_generate_s16(&e_s, 4200.0f, 0.0f, 23.0f, 1.0f, TWID_GEAR_2, sb, n);
    for (size_t i = 0; i < n; ++i) {
        int32_t expected = (int32_t)(fb[i] * 32767.0f + (fb[i] >= 0.0f ? 0.5f : -0.5f));
        int err = abs((int)sb[i] - (int)expected);
        if (err > max_err) max_err = err;
    }

    CHECK(max_err <= 1, "twid_generate_s16 matches twid_generate within 1 LSB");
    free(fb);
    free(sb);
}

static void test_determinism(void) {
    twid_engine_t a, b;
    twid_init_default(&a, 44100.0f);
    twid_init_default(&b, 44100.0f);

    const size_t n = 4410;
    float *ba = (float *)malloc(n * sizeof(float));
    float *bb = (float *)malloc(n * sizeof(float));

    twid_generate(&a, 5000.0f, 0.9f, 30.0f, 1.0f, TWID_GEAR_3, ba, n);
    twid_generate(&b, 5000.0f, 0.9f, 30.0f, 1.0f, TWID_GEAR_3, bb, n);
    int same = (memcmp(ba, bb, n * sizeof(float)) == 0);

    twid_generate(&a, 4200.0f, 0.0f, 28.0f, 1.0f, TWID_GEAR_3, ba, n);
    twid_generate(&b, 4200.0f, 0.0f, 28.0f, 1.0f, TWID_GEAR_3, bb, n);
    same = same && (memcmp(ba, bb, n * sizeof(float)) == 0);

    CHECK(same, "identical inputs produce bit-identical outputs");
    free(ba);
    free(bb);
}

static void test_chunk_boundary_smoothness(void) {
    twid_engine_t eng;
    twid_init_default(&eng, 44100.0f);

    const size_t chunk = 4410; /* 100 ms @ 44.1 kHz (10 Hz). */
    const size_t num_chunks = 10;
    const size_t total = chunk * num_chunks;
    float *buf = (float *)malloc(total * sizeof(float));

    for (size_t c = 0; c < num_chunks; ++c) {
        float rpm = 1500.0f + 4500.0f * ((float)(c + 1) / (float)num_chunks);
        float spd = 10.0f + 30.0f * ((float)(c + 1) / (float)num_chunks);
        twid_generate(&eng, rpm, 0.85f, spd, 1.0f, TWID_GEAR_3, buf + c * chunk, chunk);
    }

    float max_interior = 0.0f;
    float max_boundary = 0.0f;
    for (size_t i = 1; i < total; ++i) {
        float d = fabsf(buf[i] - buf[i - 1]);
        if (i % chunk == 0) {
            if (d > max_boundary) max_boundary = d;
        } else {
            if (d > max_interior) max_interior = d;
        }
    }
    printf("  [info] max_boundary_delta=%.4f  max_interior_delta=%.4f\n",
           max_boundary, max_interior);
    CHECK(max_boundary <= max_interior * 1.15f + 0.01f,
          "100 ms (10 Hz) chunk boundaries have no step clicks");
    free(buf);
}

static void test_v8_harmonics_and_load(void) {
    const float sr = 44100.0f;
    const size_t chunk = 4410;
    twid_engine_t eng;
    twid_init_default(&eng, sr);

    float *idle = (float *)malloc(chunk * 4 * sizeof(float));
    float *wot  = (float *)malloc(chunk * 6 * sizeof(float));

    /* Idle at 780 RPM. */
    for (int i = 0; i < 4; ++i) {
        twid_generate(&eng, 780.0f, 0.0f, 0.0f, 1.0f, TWID_GEAR_NEUTRAL, idle + i * chunk, chunk);
    }
    float rms_idle = calc_rms(idle + chunk, chunk * 3);

    /* Steady 3000 RPM WOT (2nd order = 100 Hz, 4th order = 200 Hz). */
    twid_reset(&eng);
    for (int i = 0; i < 6; ++i) {
        twid_generate(&eng, 3000.0f, 1.0f, 22.0f, 1.0f, TWID_GEAR_2, wot + i * chunk, chunk);
    }
    const float *seg = wot + chunk * 2;
    size_t seg_n = chunk * 4;
    float rms_wot = calc_rms(seg, seg_n);
    float mag_2nd = dft_mag_hz(seg, seg_n, sr, 100.0f);
    float mag_4th = dft_mag_hz(seg, seg_n, sr, 200.0f);
    float mag_off = dft_mag_hz(seg, seg_n, sr, 137.0f); /* Non-harmonic floor. */
    float ratio_2_to_4_db = 20.0f * log10f((mag_2nd + 1e-9f) / (mag_4th + 1e-9f));
    printf("  [info] rms_idle=%.3f rms_wot=%.3f mag_2nd(100Hz)=%.4f mag_4th(200Hz)=%.4f ratio=%.1fdB off=%.4f\n",
           rms_idle, rms_wot, mag_2nd, mag_4th, ratio_2_to_4_db, mag_off);

    CHECK(rms_wot > rms_idle * 1.4f, "3000 RPM WOT noticeably louder than idle");
    CHECK(mag_4th > mag_off * 4.0f, "strong 4th-order V8 firing fundamental at 200 Hz");
    CHECK(mag_2nd > mag_off * 3.0f, "strong 2nd-order cross-plane V8 rumble at 100 Hz");

    /* High-RPM WOT snarl check at 4800 RPM (crest, kurtosis, 600-2k ratio). */
    twid_reset(&eng);
    for (int i = 0; i < 6; ++i) {
        twid_generate(&eng, 4800.0f, 1.0f, 34.0f, 1.0f, TWID_GEAR_2, wot + i * chunk, chunk);
    }
    const float *sseg = wot + chunk * 2;
    size_t sn = chunk * 4;
    float s_rms = calc_rms(sseg, sn);
    float s_pk = calc_peak(sseg, sn);
    float s_crest_db = 20.0f * log10f((s_pk + 1e-9f) / (s_rms + 1e-9f));
    double m4 = 0.0;
    for (size_t i = 0; i < sn; ++i) {
        double z = (double)sseg[i] / (double)(s_rms + 1e-9f);
        m4 += z * z * z * z;
    }
    double kurt = m4 / (double)sn;

    /* Spectral snarl ratio (600-2000 Hz vs 80-600 Hz). */
    const size_t fn = 4096;
    double e_fund = 0.0, e_snarl = 0.0;
    for (size_t k = 1; k < fn / 2; ++k) {
        float f = (float)k * sr / (float)fn;
        if (f > 2200.0f) break;
        double re = 0.0, im = 0.0;
        double w_step = 2.0 * M_PI * (double)k / (double)fn;
        for (size_t n = 0; n < fn; ++n) {
            double win = 0.5 * (1.0 - cos(2.0 * M_PI * (double)n / (double)(fn - 1)));
            double x = (double)sseg[n] * win;
            double ang = w_step * (double)n;
            re += x * cos(ang);
            im -= x * sin(ang);
        }
        double pwr = re * re + im * im;
        if (f >= 80.0f && f < 600.0f) e_fund += pwr;
        if (f >= 600.0f && f < 2000.0f) e_snarl += pwr;
    }
    double snarl_db = 10.0 * log10((e_snarl + 1e-18) / (e_fund + 1e-18));
    printf("  [info] 4800 RPM WOT snarl: crest=%.1fdB kurtosis=%.2f 600-2k/80-600=%+.1fdB\n",
           s_crest_db, kurt, snarl_db);
    CHECK(s_crest_db >= 8.0f, "4800 RPM WOT crest factor >= 8.0 dB (not sine-smooth)");
    CHECK(kurt >= 2.2, "4800 RPM WOT kurtosis >= 2.2 (aggressive peaky snarl)");
    CHECK(snarl_db >= -12.0, "4800 RPM WOT upper-mid snarl (600-2k Hz) within -12 dB");

    /* Check non-octave F-Type chord orders (3x=240, 4x=320, 5x=400, 6x=480 Hz)
     * and organic periodicity (autocorrelation peak < 0.72). */
    float o3 = dft_mag_hz(sseg, sn, sr, 240.0f);
    float o4 = dft_mag_hz(sseg, sn, sr, 320.0f);
    float o5 = dft_mag_hz(sseg, sn, sr, 400.0f);
    float o6 = dft_mag_hz(sseg, sn, sr, 480.0f);
    float non_oct_db = 20.0f * log10f(((o3 + o5 + o6) / 3.0f + 1e-9f) / (o4 + 1e-9f));

    const size_t ac_n = 8192;
    double ac0 = 0.0;
    for (size_t i = 0; i < ac_n; ++i) ac0 += (double)sseg[i] * (double)sseg[i];
    float ac_peak = 0.0f;
    size_t lag_lo = (size_t)(0.0015f * sr);
    size_t lag_hi = (size_t)(0.0200f * sr);
    for (size_t lag = lag_lo; lag <= lag_hi; ++lag) {
        double sum = 0.0;
        for (size_t i = 0; i < ac_n - lag; ++i) {
            sum += (double)sseg[i] * (double)sseg[i + lag];
        }
        float r = (float)(sum / (ac0 + 1e-12));
        if (r > ac_peak) ac_peak = r;
    }
    printf("  [info] 4800 RPM orders vs 4x: 3x=%+.1fdB 5x=%+.1fdB 6x=%+.1fdB avg=%+.1fdB | ac_peak=%.3f\n",
           20.0f * log10f((o3 + 1e-9f) / (o4 + 1e-9f)),
           20.0f * log10f((o5 + 1e-9f) / (o4 + 1e-9f)),
           20.0f * log10f((o6 + 1e-9f) / (o4 + 1e-9f)),
           non_oct_db, ac_peak);
    CHECK(non_oct_db >= -14.0f, "non-octave F-Type chord orders (3x/5x/6x) strongly present");
    CHECK(ac_peak < 0.72f, "organic roaring periodicity (ac_peak < 0.72, not sterile synth)");

    free(idle);
    free(wot);
}

static void test_overrun_pops_and_crackles(void) {
    const float sr = 44100.0f;
    const size_t chunk = 4410;
    const int n_lift = 12; /* 1.2 s lift-off window. */

    twid_config_t cfg_on = twid_default_config(sr);
    cfg_on.crackle_intensity = 1.0f;
    twid_config_t cfg_off = twid_default_config(sr);
    cfg_off.crackle_intensity = 0.0f;

    twid_engine_t e_on, e_off;
    twid_init(&e_on, &cfg_on);
    twid_init(&e_off, &cfg_off);

    float *buf_on  = (float *)malloc(chunk * n_lift * sizeof(float));
    float *buf_off = (float *)malloc(chunk * n_lift * sizeof(float));

    /* Warm up at 5200 RPM WOT for 0.8 s and capture close-cam WOT reference RMS. */
    for (int i = 0; i < 8; ++i) {
        twid_generate(&e_on,  5200.0f, 1.0f, 38.0f, 1.0f, TWID_GEAR_2, buf_on,  chunk);
        twid_generate(&e_off, 5200.0f, 1.0f, 38.0f, 1.0f, TWID_GEAR_2, buf_off, chunk);
    }
    float rms_wot_ref = calc_rms(buf_off, chunk);

    /* Sharp lift-off from 5200 RPM down to 2600 RPM. */
    for (int i = 0; i < n_lift; ++i) {
        float rpm = 5200.0f - 2600.0f * ((float)(i + 1) / (float)n_lift);
        float spd = 38.0f - 18.0f * ((float)(i + 1) / (float)n_lift);
        twid_generate(&e_on,  rpm, 0.0f, spd, 1.0f, TWID_GEAR_2, buf_on  + i * chunk, chunk);
        twid_generate(&e_off, rpm, 0.0f, spd, 1.0f, TWID_GEAR_2, buf_off + i * chunk, chunk);
    }

    /* Measure pure overrun (skip first 100 ms throttle-closure transition). */
    size_t skip = chunk;
    size_t ov_n = chunk * n_lift - skip;
    float pk_on = calc_peak(buf_on + skip, ov_n);
    float pk_off = calc_peak(buf_off + skip, ov_n);
    float rms_on = calc_rms(buf_on + skip, ov_n);
    float rms_off = calc_rms(buf_off + skip, ov_n);
    float crest_on_db = 20.0f * log10f((pk_on + 1e-9f) / (rms_on + 1e-9f));
    float crest_off_db = 20.0f * log10f((pk_off + 1e-9f) / (rms_off + 1e-9f));
    /* High-RPM off-throttle engine-braking segment (5000..3800 RPM, chunks 1..6). */
    float rms_overrun_hi = calc_rms(buf_off + chunk, chunk * 5);
    float ov_vs_wot_db = 20.0f * log10f((rms_overrun_hi + 1e-9f) / (rms_wot_ref + 1e-9f));
    printf("  [info] close-cam overrun: rms_ov=%.3f vs wot=%.3f (%+.1fdB)\n",
           rms_overrun_hi, rms_wot_ref, ov_vs_wot_db);
    CHECK(rms_overrun_hi >= rms_wot_ref * 0.48f,
          "close-cam off-throttle overrun stays within ~6 dB of WOT");
    printf("  [info] lift-off crackle ON: pk=%.3f crest=%.1fdB | OFF: pk=%.3f crest=%.1fdB\n",
           pk_on, crest_on_db, pk_off, crest_off_db);

    CHECK(pk_on > pk_off * 1.4f, "overrun lift-off pops increase peak significantly");
    CHECK(rms_on > rms_off * 1.15f && crest_on_db >= crest_off_db + 0.5f,
          "overrun pops add energy & crest above loud close-cam overrun");

    /* Blast spectrum check around strongest overrun bang (prevents hollow
     * tin-can notch at 640-1280 Hz and verifies broadband shock flatness). */
    size_t pk_idx = skip;
    float best_abs = 0.0f;
    for (size_t i = skip; i < chunk * n_lift; ++i) {
        float a = fabsf(buf_on[i]);
        if (a > best_abs) { best_abs = a; pk_idx = i; }
    }
    const size_t fft_n = 2048; /* ~46.4 ms @ 44.1 kHz */
    size_t win_start = (pk_idx > (size_t)(0.005f * sr)) ? (pk_idx - (size_t)(0.005f * sr)) : skip;
    if (win_start + fft_n > chunk * n_lift) win_start = chunk * n_lift - fft_n;
    const float *wseg = buf_on + win_start;

    double e_boom = 0.0, e_low = 0.0, e_mid = 0.0, e_hi = 0.0, e_fizz = 0.0;
    for (size_t k = 1; k < fft_n / 2; ++k) {
        float f = (float)k * sr / (float)fft_n;
        if (f > 12000.0f) break;
        double re = 0.0, im = 0.0;
        double w_step = 2.0 * M_PI * (double)k / (double)fft_n;
        for (size_t n = 0; n < fft_n; ++n) {
            double win = 0.5 * (1.0 - cos(2.0 * M_PI * (double)n / (double)(fft_n - 1)));
            double x = (double)wseg[n] * win;
            double ang = w_step * (double)n;
            re += x * cos(ang);
            im -= x * sin(ang);
        }
        double pwr = re * re + im * im;
        if (f >= 150.0f  && f < 650.0f)   e_boom += pwr;
        if (f >= 320.0f  && f < 640.0f)   e_low  += pwr;
        if (f >= 640.0f  && f < 1280.0f)  e_mid  += pwr;
        if (f >= 1280.0f && f < 2560.0f)  e_hi   += pwr;
        if (f >= 5120.0f && f <= 12000.0f) e_fizz += pwr;
    }
    double mid_vs_low_db  = 10.0 * log10((e_mid + 1e-18) / (e_low + 1e-18));
    double mid_vs_hi_db   = 10.0 * log10((e_mid + 1e-18) / (e_hi  + 1e-18));
    double pipe_vs_fizz_db = 10.0 * log10((e_boom + 1e-18) / (e_fizz + 1e-18));
    double fizz_vs_body_db = 10.0 * log10((e_fizz + 1e-18) / (e_boom + e_mid + 1e-18));

    /* Sustained explosion tail (+20..+60 ms after peak vs clean overrun). */
    size_t tail_start = pk_idx + (size_t)(0.020f * sr);
    size_t tail_len = (size_t)(0.040f * sr);
    float tail_rms_on = 0.0f, tail_rms_off = 0.0f;
    if (tail_start + tail_len <= chunk * n_lift) {
        tail_rms_on  = calc_rms(buf_on  + tail_start, tail_len);
        tail_rms_off = calc_rms(buf_off + tail_start, tail_len);
    }
    printf("  [info] bang body: 640-1280 vs 320-640=%+.1fdB | vs 1280-2560=%+.1fdB | 150-650/fizz=%+.1fdB | fizz/body=%+.1fdB | tail_rms=%.3f (off=%.3f)\n",
           mid_vs_low_db, mid_vs_hi_db, pipe_vs_fizz_db, fizz_vs_body_db, tail_rms_on, tail_rms_off);
    CHECK(mid_vs_low_db >= -10.0 && mid_vs_hi_db >= -10.0,
          "overrun bang has solid 640-1280 Hz mid-body (no tin-can notch)");
    CHECK(pipe_vs_fizz_db >= 10.0 && fizz_vs_body_db <= -8.0,
          "overrun bang dominated by 150-650 Hz in-pipe punch (HF fizz <= -8 dB)");
    CHECK(tail_rms_on > tail_rms_off * 1.05f,
          "overrun bang tail rises above close-cam engine-braking floor");

    free(buf_on);
    free(buf_off);
}

static void test_reverse_gear_whine(void) {
    const float sr = 44100.0f;
    const size_t n = 16384;
    twid_engine_t e_rev, e_neu;
    twid_init_default(&e_rev, sr);
    twid_init_default(&e_neu, sr);

    float *b_rev = (float *)malloc(n * sizeof(float));
    float *b_neu = (float *)malloc(n * sizeof(float));

    /* Speed = 10 m/s in reverse: base_hz = 10 * 52 * (3.73 / 2.2) ≈ 881.6 Hz. */
    twid_generate(&e_rev, 2800.0f, 0.35f, 10.0f, 1.0f, TWID_GEAR_REVERSE, b_rev, n);
    twid_generate(&e_neu, 2800.0f, 0.35f,  0.0f, 1.0f, TWID_GEAR_NEUTRAL, b_neu, n);

    float whine_hz = 10.0f * 52.0f * (3.73f / 2.2f);
    float mag_rev = dft_mag_hz(b_rev, n, sr, whine_hz);
    float mag_neu = dft_mag_hz(b_neu, n, sr, whine_hz);
    printf("  [info] reverse whine @ %.1f Hz: rev=%.5f neu=%.5f\n", whine_hz, mag_rev, mag_neu);
    CHECK(mag_rev > mag_neu * 3.0f, "reverse gear emits distinct straight-cut gear whine");

    free(b_rev);
    free(b_neu);
}

static void test_low_rpm_rumble(void) {
    const float sr = 44100.0f;
    const size_t chunk = 4410;
    twid_engine_t eng;
    twid_init_default(&eng, sr);

    float *buf = (float *)malloc(chunk * 6 * sizeof(float));
    /* Loaded 2400 RPM baritone rumble (matching exhaust.wav 106.4-107.2s). */
    for (int i = 0; i < 6; ++i) {
        twid_generate(&eng, 2400.0f, 0.55f, 22.0f, 1.0f, TWID_GEAR_3, buf + i * chunk, chunk);
    }
    const float *seg = buf + chunk * 2;
    size_t n = chunk * 4;
    float rms = calc_rms(seg, n);

    float m2 = dft_mag_hz(seg, n, sr, 80.0f);   /* 2x @ 2400 RPM */
    float m4 = dft_mag_hz(seg, n, sr, 160.0f);  /* 4x @ 2400 RPM */
    float r_2_4_db = 20.0f * log10f((m2 + 1e-9f) / (m4 + 1e-9f));

    const size_t fn = 4096;
    double e_bar = 0.0, e_hi = 0.0, e_bite = 0.0;
    for (size_t k = 1; k < fn / 2; ++k) {
        float f = (float)k * sr / (float)fn;
        if (f > 4600.0f) break;
        double re = 0.0, im = 0.0;
        double w_step = 2.0 * M_PI * (double)k / (double)fn;
        for (size_t j = 0; j < fn; ++j) {
            double win = 0.5 * (1.0 - cos(2.0 * M_PI * (double)j / (double)(fn - 1)));
            double x = (double)seg[j] * win;
            double ang = w_step * (double)j;
            re += x * cos(ang);
            im -= x * sin(ang);
        }
        double pwr = re * re + im * im;
        if (f >= 120.0f  && f < 260.0f)  e_bar  += pwr;
        if (f >= 550.0f  && f < 2000.0f) e_hi   += pwr;
        if (f >= 1200.0f && f < 4500.0f) e_bite += pwr;
    }
    double bar_vs_hi_db = 10.0 * log10((e_bar + 1e-18) / (e_hi + 1e-18));
    double bite_vs_bar_db = 10.0 * log10((e_bite + 1e-18) / (e_bar + 1e-18));

    const size_t ac_n = 8192;
    double ac0 = 0.0;
    for (size_t i = 0; i < ac_n; ++i) ac0 += (double)seg[i] * (double)seg[i];
    float ac_peak = 0.0f;
    size_t lag_lo = (size_t)(0.004f * sr);
    size_t lag_hi = (size_t)(0.045f * sr);
    for (size_t lag = lag_lo; lag <= lag_hi; ++lag) {
        double sum = 0.0;
        for (size_t i = 0; i < ac_n - lag; ++i) sum += (double)seg[i] * (double)seg[i + lag];
        float r = (float)(sum / (ac0 + 1e-12));
        if (r > ac_peak) ac_peak = r;
    }
    printf("  [info] 2400 RPM low rumble: rms=%.3f (%.1fdB) 2x/4x=%+.1fdB 120-260/550-2k=%+.1fdB 1.2-4.5k/120-260=%+.1fdB ac=%.3f\n",
           rms, 20.0f * log10f(rms + 1e-9f), r_2_4_db, bar_vs_hi_db, bite_vs_bar_db, ac_peak);
    CHECK(rms >= 0.10f, "low-RPM 2400 rumble has strong presence (rms >= 0.10)");
    CHECK(bar_vs_hi_db >= 6.0, "120-260 Hz baritone towers >= 6 dB over 550-2000 Hz");
    CHECK(bite_vs_bar_db >= -20.0, "low-RPM 2400 retains close-cam 1.2-4.5 kHz snarl bite");
    CHECK(ac_peak >= 0.45f, "low-RPM rumble is coherent & deep (ac_peak >= 0.45)");
    CHECK(r_2_4_db >= -15.0f, "strong 2x cross-plane subharmonic rumble (>= -15 dB vs 4x)");

    free(buf);
}

int main(void) {
    printf("=== twid automated DSP & API test suite ===\n");
    test_edge_cases_and_safety();
    test_s16_consistency();
    test_determinism();
    test_chunk_boundary_smoothness();
    test_v8_harmonics_and_load();
    test_low_rpm_rumble();
    test_overrun_pops_and_crackles();
    test_reverse_gear_whine();

    if (g_failures == 0) {
        printf("\nALL TESTS PASSED.\n");
        return 0;
    }
    printf("\n%d TEST(S) FAILED.\n", g_failures);
    return 1;
}

# twid — "That Which I Desire"

Procedural pre-2018 **Jaguar F-Type 5.0L cross-plane V8** engine and exhaust audio synthesizer written in pure C99 with zero external dependencies and zero dynamic memory allocation.

Named after the Metallica *"Fuel"* lyric (*"give me fuel, give me fire, give me that which I desire"*).

## Features

- **Cross-plane V8 physical firing model** — 8 cylinders with uneven per-bank firing intervals (`90°-180°-270°-180°`), producing the characteristic 2nd-order rumble, 4th-order firing fundamental, half-order burble, and low-RPM lope.
- **Dual-bank exhaust manifold & X-pipe** — per-bank asymmetric pipe saturation, scaled delay lines, resonant body formants calibrated against real F-Type exhaust audio (`exhaust.wav`), and a load-dependent active-valve lowpass filter.
- **Pre-2018 F-Type overrun pops & crackles** — 6-voice polyphonic transient synthesizer generating rapid doublet/triplet gunshot crackles, deeper manifold backfire booms, rolling low-RPM burbles, and ignition-cut upshift barks.
- **ZF S6-45 6-speed gearbox layer** — straight-cut reverse gear whine, subtle forward-gear whirr under load, and damped mechanical shift clunks.
- **Gas-flow turbulence & supercharger whine** — envelope-synced exhaust rush plus subtle Roots supercharger whine under positive throttle.
- **Click-free chunk interpolation** — safely handles 100 ms (10 Hz) buffers, real-time 5–20 ms callbacks, or even single-sample calls without boundary clicks or pitch stepping.

## Quick Start

```c
#include "twid.h"

twid_engine_t engine;
twid_init_default(&engine, 44100.0f);

float audio[4410]; /* 100 ms @ 44.1 kHz */
twid_generate(&engine,
              4200.0f,       /* rpm */
              0.85f,         /* throttle [0.0f..1.0f] */
              28.0f,         /* vehicle_speed in m/s */
              1.0f,          /* clutch [0.0f=depressed, 1.0f=released] */
              TWID_GEAR_3,   /* TWID_GEAR_REVERSE, NEUTRAL, 1..6 */
              audio,
              4410);
```

A 16-bit PCM convenience wrapper `twid_generate_s16()` is also provided, plus `twid_default_config()` / `twid_init()` for tuning `idle_rpm`, `redline_rpm`, `crackle_intensity`, `gearbox_volume`, and `master_gain`.

## Parameters & Units

| Parameter | Type | Range / Units |
| --- | --- | --- |
| `rpm` | `float` | Engine speed in RPM (`0..12000`, clamped) |
| `throttle` | `float` | `0.0f` (closed) to `1.0f` (wide open) |
| `vehicle_speed` | `float` | Speed magnitude in `m/s` (`0..150`, clamped) |
| `clutch` | `float` | `0.0f` (pedal fully depressed / disengaged) to `1.0f` (pedal fully released / engaged) |
| `gear` | `twid_gear_t` | `TWID_GEAR_REVERSE (-1)`, `TWID_GEAR_NEUTRAL (0)`, `TWID_GEAR_1..6` |
| `out_samples` | `float *` | Mono output buffer in `[-1.0f, 1.0f]` |
| `num_samples` | `size_t` | Samples to write (e.g. `4410` for 100 ms at 44.1 kHz) |

## Notes on Real-Time Use

- **100 ms / 10 Hz cadence** works cleanly thanks to internal per-sample parameter interpolation, but for an interactive racing sim you will get much tighter pedal/shift feel at **10–20 ms (50–100 Hz)** driven directly by your audio backend callback.
- **Statefulness** is required so phase, exhaust delay lines, filter memory, heat, and crackle cascades persist smoothly across calls. Keep one `twid_engine_t` per car.
- **Mono float32 output** makes it easy for your audio engine to apply stereo panning, Doppler shift, reverb, or multi-car mixing downstream.

## Build, Test & Run Scenarios

```sh
make all      # builds libtwid.a, twid_test, and twid_harness
make test     # runs automated DSP & API verification suite
make demo     # generates 6 driving-scenario WAVs in out/ (100 ms chunks)
```

Harness options:

```sh
./twid_harness -o out -c 100 -r 44100 -s all
./twid_harness -c 10 -o out_10ms -s idle_and_revs
```

## License

This project is released into the public domain under [The Unlicense](LICENSE).

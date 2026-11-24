# Engine acoustics

The audio model in `libraries/vehicle-sim/src/audio` (prefix `aud_`) turns the engine simulation and the vehicle state into a sound pressure signal at a listener. It renders offline or in blocks. It opens no audio device.

Each source file begins with its own method notes and citations. This page gives the structure, the equations, the parameters, the checks and the limits.

## Structure

```
source table (or live engine) -> valve volume velocity per cylinder
  -> exhaust network (runners, collector, catalyst, resonator, expansion chamber,
     perforated cavity, packed absorber, tail pipe) -> radiating end
  -> intake network (runners, plenum, throttle, air box, filter, snorkel) -> radiating end
combustion dp/dt, piston slap, valve impacts -> block modal bank
gear whine, supercharger whine, tyre noise, wind noise
  -> listener (retarded-time delay, 1/r, air absorption, ground image, pan) or cabin filter
```

| Module | Role |
|---|---|
| `aud_spec` | Cylinder count, firing offsets, banks, piston geometry, valve events. No import from `libraries/vehicle-sim/src/engine`. |
| `aud_table` | Source table loader and blending over speed and throttle. |
| `aud_live` | Steps `libraries/vehicle-sim/src/engine` in lock step with the audio. Offline only. |
| `aud_wg`, `aud_elements`, `aud_duct` | Waveguide network, muffler elements, exhaust and intake builders. |
| `aud_air` | Gas properties, wall loss, ISO 9613-1 absorption. |
| `aud_mech` | Block, slap, valve train, gear, supercharger, tyre and wind sources. |
| `aud_listener` | Propagation to the listener and the cabin transfer. |
| `aud_render` | State, parameter smoothing, sample loop. |
| `aud_vehicle` | `aud_drive_block`, the vehicle hook. |

## Method

**Source.** For each operating point (speed, throttle, fuelled or fuel cut) the table holds cylinder pressure, exhaust valve mass flow and intake valve mass flow of one cylinder over 720 degrees at 1 degree resolution. Other cylinders use the same cycle shifted by their firing offset. The mean flow is removed and the rest is divided by the gas density at the valve to give volume velocity.

**Waveguide.** A duct of area S, density rho and sound speed c carries waves p+ and p-. Pressure is p+ + p-. Volume velocity is Y (p+ - p-) with Y = S / (rho c). Each duct is a pair of delay lines with a per-pass loss. Fractional delay uses 4-point Lagrange interpolation (Smith, Physical Audio Signal Processing; Laakso and others 1996).

**Junctions.** N ducts share one pressure and conserve volume velocity (Kinsler and Frey, chapter 10; Munjal, Acoustics of Ducts and Mufflers, chapter 2):

    p_J = (2 sum Y_i a_i - h) / (sum Y_i + y0),    o_i = p_J - a_i

A series resistance R (catalyst, throttle) gives Q = 2 (a_1 - a_2) / (Z_1 + Z_2 + R). A source end injects a volume velocity Q, o = a + Q / Y.

**Radiating end.** Unflanged pipe after Levine and Schwinger (Phys. Rev. 73, 383, 1948). At low ka, |R| = 1 - (ka)^2 / 2 and the end correction is 0.6133 a. A one-pole low-pass matches |R| to second order in ka and extra duct length supplies the phase. Radiated pressure at distance r is p = rho0 dQ/dt / (4 pi r), evaluated at 1 m.

**Elements.**

| Element | Equation | Source |
|---|---|---|
| Expansion chamber | TL = 10 log10 [1 + 0.25 (m - 1/m)^2 sin^2 (kL)], m = S2 / S1 | Munjal; Kinsler and Frey |
| Helmholtz resonator | f = (c / 2 pi) sqrt(A / (V L_eff)), L_eff = L + 1.7 a | Kinsler and Frey, chapter 10 |
| Side branch | TL = 20 log10 abs(1 + Z0 / (2 Zb)) | Munjal |
| Perforated cavity | hole mass M = rho (t + 0.85 d) / (n pi d^2 / 4), lumped | Sullivan and Crocker 1978 |
| Catalyst | R = k mu L / (d^2 phi S), k = 32 round, 28.45 square | Hagen-Poiseuille; Shah and London 1978 |
| Packed absorber | Delany and Bazley power laws in X = rho f / sigma | Delany and Bazley 1970 |
| Throttle | R = rho Qm / (Cd A)^2, linearised orifice | Heywood, chapter 6 |
| Gas | c = sqrt(gamma R T), gamma(T) fitted to `libraries/vehicle-sim/src/engine/eng_gas.flow` | Kinsler and Frey |
| Wall loss | alpha = sqrt(omega nu / 2) (1 + (gamma - 1) / sqrt(Pr)) / (c a) | Kinsler and Frey, chapter 8 |

**Mechanical sources.** Combustion noise is dp/dt of each cylinder, summed and passed through a six-mode block bank. Piston slap uses the side force N = [(p - p0) A - m x'' w^2] tan(beta) and places an impact at each sign change of N (Heywood, chapter 2). Valve impacts sit at the valve event angles with strength proportional to engine speed. Gear whine is teeth times shaft speed for three meshes. Tyre noise rises as 30 log10 v and wind noise as 50 log10 v.

**Listener.** For a source moving at v and a listener at rest, the delay is

    tau = [ d.v + sqrt((d.v)^2 + (c^2 - v^2) d.d) ] / (c^2 - v^2)

Reading the delay line at tau gives the exact Doppler shift. Amplitude is scaled by 1 m / (c tau). Air absorption follows ISO 9613-1 at 4 kHz as a one-pole low-pass. A ground image with reflection coefficient 0.9 is optional. The interior camera uses a coupling gain per source, an 800 Hz low-pass and four cabin modes at 61, 123, 184 and 245 Hz.

## Parameters

Values below are assumptions of this model unless a source is named. They are set in `aud_duct`, `aud_mech`, `aud_listener` and `aud_render`.

| Parameter | Value |
|---|---|
| Table resolution | 1 degree, 720 entries per curve |
| Table speed range | up to 6500 rpm, clamped above |
| Engine layouts | I4 (1-3-4-2), I6 (1-5-3-6-2-4), V6 even (120 degree spacing), V6 uneven (90 and 150 degree alternation) |
| Exhaust cooling length | 3.5 m, Newton cooling from the plenum temperature |
| Intake gas | air at 310 K |
| Expansion chamber area ratio | 6 |
| Block modes | 480, 790, 1250, 1900, 2800, 4200 Hz, Q 14 to 24 |
| Gear tooth counts | 22 (input pair), 34 (selected pair), 11 (final drive pinion) |
| Smoothing time constants | rpm 30 ms, throttle 40 ms, fuel 40 ms, speed 50 ms, exhaust temperature 500 ms |
| Sub-block length | 128 samples |
| Sample rate | 44100 Hz |

## Validation

Run `tools/run_audio_tests.sh`. All nine test programs pass.

| Check | Result |
|---|---|
| Closed-open and open-open pipe resonances | within 1e-6 relative |
| Radiating-end resonance against L + 0.6133 a | 6e-6 relative |
| Expansion-chamber TL against Munjal, 80 to 1300 Hz | worst 0.012 dB |
| Helmholtz and perforated-cavity TL | worst 0.016 dB and 1e-4 dB |
| Doppler | within 5e-6 relative |
| Distance | 6.02 dB per doubling |
| Firing frequency and harmonics, I4, I6, V6, four speeds | within 1e-4 relative |
| Uneven V6 | order-6 line cancelled, as expected for pairs 90 degrees apart |
| Table against live, steady state | 2.3 percent rms source difference, 0.002 dB radiated |
| Live tip-in | up to -2.5 dB right after the step, then -0.35 dB |
| Determinism | bit-identical |
| Ten-minute V6 render | no NaN, no subnormal state, peak 1.36 Pa |
| Click check on a swept render | jump ratio 12.9 against 21.5 for steady renders at the same rpm and speed |

The click check compares a sweep with steady renders at the sweep's own rpm and speed pairing. The ratio depends on speed, because at low speed the smooth tyre and wind noise is small and impulsive engine content sets the local rms.

Real-time factor in CPU seconds, 512-sample blocks: I4 about 40x and V6 about 30x in table mode. The slowest block takes 0.63 ms (I4) and 0.73 ms (V6) against an 11.6 ms budget. Live mode runs at about 4x. Measure with `flow run examples/audio/audio_bench.flow`. The render path allocates nothing and is marked `@lifetime(callback)`. No automated check of that rule is in the test script.

Level: a modelled full-throttle pass-by at 7.5 m reads about 72 dB(A) for the I4. Exhaust and intake levels come from the engine flows. Tyre, wind, block and gear levels are assumed. The figure is a plausibility check. Published ISO 362 pass-by values for passenger cars are about 66 to 74 dB(A), quoted from memory.

## Limits

- Wall loss is frequency independent and evaluated at 500 Hz. It over-damps low frequencies. The low-frequency volume-flow test runs with loss and side branches off.
- The engine has no V6 layout. The V6 reuses the six-cylinder simulation with its own bore and stroke, firing offsets and a two-bank exhaust.
- Valve flows are computed against the simulation's lumped exhaust plenum. Wave tuning in the pipes does not feed back into the cylinder.
- Spectrograms show horizontal lines that do not follow rpm. They are the assumed block resonances ringing between impacts.
- The texture changes near 4500 rpm, where the number of slap events changes.
- The packed absorber fit is 11 percent in amplitude off between its two fit points.
- Live mode calls engine code that is not safe in an audio callback. It is offline only.
- No listening validation was done. The model makes no claim to sound like a particular engine.

## Interface

One call per audio block:

```
aud_drive_block(st, prm, car, state, pedal, lis_x, lis_y, lis_z, lis_yaw, interior, n, out_l, out_r)
```

`st` comes from `aud_state_new` (the prepare phase, which allocates). `n` can be any length. `out_l` and `out_r` receive pressure in Pa at the listener. The call maps the vehicle state as follows.

| Audio input | Source |
|---|---|
| rpm | engine crank speed |
| throttle | driver pedal, 0 to 1 |
| fuel | 0 below 2 percent pedal above idle + 400 rpm (overrun cut), and above 99.5 percent of redline (limiter) |
| gearbox ratio | gear ratio divided by final drive, 0 while shifting |
| position, velocity | vehicle (x, y, z) mapped to audio (x, z, y), so z is up |

`AudParams` carries the fields rpm, throttle, fuel, speed, box_ratio, boost, t_exh, t_amb, the vehicle position and velocity, yaw and the listener position and yaw, plus the interior flag.

## Commands

Run from the repository root.

```
flow run examples/audio/audio_gen_tables.flow    # regenerate src tables in examples/audio/data
flow run examples/audio/audio_render_sweep.flow  # idle to limiter sweeps, WAV files in examples/audio/out
flow run examples/audio/audio_gear_pull.flow
flow run examples/audio/audio_decel.flow
flow run examples/audio/audio_driveby.flow
flow run examples/audio/audio_bench.flow         # real-time factor
python3 examples/audio/audio_plot.py             # spectrogram PNGs in docs/media
tools/run_audio_tests.sh [name-substring]
tools/check_names.sh
```

The `[paths]` entry `audio = "libraries/vehicle-sim/src/audio"` in `flow.toml` makes the modules importable as `audio.*`.

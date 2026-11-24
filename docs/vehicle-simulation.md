# Vehicle simulation

Two vehicle models share this repository. The standalone model is the original four-wheel car with a
quarter-car suspension. It drives the live example and the three recorded clips. The high-fidelity model is
the research-grade vehicle added in this branch: a six-degree-of-freedom body on four three-dimensional
suspension linkages, a Pacejka MF 6.2 tire, a compliant drivetrain with differentials, a brake system with
ABS, traction and stability control, and a metrics suite with a telemetry recorder. Both are written in Flow,
are fixed-step and are deterministic, and both call kernels from
[Herbie](https://github.com/flooooooooooow/herbie). This document is not a safety case. See [Limits](#limits-of-the-high-fidelity-model) and [Limits of the standalone model](#limits-of-the-standalone-model).

![lap](media/lap.gif)

| Clip | What it shows |
|---|---|
| `docs/media/lap.gif` | One 45 s lap of a generated track in the electric car (standalone model), shown at 3.5 times real time. |
| `docs/media/corner.gif` | A 40 m radius skidpad in the combustion car (standalone model) at rising speed. |
| `docs/media/brake.gif` | A stop from 100 km/h with ABS (standalone model). |
| `docs/media/drive.gif` | The drivable example (`examples/vehicle/drive.flow`, standalone model). |

The clips were re-recorded on this branch and are byte-identical to the committed files, so the standalone
model and its examples are unchanged. `examples/vehicle/drive.flow` keeps the standalone model. It has no flag
for the high-fidelity model: the drive session (`vehicle.drivesession`) is built on the standalone state type.

## Which model is used where

| Model | Modules | Used by |
|---|---|---|
| Standalone | `vehicle.vehicle`, `suspension`, `tire`, `driveline`, `brakes`, `aero`, `steering`, `autopilot`, `drivesession`, `enginecar` | `examples/vehicle/lap.flow`, `corner.flow`, `brake.flow`, `drive.flow`, `drive_replay.flow`, tests `test_static` to `test_drive_replay` |
| High-fidelity | `vehicle.hifi` and the modules in the table below | `examples/vehicle/metrics_*.flow`, `tools/run_metrics.sh`, tests `test_kin_*`, `test_sus_*`, `test_mf62`, `test_tiremodel*`, `test_dtr_*`, `test_dif_*`, `test_bks_*`, `test_hifi_*`, `test_hnd_*`, `test_trn_*`, `test_dlc`, `test_rid_*`, `test_prf_*`, `test_cyc_*` |

## High-fidelity model

### Modules

| Module | Prefix | Contents | Page |
|---|---|---|---|
| `vehicle.numeric` | `nm` | Linear solve, QR eigenvalues (Hessenberg reduction and shifted QR), f64 dual numbers | this page |
| `vehicle.kinematics`, `kinpresets` | `kin`, `kp` | Double wishbone and MacPherson linkages as a 3D constraint solve, kinematic metrics | [suspension](vehicle/suspension.md) |
| `vehicle.suspunit` | `sus` | Spring, bilinear damper, bump stops, anti-roll bar, compliance steer | [suspension](vehicle/suspension.md) |
| `vehicle.mf62`, `tiremodel` | `mf`, `tm` | MF 6.2 forces, transient slip, three-node thermal model, pressure, rolling resistance, vertical spring | [tire](vehicle/tire.md) |
| `vehicle.drivetrain`, `diffs`, `torquemap` | `dtr`, `dif`, `tq` | Clutch, six-speed gearbox, differentials, centre coupling, half-shafts, engine and electric sources, engine adapter | [drivetrain](vehicle/drivetrain.md) |
| `vehicle.brakesys` | `bks` | Pad friction against temperature, fade, bias, ABS, traction control, stability control | [drivetrain](vehicle/drivetrain.md) |
| `vehicle.hifi`, `hifipreset`, `hifienergy` | `hv`, `hp`, `he` | Multibody body, contact, step, presets, energy and power ledger | [chassis](vehicle/chassis.md) |
| `vehicle.steersys`, `aeromap`, `roadsurface`, `inertia` | `sts`, `am`, `rsf`, `ine` | Steering with column compliance and assist, aerodynamic maps, road with grade, bank and profile, inertia tensor | [chassis](vehicle/chassis.md) |
| `vehicle.metrics.*` | `csv`, `tel`, `lt`, `rg`, `rdp`, `cmf`, `lin`, `hnd`, `trn`, `dlc`, `rid`, `prf`, `cyc`, `lpd` | CSV writer, telemetry recorder, lap timer, rig helpers, ISO 8608 road, ISO 2631 weighting, and the analyses | [metrics](vehicle-metrics.md) |

### Step

`hvStep(state, params, input, road, dt)` returns the next state and a diagnostic. Per step:

1. Solve the four linkages for the current travels and the rack position (Newton, warm start, about 0.4 microseconds each).
2. Find the tire contact on the road and evaluate the tires (MF 6.2 with transient slip, heat and pressure).
3. Step the brake system (ABS, traction and stability control) and the drivetrain, which returns four wheel torques and their slopes against wheel speed.
4. Assemble and solve the ten by ten multibody system for the body accelerations and the four travel accelerations.
5. Integrate (semi-implicit Euler), solve each wheel spin implicitly with the brake torque inside the step, advance the steering system.
6. Return the diagnostic: per-wheel slip, loads, forces, temperatures, travels, damper forces, drivetrain and brake outputs, aerodynamic loads, and the power terms.

The multibody formulation, the contact model and the parameters are in [chassis](vehicle/chassis.md). A step takes about
20 microseconds of CPU, so a 1800 s drive cycle at 2 ms runs in about 20 s.

### Figures

Every figure is produced by `tools/run_metrics.sh` from the CSV files in `docs/media/data/`.

| Figure | What it shows |
|---|---|
| ![tire curves](media/tire_curves.png) | Steady-state MF 6.2 forces at four loads and the combined-slip friction ellipse at 4 kN. |
| ![suspension kinematics](media/suspension_kinematics.png) | Camber, toe, roll centre height, motion ratio, caster and kingpin inclination against wheel travel for the front and rear double wishbone. |
| ![understeer](media/understeer_curve.png) | Steer angle minus L/R against lateral acceleration on R = 50 m (ISO 4138), roll angle, and axle friction utilisation on the skidpad ramp. |
| ![g-g](media/gg_diagram.png) | Acceleration pairs from steering ramps at held longitudinal acceleration, their limits, and the lap telemetry. |
| ![bode](media/bode_yaw.png) | Yaw rate over road wheel angle against frequency at 80 km/h, vehicle and bicycle model. |
| ![step steer](media/step_steer.png) | Step steer response at 100 km/h against the bicycle model, with roll and sideslip. |
| ![sine with dwell](media/sine_dwell.png) | Yaw rate ratio after a sine with dwell against steering amplitude, with and without ESC. |
| ![double lane change](media/double_lane_change.png) | ISO 3888-1 course and the path at the highest passable speed. |
| ![lap telemetry](media/lap_telemetry.png) | Speed, accelerations, tire loads, angles and engine power over one lap. |
| ![power and brake traces](media/power_brake_traces.png) | Power in and dissipated, disc temperatures and pedals over the lap. |
| ![launch](media/performance_launch.png) | Full throttle launch: speed and gear, engine power through the shifts, the 400 m run. |
| ![braking](media/performance_braking.png) | Stopping distance and mean deceleration against speed with ABS, and fade over twelve stops. |
| ![ride](media/ride_modes.png) | Damper trade-off between comfort and dynamic load, and the modes of the linearised model. |
| ![cycle](media/drive_cycle.png) | The simplified drive cycle and fuel used. |

### Engine adapter interface

The drivetrain asks an engine for one record and receives one record (`vehicle.torquemap`).

    TqIn  { crankSpeed: rad/s, throttle: 0..1, crankAngle: rad, dt: s }
    TqOut { torque: N m, grossTorque: N m, frictionTorque: N m, inertia: kg m^2,
            fuelRate: kg/s, fuelPower: W, frictionPower: W }

`torque` is the net torque that accelerates the crank. `inertia` is the rotating inertia the engine presents on the crank. The
default implementation `tqEvaluate` calls `herbie.engine.mappedEngineStep` with a zero time step and a zero load. A crank-resolved
engine computes a `TqOut` from its own state and calls `dtrStepWithTorque(p, s, u, tq, dt)`. It reads the crank speed from
`s.engineSpeed`, returns the torque averaged over the step, and reports its own inertia if it differs from the Herbie value. The
full specification is in [drivetrain](vehicle/drivetrain.md#engine-adapter).

### What accurate means for each subsystem

| Subsystem | Accurate means | Where it stops |
|---|---|---|
| Linkage kinematics | Constraint residual below 1e-11 m, planar cases and closed-form instant centres and roll centres to 1e-6, motion ratio to 1e-9 | Hardpoints are assumptions. No link or upright mass, no bushing compliance except the optional compliance steer |
| Tire | The equations of MF 6.2 evaluated as written with the TNO 205/60R15 coefficient set (peak mu, stiffness, trail, pressure scaling within 1e-6 of the coefficient expressions) | Not validated against measured force curves. Thermal parameters are assumptions. Forward rolling only. Mx is checked for sign only |
| Chassis | Statics to 0.005 percent, load transfer and roll gradient to 1 to 5 percent of closed forms, energy closure within 1.6 percent of the energy that flows through | Wheel carrier inertia, link masses and the spin-inertia reaction on the body are neglected. No rollover, wheel lift beyond the stops, or reversing |
| Drivetrain | Closed forms of clutch momentum transfer, gear ratios and efficiency, differential splits to 1e-9, half-shaft frequency to 0.01 percent, energy closure within 0.5 percent | First-order damping error in the half-shaft decay (-2.7 percent at 0.125 ms). No wheelspin guard in the auto-shift. No reverse or torque converter |
| Brakes and controllers | Fade, pressure lag and disc heating against closed forms to 1e-6, ABS within 2 percent of ideal on the rig | ABS 6 to 19 percent over the closed-form stop on the vehicle. Controller gains are assumptions. ESC is checked for wheel choice and torque only |
| Handling | Yaw gain within 5 percent and the step response within 8 percent of the bicycle model. Understeer gradient is 2.2 times the bicycle value and the budget explains 73 percent of the tire part | The reference is a linear model. No real vehicle data |
| Ride and performance | Frequencies within 6 percent of closed forms except roll, 0 to 100 km/h within 4 percent, top speed within 0.2 percent | Roll mode has a 34 percent gap to its closed form. The cycle is not the WLTC |

### Validation matrix

Each row is a result printed by the named test on this branch. The reference is a closed form, a value derived from the model's own
coefficient set, or a published table, as stated. A match with a value derived from the coefficients shows that the code evaluates the
equations as written. It does not validate the tire against a real tire. Full tables with every row and tolerance are on the subsystem pages.

**Suspension** ([suspension](vehicle/suspension.md))

| Quantity | Reference | Source | Model | Error |
|---|---|---|---|---|
| Constraint residual, 3 presets, travel +-0.1 m, rack +-0.04 m | 0 | link lengths | 2.5e-15 m | |
| Roll centre height, planar short-long arm | 70.588 mm | front-view construction, Milliken ch. 17 | 70.588 mm | below 1 um |
| Roll centre migration at +-5 mm | -1.811457 | construction | -1.811457 | below 0.2 percent |
| Camber gain, Dual autodiff against 3D solver | 33.7034 deg/m | four-bar circle intersection | 33.7110 | 2.3e-4 |
| Motion ratio, spring on arm | 0.727607 | lever ratio times cos(angle) | 0.727607 | below 1e-9 |
| Anti-roll bar wheel rate | 6922.742 N/m | 2 Kt r^2 / arm^2 | 6922.739 | 5e-7 |
| Steer ratio | 567.65 deg/m | plan lever of the tie rod | 564.01 | 0.64 percent |
| Ackermann outer angle at 10 deg inner | 9.065 deg | ideal geometry | 9.712 | +0.646 deg (29.5 percent Ackermann, as designed) |

**Tire** ([tire](vehicle/tire.md))

| Quantity | Reference | Source | Model | Error |
|---|---|---|---|---|
| Mean peak Fy/Fz, nominal load | 0.878400 | PDY1 of TNO_car205_60R15.tir | 0.878400 | 5.5e-8 |
| Mean peak Fx/Fz, nominal load | 1.042200 | PDX1 | 1.042200 | 1.6e-7 |
| Cornering stiffness at nominal load, autodiff | -53306.9 N/rad | closed form from the coefficients | -53306.9 | 2.1e-10 |
| Camber thrust at 0.05 rad | -180.0 N | first-order theory | -181.8 N | 1.0 percent |
| Pneumatic trail | 28.19 mm | R0 QDZ1 | 28.15 mm | 0.14 percent |
| Friction ellipse, worst over combined slip | 1 | ellipse | 1.079 | up to +7.9 percent outside |
| Vertical tangent stiffness | 209651.5 N/m | coefficients | 209651.5 | 1.4e-12 |
| Lateral transient against first-order lag | exact | closed form | | 2e-15 |
| Heat ledger over 60 s | 141843.5 J | integral of heat in minus out | 141843.5 J | 7e-15 |
| Step convergence (4, 2, 1 ms), deflection state | | 0.25 ms run | 1.2e-4, 5.3e-5, 2.2e-5 m | first order |

**Drivetrain and brakes** ([drivetrain](vehicle/drivetrain.md))

| Quantity | Reference | Source | Model | Error |
|---|---|---|---|---|
| Clutch engagement, final wheel speed | 6.34049 rad/s | momentum conservation | 6.34018 | -0.005 percent |
| Clutch dissipation | 5696.4 J | 1/2 Jred we0^2 | 5749.7 J | +0.93 percent |
| Wheel torque against Te R eg ed, gears 1 to 6 | product | | | within 0.17 percent |
| LSD locking torque | 405.5987 N m | ramp angle formula | 405.5987 | 0 |
| Half-shaft damped frequency | 42.2979 rad/s | sqrt(k/J) form | 42.3020 | 0.010 percent |
| Driveline energy closure, 6 s launch | 0 | 590 kJ of work | 2392 J | 0.41 percent |
| Static disc torque, front | 3162.6 N m | 2 mu p A r | 3160.9 | -0.05 percent |
| ABS stop on the rig | 38.89 m (ideal mu 1.0) | peak friction | 39.61 m | +1.9 percent |

**Chassis and steady-state handling** ([chassis](vehicle/chassis.md), [handling](vehicle/handling.md))

| Quantity | Reference | Source | Model | Error |
|---|---|---|---|---|
| Front axle load | 7728.39 N | statics | 7728.58 N | +0.002 percent |
| Normal load on a 10 percent grade | 14393.02 N | W cos(theta) | 14393.02 N | -2e-5 percent |
| Low minus high side load on an 8 degree bank | 1325.7 N | statics | 1294.1 N | -2.4 percent |
| Roll gradient | 6.67 deg/g | spring, bar, tire and roll centre closed form, Gillespie ch. 7 | 6.61 | -0.8 percent |
| Front lateral load transfer share | 0.518 | closed form, Milliken ch. 18 | 0.524 | +0.006 |
| Yaw rate gain at 25 m/s | 8.610 | bicycle model, Gillespie ch. 6 | 8.217 | -4.6 percent |
| Skidpad peak | 0.896 g | tire bound at measured loads | 0.885 g | -1.3 percent |
| Understeer gradient | 0.273 deg/g | bicycle with autodiff stiffness | 0.605 deg/g | +0.332 deg/g (see the budget) |
| Energy closure, 6 s launch with shifts | 0 | power balance | -5.3 kJ | -0.68 percent of the throughput |

Understeer gradient budget (from `hndUndersteerBudget`, deg/g): measured slip-angle part 0.650, kinematic part -0.045, linear bicycle 0.273, plus
nonlinear Fy(alpha) at static loads 0.342, plus closed-form load transfer 0.364, plus measured loads, camber and friction scale 0.476. The
remaining 0.175 deg/g is not split further.

**Transient handling** ([transient](vehicle/transient.md))

| Quantity | Reference | Source | Model | Error |
|---|---|---|---|---|
| Step steer yaw gain, 100 km/h | 9.165 1/s | bicycle model closed form | 8.628 | -5.9 percent |
| Step steer rise time | 0.200 s | bicycle model | 0.185 s | -7.5 percent |
| Yaw rate gain, Bode, 0.1 to 3 Hz | bicycle transfer function | Gillespie ch. 6 | | -4.0 to +4.6 percent |
| Yaw rate phase, Bode, 3 Hz | bicycle | | | -16.4 deg (tire relaxation lag) |
| Double lane change, highest passable speed | no reference | ISO 3888-1 geometry from memory, two-point preview driver | 76.25 km/h | property of the car and the driver |
| Sine with dwell, ESC off, spin from | | NHTSA FMVSS 126 criteria | 3.0 times the reference amplitude | |

**Ride, performance and cycle** ([performance](vehicle/performance.md))

| Quantity | Reference | Source | Model | Error |
|---|---|---|---|---|
| Heave, pitch, front hop frequency | 1.053, 1.175, 11.96 Hz | stiffness matrix closed forms | 1.111, 1.216, 12.02 | +5.5, +3.5, +0.5 percent |
| Roll frequency | 1.373 Hz | closed form without camber thrust | 1.848 | +34.5 percent |
| Seat weighted rms, class B road, 80 km/h | 0.333 m/s^2 | half-car on the road PSD | 0.324 | -2.7 percent |
| 0 to 100 km/h | 7.906 s | independent longitudinal reference | 7.619 s | -3.6 percent |
| 0 to 200 km/h | 27.58 s | same | 28.83 s | +4.5 percent |
| 400 m | 15.698 s | same | 15.579 s | -0.8 percent |
| Top speed | 238.61 km/h | power balance, root find | 238.89 | +0.12 percent |
| ABS stop from 100 km/h | 41.01 m | tire-limited closed form | 43.65 m | +6.4 percent |
| Drive cycle, engine shaft energy | 11.63 MJ | road-load integral | 12.37 MJ | +6.3 percent |
| Drive cycle, battery energy | 10.40 MJ | road-load integral | 10.93 MJ | +5.1 percent |

The ISO 2631 weighting Wk reproduces the one-third octave factors I recalled to 0.1 percent at 1 Hz, 5 Hz, 8 Hz, 12.5 Hz, 20 Hz and 50 Hz, but the
standard's text and table were not available while this was written. Treat absolute comfort values as indicative.

### Convergence, determinism, energy closure

| Check | Result |
|---|---|
| Stop from 100 km/h with ABS, dt 2, 1, 0.5, 0.25 ms | 43.64, 43.65, 43.69, 43.71 m |
| Constant pedal stop, dt 2, 1, 0.5, 0.25 ms | 56.34, 56.24, 56.20, 56.20 m |
| 0 to 100 km/h, dt 2, 1, 0.5 ms | 7.638, 7.619, 7.614 s |
| Heave frequency, dt 2, 1, 0.5 ms | 1.1117, 1.1107, 1.1102 Hz |
| Determinism | two runs are bit-identical (state compared value by value) |
| Energy closure, launch with shifts | -0.68 percent of throughput |
| Energy closure, ABS stop | +0.80 percent |
| Energy closure, circle at 15.7 m/s | -0.16 percent |
| Energy closure, rough road | 0.005 percent |

The energy ledger is the mechanical energy of the whole vehicle (kinetic energy from the multibody mass matrix, gravity, springs, anti-roll bars,
stops, tire vertical and carcass energy, wheel spin, driveline and steering) against the integral of drive power in minus the tire,
damper, brake, aerodynamic, clutch, gear, differential and half-shaft losses. Steering losses are not in it. The tire carcass stretch energy
is exact only in the linear range, which limits the closure in saturated cornering.

### Sensitivity

Central differences on the full model, normalised sensitivity d ln(metric) / d ln(parameter), perturbation 2 percent (from `test_prf_sensitivity` and
`test_rid_sensitivity`):

| Parameter | 0 to 100 km/h | ABS stop 100 km/h | Top speed | Heave frequency | Comfort rms |
|---|---|---|---|---|---|
| Sprung mass | +0.457 | +0.094 | -0.131 | -0.615 | -0.832 |
| Front spring rate | +0.009 | -0.053 | 0 | +0.197 | +0.090 |
| Damper coefficients | -0.002 | -0.009 | 0 | +0.011 | +0.427 |
| Tire friction | -0.556 | -0.800 | 0 | 0 | 0 |
| Tire pressure | +0.043 | +0.043 | +0.030 | +0.019 | +0.067 |
| Drag area | +0.026 | -0.011 | -0.301 | 0 | +0.001 |
| Rolling resistance | +0.017 | -0.001 | -0.074 | 0 | -0.001 |

The forward-mode dual number gives d(top speed)/d(CdA) = -28.2039 m/s per m^2 on the power balance, which matches the central difference of the same
solve to 2e-5 percent. The 0 to 100 km/h time has a step at lower friction or higher mass: at friction 0.96 the rear wheels spin after the clutch
re-engages in second, the automatic shift reads axle speed for engine speed and shifts early, and the time rises from 7.75 s to 9.0 s. The cause is in
[performance](vehicle/performance.md). The sensitivities use the 2 percent steps that stay on one side of it.

### Faults found and fixed during validation

Three faults in the first assembly were found by checking results against references, and are fixed in this branch.

- The tire adapter fed the lateral speed with the wrong sign. The tire module's stated convention and its negative cornering stiffness disagree, which showed
  as roll growing without bound at standstill.
- The inclination angle passed to the tire had the wrong sign. Camber thrust acted backwards in every run until the sign of `gamma` was checked against
  the static camber in the telemetry (left front +0.0105 rad for a top-inboard wheel).
- The brake torque was applied after the implicit wheel solve, so stopping distance changed with the step size (51.8 m at 2 ms and 55.4 m at 0.5 ms for the same
  pedal). The brake is now inside the implicit step and the stop converges to 0.2 percent.

An ABS integral gain that scaled with 1/dt was found and fixed the same way.

## Limits of the high-fidelity model

This is a prototyping model. It is not validated against a real vehicle and is not safety qualified. Every parameter set is an assumption for a mid-size
saloon, and the tire coefficient file is the only published data in it. Specific limits:

- Rollover, wheel lift beyond the suspension stops, body contact with the ground and reversing are outside the model. The travel has a hard limit and a
  non-finite step freezes the car and clears `valid` in the diagnostic. The tire assumes forward rolling, so a car that spins past about 70 degrees of heading
  gives non-physical forces.
- The tire is not validated against measurement. The thermal parameters, the friction bell and the rolling resistance speed terms are assumptions. `Mx` was written
  without the manual open and is checked for sign only. The pressure coefficients of the file make cornering stiffness fall with pressure.
- The linkage has no link or upright mass and no bushing compliance. Roll centre migration is large (about -1.9 m per m) because the arms are close to parallel.
  The Ackermann geometry is whatever the hardpoints give.
- The unsprung masses are points. Carrier inertia, steering-induced hub motion and the reaction of the wheel spin inertia on the body are neglected.
- Handling is compared with a linear bicycle model. The understeer gradient is 2.2 times the bicycle value and 0.175 deg/g of the 0.605 deg/g is not explained.
  Left turns only were run in the circle and g-g tests, and the left tires are the mirror image of the right ones.
- The roll mode is 34 percent above the closed form that omits camber thrust. A variant that fits the inertia about the CG gives 1.70 Hz and was found after seeing
  the result, so it is a diagnosis and not validation.
- The ISO 3888-1 geometry was written from memory because the dimension table was not found. The highest passable speed depends on the driver model as much as on
  the car. ISO 3888-2 was not built.
- The ISO 2631 weighting parameters are from memory and the overall gain is a normalisation. Comfort values are indicative.
- The drive cycle is a simplified cycle with the WLTC class 3 phase durations and peak speeds. It is not the WLTC. Fuel comes from a constant efficiency engine map
  and is indicative. The electric car has no field weakening and stops at about 132 km/h.
- The automatic shift reads axle speed for engine speed, so it shifts early when the driven wheels spin. There is no wheelspin guard.
- The energy ledger excludes steering losses and treats the tire carcass stretch energy as exact only in the linear range.
- ABS, traction control and stability control gains are assumptions. ABS stops 6 to 19 percent beyond the tire-limited closed form on the vehicle.
- The terrain of the standalone model is a bilinear grid. The high-fidelity road is a plane with a longitudinal profile, sampled under the wheel centre.
- The ISO 8608 road uses one random seed per class and a record of 40 s.
- The tire file has no explicit licence line beyond a TNO copyright notice. Confirm the redistribution terms with TNO before the repository goes public.

## Compiler findings

New observations while building this branch, in addition to [compiler-notes.md](compiler-notes.md):

- The standard library `Dual` holds `f32`. A Jacobian built from it carries 1e-7 relative error and is too coarse to feed an eigenvalue solve, so
  `vehicle.numeric` has an `f64` dual (`NmDual`). Operators do not resolve for a user struct, so the dual is used through functions.
- `else if` is a parse error. The keyword is `elif`.
- `expect` is reserved, which breaks a variable of that name in a test.
- `flow run` writes its build output under the Flow checkout (`build/run.*`), about 1 MB per run. Hundreds of runs add up, so the cleanup is manual.
- A library module compiled alone fails at link because it has no `main`. A test or example always drives it.
- `tools/check_names.sh` lists duplicate function and struct names across the vehicle, physics, engine and Herbie trees. It flags two older
  private duplicates (`driveWeight` and `withBrake` in `enginecar`, `vehicle` and `presets`) that still compile.

## Reproduce

    tools/run_vehicle_tests.sh                 # all tests (about 60), a few minutes
    tools/run_vehicle_tests.sh hnd             # name filter
    tools/run_metrics.sh                       # every CSV and figure
    flow run examples/vehicle/metrics_lap.flow # one lap with 99-column telemetry
    tools/check_names.sh                       # one C namespace: duplicate names

## Standalone model

The text below describes the original model, unchanged apart from heading levels. Its limits are listed under
[Limits of the standalone model](#limits-of-the-standalone-model), and the high-fidelity model removes several of them (the strut-only suspension, the missing
tire relaxation, the equal-split differential, the missing limited slip and stability control).

### Layout of the standalone model

| Path | Contents |
|---|---|
| `libraries/vehicle-sim/src/vehicle/` | The model. One module per subsystem. |
| `examples/vehicle/` | `lap.flow`, `corner.flow`, `brake.flow` (rendered with `render3d`), `drive.flow` (keyboard) and `drive_replay.flow` (recorded keys). |
| `tests/vehicle/` | The tests of the standalone model (fifteen) and of the high-fidelity model. Each is a program whose `main` returns 0 on success. |
| `libraries/vehicle-sim/third_party/herbie/` | A pinned copy of Herbie's `src/` with its MIT licence. `VERSION.md` names the upstream commit (318a75c). |
| `tools/run_vehicle_tests.sh` | Runs everything in `tests/vehicle/`. |
| `tools/run_metrics.sh`, `tools/plot_report.py`, `tools/check_names.sh` | Metrics CSVs and figures, and the duplicate-name check. |
| `docs/compiler-notes.md` | Compiler problems found along the way. |
| `libraries/vehicle-sim/src/vehicle/drive*.flow` | The drivable example: `driveinput` (key mask, smoothing), `drivesession` (model, lap timer, assists), `drivescript` (recorded keys), `driveview` (window, camera, overlay). |
| `tools/drive_script_gen.flow` | Generates the key table in `drivescript.flow`. |

`flow.toml` maps `herbie = "libraries/vehicle-sim/third_party/herbie/src"` and `vehicle = "libraries/vehicle-sim/src/vehicle"` under
`[paths]`, so a module is imported with `import herbie.vehicle { quarterCarStep }` or
`import vehicle.tire { tireForces }`. Import paths resolve through the nearest `flow.toml`.
A `[paths]` root can point outside the repository with a relative path such as `../herbie/src`. An absolute path does not resolve. The repository carries a vendored copy so a plain clone builds with no sibling checkout. The copy is unmodified.

### Model

#### Frames and state

World frame: right-handed, +Y up. Body frame: +X forward, +Y up, +Z right. Corners are numbered
0 front left, 1 front right, 2 rear left, 3 rear right. `VehicleState` holds the chassis
position, quaternion, velocity and angular velocity, the last acceleration, the steer angle, one
`CornerState` per wheel (hub height and speed, spin speed and angle), the drive unit state and
four brake disc temperatures.

Every subsystem is a pure function of state, parameters, inputs and `dt`. `vehicleStep`
composes them and returns the next state with a `StepDiag` of per-wheel forces and power terms.

#### Step order

1. Steer actuator (rate limited), then Ackermann angles for the two front wheels.
2. Drive unit step (`vehicle.driveline`), giving the wheel torque and its damping.
3. Phase A per corner: attachment point, ground height and normal, suspension and tire forces,
   slip, stop force, brake limit.
4. Chassis forces and torques (gravity, suspension, tires, drag, downforce).
5. Chassis integration, semi-implicit Euler with an exact rotation update.
6. Wheel spin update, an implicit solve that uses the ground speed change of the step.
7. Hub update with `herbie.vehicle.quarterCarStep`, then brake disc heating.

#### Chassis

Mass `Ms` is the sprung mass. The hubs follow the chassis horizontally and move vertically on
their own, so the horizontal inertia is `Ms` plus the four hub masses and the vertical inertia
of the body is `Ms`. The inertia tensor is a full 3x3 matrix in the body frame (diagonal in the
presets). With world inertia `Iw = R I R^T`:

    v' = v + a dt,   a = (Fx / Mh, Fy / Ms, Fz / Mh)
    w' = w + Iw^-1 (tau - w x (Iw w)) dt
    x' = x + v' dt,  q' = exp(w' dt / 2) q

#### Suspension and hubs

Herbie's quarter-car kernel has no gravity, so it works in coordinates measured from static
equilibrium. `vehicle.suspension` keeps the static terms outside the kernel: the preload `ms g`
and the static tire load `N0 = (ms + mu) g`. For each corner the kernel integrates the hub
(unsprung mass) with the chassis attachment point prescribed and the sprung mass set very
large, so the attachment moves at constant velocity during the step. The kernel receives
the spring, damper, tire stiffness and tire damping, and the road height as its road input.
Contact is decided at the start of the step. Without contact the tire spring is removed and
gravity on the hub is restored.

Bump and rebound stops are not in the kernel. They are piecewise linear springs of rate
`stopRate` beyond `bumpTravel` and `reboundTravel`, added to the chassis force and applied to
the hub as a velocity change. Tire normal load:

    N = N0 - kt (z_hub - z_rest) - ct (v_hub - v_road),   N >= 0 while in contact

The ground normal is the normal of the bilinear terrain. The vertical load is applied along
the surface normal, so a parked car on a grade feels the downhill component.

#### Tire

`vehicle.tire` implements the Pacejka magic formula with combined slip:

    F = D sin(C atan(B s - E (B s - atan(B s)))),   D = mu(Fz) Fz
    mu(Fz) = mu0 (1 - k (Fz / Fz0 - 1))
    Fx = Fx0(kappa) cos(atan(Bxa tan(alpha)))
    Fy = Fy0(alpha) cos(atan(Byk kappa))

The resultant is limited to the friction circle `mu Fz`. Slip ratio is
`kappa = (w R - vx) / sqrt(vx^2 + v0^2)` and the slip angle is `atan(-vy / sqrt(vx^2 + v0^2))`, with a
low-speed constant `v0 = 0.8 m/s`. Rolling resistance acts on the chassis along the wheel
direction. The preset road tire has `B = 10.5, C = 1.45` laterally, a peak at 8.6 degrees and a
cornering stiffness of 15.2 per radian of load.

#### Wheel spin

    I dw/dt = T_drive - R Fx - T_brake

The tire force is linearised about the slip at the start of the step, including the change of
ground speed over the step, and the equation is solved implicitly (`vehicle.wheelspin`). Without
the ground speed term a stiff tire reads a one-step lag as slip. The brake then removes spin up
to its torque limit and never reverses it. ABS scales the brake torque down once the slip ratio
is below -0.12, active above 2 m/s.

#### Steering and brakes

Ackermann geometry from the axle-centre angle `d`: `R = L / tan d`, left wheel
`atan(L / (R - t/2))`, right wheel `atan(L / (R + t/2))`. Brakes are a pedal times a maximum
torque per axle (front 3000 N m, rear 1000 N m per disc) times a fade factor that falls
linearly from 350 C over a range of 300 C. Brake power heats a `herbie.thermal` lump per disc.

#### Aerodynamics

Drag `F = -1/2 rho CdA |v| v` at the centre of mass. Downforce `1/2 rho ClA v^2` along the
body down axis at the front and rear axle. The presets use zero downforce area.

#### Drive units

Both couple to the wheels through a viscous coupling `Tc = kc (w_shaft - ratio w_axle)`, limited
to a clutch capacity for the engine. The wheel torque is `Tc ratio eff`. The coupling enters the
wheel solve as a damping term.

Combustion: `herbie.engine.mappedEngineStep` with a torque map over rpm and throttle, a six-speed
gearbox with an automatic shift schedule (up at 6500 rpm, 0.25 s shift time), a centrifugal
clutch that engages between idle plus 200 and idle plus 1500 rpm, an idle governor and a rev
limiter. These three are not part of Herbie's engine.

Electric: a pack and a DC motor. A current command `i = throttle * min(Imax, i_power)` where
`i_power` solves `R i^2 + Ke w i = Pmax`. Voltage `V = Ke w + R i + g (i - i_meas)` with the gain
`g` limited to half of `L/dt` so the sampled current loop is stable. The motor is advanced by
`dcMotorStep`. Terminal power `P = V i + P_aux` gives the battery current from
`R0 I^2 - (OCV - Vp) I + P = 0`, and `batteryStep` advances the state of charge. Regeneration
commands a negative current. Battery heat `I^2 R0 + Vp^2 / Rp` drives a thermal lump.

A traction control scales the drive command down when the driven axle slip ratio exceeds 0.12.

#### Driver

`vehicle.autopilot` holds the speed with `herbie.control.pidStep` (positive output is throttle,
negative is brake, brake limited to 0.45) and steers by pure pursuit,
`d = atan(2 L sin(a) / Ld)` with look-ahead `Ld = 5 + 0.45 v`. The speed profile along a path is
`sqrt(a_lat / |k|)` capped at a maximum, then a forward and a backward pass for acceleration and
braking limits. The lap uses 4.5 m/s^2 lateral, 3.5 m/s^2 acceleration and 4.0 m/s^2 braking.

#### Terrain and track

`vehicle.terrain` is a regular grid with bilinear height and a road mask. `vehicle.track`
builds a closed spline through ten control points, resamples it at 2 m, gives it a hill
profile and blends the terrain from that profile to rolling noise away from the road.

### Herbie kernels called

| Herbie function | Called from | Used for |
|---|---|---|
| `herbie.vehicle.quarterCarStep` | `suspension.hubStep` | Hub dynamics at each of four corners. |
| `herbie.vehicle.bicycleStep` | `test_steer` | Reference model for the step steer. |
| `herbie.engine.mappedEngineStep`, `angularVelocityToRpm` | `driveline.engineStep` | Engine torque map, crank inertia, friction, fuel. |
| `herbie.maps.Table2D`, `table2DBilinearClamped` | inside `mappedEngineStep`, `test_accel` | Torque map lookup, reference acceleration. |
| `herbie.mechanics.gearOutputTorque` | `driveline.couple` | Gear ratio and efficiency, both directions. |
| `herbie.battery.batteryStep`, `batteryOpenCircuitVoltage` | `driveline.electricStep` | State of charge and polarisation. |
| `herbie.motors.dcMotorStep` | `driveline.electricStep` | Motor current and speed. |
| `herbie.thermal.thermalStep` | `vehicle.vehicleStep`, `driveline.electricStep` | Brake discs, battery temperature. |
| `herbie.control.pidStep` | `driver.speedController` | Speed control. |
| `herbie.powertrain.longitudinalStep` | `test_accel` | Reference for 0 to 100 km/h. |

Flow features in use: pipelines (`steer |> ackermannAngles(wb, p.frontTrack, _)`), `choose`
(`drivelineStep` picks the drive unit), a named fork (`d |> Losses { wheels = ..., driveline = ... }`
in the energy test), `Dual` automatic differentiation (tire slope in `test_tire`), and `if`
expressions.

### Validation

All numbers come from `tools/run_vehicle_tests.sh` on this commit. A test fails if its ratio
leaves the stated band.

| Test | Quantity | Reference | Measured | Band |
|---|---|---|---|---|
| tire | Peak Fy over mu Fz | 1 | 1.000 | 1 % |
| tire | Slope at the origin (Dual autodiff) | B C D Fz = 60900 N/rad | 60900.0 | 0.1 % |
| tire | Peak slip angle | 4.6 to 12.6 deg | 8.62 deg | range |
| static | Rest drift over 5 s | 0 | 0.000 m | 0.1 mm |
| static | Sag from free length, front and rear | m g / k = 0.14741, 0.12904 m | 0.14742, 0.12905 m | 0.5 % |
| static | Sum of tire loads | weight 14709.975 N | 14709.975 N | 0.2 % |
| static | Downhill acceleration on a 10 % grade, 2 s | 1.643 m/s | 1.684 m/s | 6 % |
| steer | Yaw rate, 20 m/s, 0.012 rad step | closed form 0.08987 rad/s | 3D 0.08829 (-1.8 %) | 10 % |
| steer | Herbie `bicycleStep` against closed form | 0.08987 | 0.08987 | 1 % |
| steer | Time to 90 % of the steady yaw rate | | 0.35 s | under 1.2 s |
| limits | Skidpad peak lateral g | mu g = 1.000 g | 0.977 g | 0.95 to 1.02 |
| limits | Braking distance from 100 km/h with ABS | closed form 36.69 m | 37.29 m (+1.6 %) | 0.99 to 1.10 |
| accel | 0 to 100 km/h, combustion | Herbie reference 8.16 s | 7.99 s (-2.1 %) | 10 % |
| accel | 0 to 100 km/h, electric | Herbie reference 8.62 s | 8.75 s (+1.6 %) | 10 % |
| accel | Determinism | two runs | bit-identical | exact |
| energy | Battery terminal energy minus kinetic and stored energy minus losses | 490 kJ out | residual 0.19 % | 2 % |
| energy | Chemical energy from SOC against terminal energy | | 509 kJ against 490 kJ (+4 %) | 0 to 6 % |
| driver | Circle R = 60 m, 16 m/s, mean radius | 60 m | 60.15 m | 3 % |
| driver | Lateral acceleration | v^2/R = 4.267 | 4.248 m/s^2 | 4 % |
| driver | Steer angle | L/R + K v^2/R = 0.04409 rad | 0.04499 rad (+2 %) | 12 % |
| terrain | 4 cm ridge at 15 m/s | hub rise 0.04 m | hub 0.038 m, body 0.014 m | band |
| terrain | 25 cm kerb | bump stop engages | 9.6 kN | any |
| terrain | Yaw rate at dt 4, 2, 1 ms | | 0.14724, 0.14705, 0.14706 | 2 % and 1 % |
| lap | Electric and combustion lap | | 45.2 s and 44.6 s, cross-track 1.5 m, no wheel lift | on road |

How the references were built:

- Steer: `K = (m / L)(b / Caf - a / Car)` with the axle cornering stiffness `2 B C D Fz` at the
  static wheel load, steady yaw rate `v d / (L + K v^2)`. The 3D car runs at 20 m/s under the
  Herbie PID.
- Skidpad: load sensitivity is set to zero so the closed form is `mu g`. Weight transfer and the
  split between the two axles keep the car just under that.
- Braking: `d = (m / 2k) ln(1 + k v0^2 / F0)` with `k = rho CdA / 2`, `F0 = (mu + Crr) m g` and the
  largest `Fx / N` of the tire curve.
- Acceleration: Herbie's `longitudinalStep` with the engine map (`table2DBilinearClamped`), the
  gear ratios, `gearOutputTorque`, rotating inertia as extra mass, the shift dead time, a clutch
  that holds 3000 rpm while it slips and a traction limit with load transfer.
- Energy: `E_batt = Delta(KE + rotor + inductor) + integral of the losses`. Losses are tire slip
  `Fx (w R - vx) - Fy vy`, rolling, brake, damper, coupling slip `Tc (w_shaft - ratio w_axle)`,
  gear loss, motor copper and viscous loss, drag and the auxiliary load. The scenario is 7 s of
  full throttle, 2.6 s of coasting and 2.4 s of regeneration. The suspension and tire spring
  energy is in `vehicleEnergy`. Battery internal heat lies on the battery side of the terminals.

### Engine-backed variant

`vehicle.enginecar` runs the same car on the rigid-body engine in `libraries/physics/src/physics`. The chassis is
one `Body`, the ground is a heightfield static body built from the same terrain grid, and each
wheel is a `physics.wheel` raycast wheel. The tire force (`vehicle.tire`), the wheel spin, the
drive unit, brakes and aerodynamics are the same modules as above.

Differences from the standalone integrator:

- The raycast wheel is massless and has no tire spring. The suspension rate is the series rate
  `1 / (1/k + 1/kt)`, and the chassis carries the sprung and hub mass together.
- The suspension stop is a clamp of the spring length at zero.
- The engine integrates the chassis with its own solver.

`tests/vehicle/test_engine_compare.flow` and `test_engine_lap.flow` give:

| Maneuver | Standalone | Engine | Ratio | Band |
|---|---|---|---|---|
| Ride height at rest | 0.49583 m | 0.49573 m | | 2 mm |
| Braking distance from 100 km/h | 39.00 m | 41.32 m | 1.059 | 8 % |
| Yaw rate 7 s after a step steer | 0.08791 rad/s | 0.08881 rad/s | 1.010 | 6 % |
| Position after 7 s of that maneuver (133 m travelled) | (132.79, -33.79) | (132.72, -33.90) | 0.13 m apart | 3 % |
| 0 to 100 km/h | 7.99 s | 8.37 s | 1.048 | 6 % |
| Lap of the track, combustion | 44.59 s | 44.81 s | 1.005 | 8 % |

The engine variant brakes 6 % longer and accelerates 5 % slower. During hard braking its
front left wheel carries 4.2 to 4.5 kN where the standalone car carries 5.2 to 6.0 kN, so the
front axle gives less braking force. The standalone car has hub mass and tire damping in the
load path and the engine variant has neither. The cause of the difference in load transfer is
not isolated further.

### Driving it

Run it in a window with:

    flow gfx examples/vehicle/drive.flow

The car is the electric or combustion preset from the lap example, on the same generated track,
driven by the same `vehicleStep`. Nothing in `libraries/vehicle-sim/src/vehicle` that the tests validate was copied. The
drive code sits on top of it.

| Key | Action |
|---|---|
| W or Up | Throttle |
| S or Down | Brake. There is no reverse gear. |
| A or Left | Steer left |
| D or Right | Steer right |
| R | Reset to the start line at rest with a full battery. The lap timer and counter restart and the best lap stays. |
| C | Camera: chase, hood, orbit |
| E | Switch between the electric and combustion drive. Wheel speed carries over, the combustion car picks a gear for it and the battery keeps its charge. |
| Tab | ABS and traction control on or off |
| Esc | Quit |

The screen shows the speed, gear and rpm (combustion) or power and state of charge (electric),
the four wheel loads, throttle and brake bars, the lap time, the lap number with the last and best
lap, the camera, the assist state and a one-line controls legend. When the car is upside down,
more than 125 m from the origin along either axis (the terrain grid reaches 135 m) or has a
non-finite position, a red banner says "PRESS R TO RESET". The car keeps simulating while the banner shows.

#### Controls

A key press sets a target and the controls follow it at a fixed rate, so a keyboard can drive.
Throttle rises at 4 per second and falls at 10. The brake rises at 6 and falls at 10. The steering
lever moves at 2.5 per second while a steer key is held, centres at 4 per second when released and
swings through zero at 5 per second when the opposite key is pressed. Brake wins over throttle.

The lever scales a steering limit that falls with speed, `delta_max = L 7 / (v^2 + 4)` with the
wheelbase `L`, bounded by 0.005 rad and the hardware lock of 0.5 rad. A full lever asks for at
most 7 m/s^2 of lateral acceleration (checked from 6 to 60 m/s in the test). The vehicle's own
steer actuator still limits the rate to 1.2 rad/s.

The model has no parking brake. With no throttle and a speed under 0.3 m/s the drive code applies a
brake of 0.3, which keeps the car still on the grade at the start line.

Tab sets the ABS slip threshold and the traction control threshold to a slip ratio of 9, which no
wheel reaches. The code in `vehicle.brakes` and `vehicle.vehicle` is the same in both states.

Gear shifting is automatic. Handbrake and manual shifting are not implemented.

#### Live mode against the lap example

- The step is 2 ms, the value of every test. The live loop reads `gfx_time_ms`, converts the time
  since the last frame to a number of steps, runs that many (at most 40) and carries the
  remainder. At 30 frames per second a frame runs 16 or 17 steps. The step never changes. A
  machine too slow to keep up runs the car slower than real time.
- The frame rate is capped at 30 with `gfx_wait_frame`.
- The scene is the lap example's: a 52 m terrain window, trees and the 480 by 360 window. Nothing was
  reduced. A headless run of 480 frames of the replay (simulation and rendering, with the frames
  written to disk) took 3.2 s on this machine, about 6.6 ms a frame. That is about five times
  under the 33 ms budget. A window adds presentation cost that this number does not include.
- The chase camera follows by 0.2 per frame, where the lap example uses 0.85 per 175 steps.
- A reset runs 1000 steps with a light brake to settle the car, as the lap example does at its
  start. It takes about 20 ms.
- The lap example's autopilot is not used. The lap counter counts a lap when the index of the
  nearest track node wraps past the start after the car was seen near the middle of the track.

#### Replay and checks

`examples/vehicle/drive_replay.flow` runs the same loop with the key mask taken from a table in
`libraries/vehicle-sim/src/vehicle/drivescript.flow` instead of the keyboard, at 16 or 17 steps a frame. The table was
produced by `tools/drive_script_gen.flow`, a closed-loop driver that holds and releases the same
keys a person would. Record it with:

    flow record examples/vehicle/drive_replay.flow --frames 480 --stride 2 --fps 15 --width 320 --gif docs/media/drive.gif

`flow record` can also feed key codes to the live program. This runs `drive.flow` itself, through
`gfx_key_down`, with W held from frame 10 to 119, A from 70 to 89, C at 90, Tab at 100, E at 110,
S from 120 to 159 and R at 175 (key codes 13, 123, 8, 48, 14, 1 and 15):

    flow record examples/vehicle/drive.flow --frames 200 --keys "10-119:13,70-89:123,90:8,100:48,110:14,120-159:1,175:15" --out DIR

Two tests cover the new code:

- `tests/vehicle/test_drive_input.flow` checks the key code table against the codes `stdlib/gfx.flow`
  and `stdlib/keys.flow` define, the mask to target mapping, the rate of every control, the steering
  limit against hand-computed values, the hold brake, the press edges and the lap counter
  (including rolling back over the line).
- `tests/vehicle/test_drive_replay.flow` runs the 480 frame replay and checks the car at chosen
  frames: still before the first key, over 12 m/s by 6.6 s, heading turned more than 0.4 rad, steering
  to both sides, full brake pedal and a stop to under a third of the speed, a reset onto the
  line with the timer at zero, the drive switch without a speed jump, the assists and the camera
  mode after each press, and a second run with an identical result. A run with no keys is the
  negative control: the same speed and heading checks fail for it. Reversing the sign of the
  left key makes both tests fail.

### Limits of the standalone model

This is a teaching and prototyping model. It is not validated against a real vehicle and is not
safety qualified, like Herbie. Specific limits:

- The suspension is a vertical strut at each corner. There is no kinematics, camber, roll
  centre height, anti-roll bar or compliance steer. Tire forces act at the ground contact.
- Hub horizontal motion is tied to the chassis and the chassis mass is anisotropic as described
  above.
- Tires have no relaxation length or transient slip. The low-speed constant lets a held car
  creep at about 4 mm/s on a 10 % grade.
- The terrain is a bilinear grid sampled under the wheel centre. There is no tire envelope over
  small bumps, and ray contact on the engine variant sees the engine's triangulation.
- The open differential is an equal torque split. There is no reverse gear, no limited slip and
  no stability control. ABS is a slip threshold.
- The DC motor has no field weakening. The current loop is an ideal sampled controller and the
  converter is lossless.
- The viscous coupling slip and the gear efficiency together took 55 kJ of the 558 kJ drawn in
  the first energy scenario. That loss is part of the model and is counted in the energy ledger.
- The renderer is a software rasteriser with flat shading, one light and no shadows. The lap
  clip runs at 3.5 times real time to stay under 3 MB.
- The window and keyboard path was exercised through the recorder's scripted key codes. It has
  not been tried with a physical keyboard in a window. Shift and Ctrl are reported as codes 56 and
  59, so manual shifting could be added.
- Not covered by a test: all-wheel drive (`frontShare` above 0), the electric car on the engine
  variant, and cornering on a banked road.

### Reproduce the standalone clips

Tests (each runs in a few seconds):

    tools/run_vehicle_tests.sh                # all tests
    tools/run_vehicle_tests.sh steer          # name filter
    flow run tests/vehicle/test_limits.flow   # one test, with its printed numbers

Clips (headless, no window opens):

    flow record examples/vehicle/lap.flow    --frames 132 --stride 1 --width 400 --gif docs/media/lap.gif
    flow record examples/vehicle/corner.flow --frames 100 --stride 1 --width 400 --gif docs/media/corner.gif
    flow record examples/vehicle/brake.flow  --frames 75  --stride 1 --width 400 --gif docs/media/brake.gif
    flow record examples/vehicle/drive_replay.flow --frames 480 --stride 2 --fps 15 --width 320 --gif docs/media/drive.gif

Frames can be written as PPM files by adding `--out DIR`.

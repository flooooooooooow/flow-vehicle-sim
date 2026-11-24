# Transient handling maneuvers

Four maneuvers run on `vehicle.hifi` and are compared with a two degree of freedom bicycle
model. Code is in `libraries/vehicle-sim/src/vehicle/metrics/transient.flow` (prefix `trn`) and
`libraries/vehicle-sim/src/vehicle/metrics/lanechange.flow` (prefix `dlc`). Tests are `tests/vehicle/test_trn_step.flow`,
`test_trn_swd.flow`, `test_trn_bode.flow` and `test_dlc.flow`. The program
`examples/vehicle/metrics_transient.flow` writes the data to `docs/media/data/`. All runs use
`dt = 0.001 s`, the combustion saloon with the double wishbone front axle, a flat dry road and
tires at 20 C.

## Reference model

State (beta, r), speed V, mass m, yaw inertia Iz, distances a, b to the axles, axle cornering
stiffness Cf and Cr (Gillespie, Fundamentals of Vehicle Dynamics, ch. 6; Milliken and Milliken,
Race Car Vehicle Dynamics, ch. 5; Pacejka, Tire and Vehicle Dynamics, ch. 1):

    beta' = -(Cf + Cr)/(m V) beta + ((b Cr - a Cf)/(m V^2) - 1) r + Cf/(m V) delta
    r'    = (b Cr - a Cf)/Iz beta - (a^2 Cf + b^2 Cr)/(Iz V) r + a Cf/Iz delta
    r/delta (steady) = V / (L + K V^2),   K = (m/L)(b/Cf - a/Cr)

`trnBike` reads the numbers from the vehicle parameters: m = sprung plus four unsprung masses,
Iz from the inertia tensor plus the unsprung masses, Cf and Cr as twice the MF 6.2 slope at zero
slip, camber zero, at the static wheel load of each axle and the cold pressure. For this car
Cf = 104.8 kN/rad, Cr = 96.9 kN/rad, Iz = 2391 kg m^2, K = 0.00386 rad per m/s^2 (understeer),
and at 100 km/h the bicycle has wn = 5.42 rad/s and zeta = 0.927. The model has no tire
relaxation, no roll, no load transfer and no compliance. It is driven by the measured mean front
road wheel angle, so the steering ratio and the linkage cancel out of the comparison.

## Step steer (ISO 7401)

`trnStepSteer`. 100 km/h, fifth gear. The speed controller of `vehicle.metrics.rig` runs through
the whole maneuver, so the throttle is trimmed to hold speed where ISO 7401 asks for a fixed
throttle. The speed falls by 0.17 m/s over the run. The steering wheel ramps in 0.15 s from zero
to the amplitude and holds. `trnFindAmplitude` scales a small step to the target and corrects once:
0.2807 rad at the steering wheel gives 3.996 m/s^2 steady lateral acceleration.

| Quantity | Reference (bicycle) | Model | Error |
|---|---|---|---|
| Yaw rate gain, 1/s | 9.165 | 8.628 | -5.86 % |
| Steady yaw rate, rad/s | 0.1546 | 0.1455 | -5.88 % |
| Yaw rate rise time 10 to 90 %, s | 0.200 | 0.185 | -7.5 % |
| Overshoot of yaw rate | 0.181 | 0.215 | +0.034 absolute |
| Peak time, s | 0.542 | 0.547 | +0.9 % |
| Settling time (5 %), s | 0.984 | 1.324 | +35 % |
| wn from overshoot and peak time, rad/s | 6.60 | 6.39 | -3.1 % |
| zeta from overshoot | 0.478 | 0.440 | -8.1 % |
| Lateral acceleration response time, s | 0.503 | 0.514 | +2.2 % |

The wn and zeta rows apply the second order overshoot formulas to both responses, so they are
like for like. The eigenvalues of the bicycle matrix (wn 5.42 rad/s, zeta 0.927) differ from them
because the yaw rate response has a zero (the front tire force term in the yaw equation) and
overshoots although the poles are well damped. Steady sideslip is -1.38 degrees and roll is 2.66
degrees at 4 m/s^2 (0.67 degrees per m/s^2). The 6 % gain gap and the longer settling are not
isolated further. Load transfer lowers axle stiffness through tire load sensitivity, and the
bicycle ignores it. The settling time is sensitive because the response crosses the 5 % band while
it decays slowly.

## Sine with dwell (NHTSA FMVSS 126)

`trnSineDwell`. 80 km/h, throttle released at the start of the steer. Steering
`A sin(2 pi 0.7 t)` for the first 3/4 period, a 0.5 s dwell at -A, then the last quarter of the
sine. Completion of steering is at 1.929 s. The reference amplitude is the steering wheel angle for
0.3 g steady lateral acceleration (0.2672 rad found from a step. The procedure uses a 13.5 degrees per second ramp). Factors of 1.5 to 4.5 times that amplitude, ESC off and on:

| Factor | Amplitude, rad | ESC off, ratio 1.0 s | ESC off, ratio 1.75 s | Displacement at 1.07 s, m | ESC on, ratio 1.0 s | ESC on, ratio 1.75 s |
|---|---|---|---|---|---|---|
| 1.5 | 0.401 | 0.0015 | 0.000003 | 1.05 | 0.0010 | 0.000003 |
| 2.5 | 0.668 | 0.0060 | 0.000005 | 1.74 | 0.0012 | 0.00002 |
| 3.0 | 0.802 | 0.772 | 0.847 | 2.05 | 0.0024 | 0.000004 |
| 3.5 | 0.935 | 0.866 | 0.955 | 2.33 | 0.0028 | 0.00007 |
| 4.0 | 1.069 | 0.960 | 0.999 | 2.54 | 0.219 | 0.0034 |
| 4.5 | 1.203 | 0.976 | 0.985 | 2.70 | 0.550 | 0.354 |

The criteria are a yaw rate ratio of at most 0.35 at 1.0 s and 0.20 at 1.75 s, and a lateral
displacement of at least 1.83 m. Without ESC the car stays stable up to 2.5 times and spins out from 3.0 times (yaw rate ratio 0.77
at 1.0 s, lateral acceleration 8.4 m/s^2). With ESC the car passes all three criteria up to
4.0 times (0.219 at 1.0 s is under 0.35). At 4.5 times both ratios fail (0.550 and 0.354). The ESC is the brake-based controller of `vehicle.brakesys`, a rule based
design from the neutral steer reference yaw rate, and its parameters are assumptions. These numbers
describe the model and are not a prediction for a real car.

## Frequency response (Bode)

`trnBode`. 80 km/h, road wheel amplitude 0.012 rad, 2 s of settling, then whole periods over at
least 6 s (one period at 0.1 Hz). Gain and phase come from lock-in against the measured mean front
road wheel angle. Yaw rate over road wheel angle against the bicycle:

| f, Hz | Gain error | Phase error, degrees |
|---|---|---|
| 0.1 | -3.7 % | +0.03 |
| 0.2 | -4.0 % | -0.12 |
| 0.4 | -3.3 % | -0.21 |
| 0.7 | -1.3 % | -0.77 |
| 1.0 | +1.1 % | -2.08 |
| 1.5 | +4.0 % | -5.45 |
| 2.0 | +4.6 % | -9.40 |
| 3.0 | +2.1 % | -16.37 |

The growing phase lag is what tire relaxation adds. With a relaxation length of about 0.3 m
at 22 m/s a first order lag gives 0.26 rad at 3 Hz, and the measured extra lag is 0.29 rad (16.4 degrees).
This is an order of magnitude check, as the relaxation length of the tire at that load was not
read out. Lateral acceleration and roll rate over steering are in `bode.csv`. The bicycle has no
roll, so only lateral acceleration is compared, and at 3 Hz its gain differs from the model by more
than the yaw rate does (the roll rate gain at 1 Hz is 7.1 rad/s per rad).

## Double lane change (ISO 3888-1)

`dlcRun`, `dlcMaxSpeed`. The geometry is written from memory of the standard and was not checked
against the standard text in this work (the search did not return the dimension table). Section
lengths 15, 30, 25, 25 and 15 m, lane widths 1.1 B + 0.25, 1.2 B + 0.25 and 1.3 B + 0.25 (the
standard also allows 3 m for the last lane), a lane centre offset of 3.5 m, B = 1.8 m. The footprint
is 1.8 m wide, with 2.1 m ahead of and 2.4 m behind the centre of mass (assumptions). A corner
outside the lane edge while its x lies in section 1, 3 or 5 is a hit. Lane edges are continuous
lines, stricter than discrete cones.

The driver is a two point model (Salvucci and Gray, Perception 33, 2004, with the neuromuscular lag
of MacAdam, IEEE Trans. SMC 11, 1981): curvature feedforward from the path ahead (0.25 s), heading
error with gain 0.9 and a Stanley form lateral term with gain 0.15 (Hoffmann et al., ACC 2007),
a first order lag of 0.12 s and a steering wheel rate limit of 10 rad/s. The reference path moves
between lanes only while the rear corner is clear of the old section and the front corner is not yet
in the new one. The driver parameters were chosen once from a sweep of eight combinations on
60 to 80 km/h runs, and the sweep was repeated after the inclination sign fix: the same set still gave the lowest lateral errors. They are a property of the driver. The first versions (pure pursuit with
preview times of 0.35 to 0.8 s) were unstable or cut the lane and are not reported.

| Speed, km/h | Result | Worst excursion, m | Max lateral error, m | Max ay, m/s^2 |
|---|---|---|---|---|
| 50 | pass | -0.195 | 0.27 | 5.2 |
| 60 | pass | -0.183 | 0.48 | 5.8 |
| 70 | pass | -0.119 | 0.74 | 6.7 |
| 80 | fail | +0.048 | 1.04 | 7.6 |
| 90 | fail | +2.09 | 1.58 | 8.9 |
| 100 | fail | +1.38 | 1.76 | 9.3 |

The maximum passable speed found by bisection to 2 km/h is 76.25 km/h. This is a property of the
driver and the car together. The minimum lateral acceleration needed to shift 3 m in the 25 m
between the corner clearances is about 11 m/s^2 at 80 km/h, which is why the margin vanishes there.
A better driver could pass at a higher speed, and the car would need a lateral acceleration close to
its limit. The trajectory at 76.25 km/h is in `dlc_traj.csv`.

## Limits

- The tire model assumes forward rolling. A car that spins past about 70 degrees of heading gives
  non-physical forces (a single step of 5e4 m/s^2 appeared before the DLC run was stopped at 1.2 rad
  of heading). Runs stop there and count as a fail.
- All results use one parameter set, with no sensitivity study. Values depend on the assumed tire
  thermal state, load sensitivity, ESC thresholds and the inertia assumptions of
  `vehicle.inertia`.
- The step steer, sine with dwell and DLC use the speed controller during the maneuver (sine with
  dwell releases it at the start of the steer). ISO 7401 and ISO 3888-1 allow a throttle release.
- The sine with dwell reference amplitude comes from a step. The procedure specifies a slow ramp.
- Accurate here means: yaw gain, rise time and overshoot within 5 % and 0.02 of the bicycle in the
  linear range, and lock-in phase within the lag expected from tire relaxation. Nothing is compared
  with measurements of a real vehicle.

## Revision note

An earlier version of these numbers was produced before the fix of the inclination angle sign in
`vehicle.hifi`. Old values: step steer amplitude 0.2713 rad, yaw gain 8.913 (-2.75 %), maximum lane
change speed 77.5 km/h, sine with dwell spin-out from 3.5 times. All tolerance bands in the tests are
unchanged.

A second revision followed the change that put the brake torque inside the implicit wheel step
(braking force had depended on the step size). Only the ESC-on sine with dwell rows moved: at 4.0
times the 1.0 s ratio went from 0.208 to 0.219, and at 4.5 times from 0.431 and 0.041 to 0.550 and
0.354. Step steer, Bode and the lane change data did not change.

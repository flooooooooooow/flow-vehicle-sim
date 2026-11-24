# Ride, performance and cycle metrics

Modules: `libraries/vehicle-sim/src/vehicle/metrics/ride.flow` (prefix `rid`), `performance.flow` (`prf`), `cycle.flow` (`cyc`).
Tests: `tests/vehicle/test_rid_*.flow`, `test_prf_*.flow`, `test_cyc_*.flow`. CSV writer:
`examples/vehicle/metrics_performance.flow` (run from the repository root, about 30 s). All numbers below come from
the tree after the inclination sign fix in `vehicle.hifi` (commit 31fe325), with the vehicle step at 1 ms unless a
row says otherwise. Every vehicle parameter is an assumption for a mid-size saloon (see the model documents).

## What "accurate" means here

Each metric is compared with a reference built outside the vehicle step: a closed form, a longitudinal model, a
frequency-domain calculation or the nonlinear model itself run a different way. Agreement shows the full model is
consistent with a simpler physical description built from the same parameters. It does not show agreement with a real
car, because no measured data of a real car is used. Where a reference reuses a coefficient of the model (the rolling
resistance coefficient, the tire peak friction) the table says so.

## Ride

### Linearised model

State x = (heave y, roll, pitch, four wheel travels, and their rates). One call of `hvStep` at rest with zero inputs is
the map x1 = F(x0). The Jacobian A = dF/dx comes from central differences (position and angle step 1e-5, rates 1e-4).
The eigenvalues mu of A give lambda = ln(mu)/dt (complex logarithm), the natural frequency |lambda|/2pi and the damping
ratio -Re(lambda)/|lambda|. Eigenvalues come from `nmEigen` (Hessenberg reduction and shifted QR, Press et al., Numerical
Recipes in C, 11.5 and 11.6). The tire stretch states, the steering state and the driveline are frozen at their rest
values.

Closed form (Gillespie, Fundamentals of Vehicle Dynamics, ch. 7 and 8; Milliken and Milliken, Race Car Vehicle Dynamics,
ch. 16):

    wheel rate          k_w = k_s mr^2   (mr = -dL/dq from kinJacobian)
    ride rate           k_r = k_w k_t / (k_w + k_t)
    heave and pitch     eigenvalues of M^-1 K, M = diag(m_s, I_zz),
                        K = [[2 kf + 2 kr, 2 kf a - 2 kr b], [., 2 kf a^2 + 2 kr b^2]],  k = k_r
    roll                K_phi = sum over axles of 2 k_r,roll (t/2)^2 - m_s g h,  I = I_xx + m_s h^2
                        (k_r,roll uses k_w plus the bar wheel rate, h = CG height above the roll axis)
    wheel hop           sqrt((k_t + k_w) / m_u)
    damping ratio       modal C / (2 sqrt(K M)) with c_w = mean(c_low,bump, c_low,rebound) mr^2 and the damper in
                        series with the tire for the body modes

| Mode | Reference | Source | Model (eigenvalue) | Error |
|---|---|---|---|---|
| Heave frequency | 1.053 Hz | closed form above | 1.111 Hz | +5.5 % |
| Pitch frequency | 1.175 Hz | closed form above | 1.216 Hz | +3.5 % |
| Roll frequency | 1.373 Hz | closed form above | 1.848 Hz | +34.5 % |
| Front wheel hop | 11.96 Hz | sqrt((k_t+k_w)/m_u) | 12.02 Hz | +0.5 % |
| Rear wheel hop | 11.80 Hz | same | 11.86 Hz | +0.5 % |
| Heave damping ratio | 0.215 | closed form | 0.208 | -3 % |
| Pitch damping ratio | 0.241 | closed form | 0.244 | +1 % |
| Roll damping ratio | 0.223 | closed form | 0.251 | +13 % |
| Front hop damping ratio | 0.275 | closed form | 0.274 | -0.5 % |
| Roll frequency, nonlinear free decay | eigenvalue 1.848 Hz | nonlinear model | 2.081 Hz | +12.6 % |

The three body modes sort as heave, pitch, roll in both the reference and the model, and that order fixes the pairing.
The four hop modes lie between 11.9 and 12.3 Hz in the model and are paired with the nearest reference.

The roll mode is where the closed form fails. The closed form has springs, bars and the tire vertical stiffness. The model
also has camber change with roll and the camber thrust and lateral tire force that follow from it. Before the camber sign
was corrected the eigenvalue was 1.707 Hz and the free decay 1.712 Hz (24 % above the closed form). With the sign corrected
the eigenvalue is 1.848 Hz and the nonlinear decay, which carries the tire stretch states that the eigenvalue freezes, is
2.081 Hz. A variant of the closed form with I_xx about the CG gives 1.70 Hz. It was chosen after the model result was known and is
printed as a diagnosis that does not count as validation. The test band for roll is 40 % against the closed form and 15 % between
eigenvalue and decay. These bands record the present gap and were not tuned to it.

Convergence (heave frequency): 1.1117, 1.1107, 1.1102 Hz at dt 2, 1, 0.5 ms. Front hop: 12.160, 12.022, 11.957 Hz.
Perturbation size: 1.1077 Hz at 1e-4 against 1.1107 Hz at 1e-5. At 1e-6 the central difference drops into the solver noise
(1.139 Hz) and is not used.

### Ride on a stochastic road

Profiles follow the ISO 8608 displacement PSD G_d(n) = G_d(n0) (n/n0)^-2, n0 = 0.1 cycle/m, class B 64e-6 m^3 and class C
256e-6 m^3 (ISO 8608:2016), built as a sum of cosines with fixed random phases (`vehicle.metrics.roadprofile`). The class B
profile variance is 21.172 mm^2 against 21.173 mm^2 from the PSD integral. The car drives 45 s at 80 km/h; the first 5 s are
dropped. The seat point is 0.30 m ahead of the CG, 0.30 m above it and 0.35 m to the right. Weighted rms uses ISO 2631-1 Wk
(`vehicle.metrics.comfort`). The Wk shape parameters were written from the standard's annex form from memory and were not
checked against the standard text. The 1/3 octave values the filter produces agree with the tabulated factors as I recall
them to within 0.1 percent. Treat absolute comfort numbers as indicative and ratios between runs as reliable. Comfort categories
use the lower bounds of the ISO 2631-1 bands (0.315, 0.63, 1.0, 1.6, 2.5 m/s^2).

| Case (class B, 80 km/h) | Weighted rms seat | DLC | Min load ratio | Travel rms | Bump stop hits |
|---|---|---|---|---|---|
| Correlated tracks | 0.324 m/s^2 | 0.121 | 0.470 | 7.1 mm | 0 |
| Independent tracks | 0.284 m/s^2 | 0.116 | | | |
| Class C, correlated | 0.589 m/s^2 | 0.257 | 0.000 (wheel lift) | | |

DLC is the standard deviation of the tire normal load over its mean, averaged over four wheels. Class C over class B is
1.82 for the seat rms where a linear system gives 2.0; the shortfall comes from the damper knee, the bump stops and wheel lift.

Reference: a half-car (bounce, pitch, two axles, linear damper at the low-speed slope, tire damping 500 N s/m per wheel) on the
correlated road with the rear wheel seeing the profile delayed by L/v, integrated with Wk and the road PSD G_z(f) = G_d(n0)
n0^2 v / f^2 over the road band. The weighted rms at the CG is 0.320 m/s^2 against 0.314 in the full model (-1.9 %), at the seat 0.333
against 0.324 (-2.7 %). A quarter-car on the same PSD gives 0.589 (front) and 0.470 (rear) because it has no wheelbase filtering and no pitch
coupling, so it is not a valid reference for a two-axle car. The first version of the half-car reference used per-wheel
rates where per-axle values belong and was 2 times too low. It was found by testing it against the quarter-car in a symmetric
case, where the two must agree.

Damper scale (0.5, 1, 2 times the preset): seat rms 0.275, 0.324, 0.457 m/s^2 and DLC 0.143, 0.121, 0.110. The usual trade-off: a
stiffer damper raises body acceleration and lowers load variation.

MacPherson front (same springs and dampers as the double wishbone preset): heave 1.151 Hz against 1.111, roll 2.368 against 1.848, front
hop 11.84 against 11.86 Hz. Seat rms 0.509 against 0.324 and DLC 0.120 against 0.121. The strut has a larger motion ratio, so the same
damper coefficients act harder at the wheel and comfort is worse. The preset was not retuned for it.

## Performance

### Standing start and top speed

Reference (`prfReferenceLaunch`): engine map at full throttle through the gear ratios, efficiency 0.96 times 0.97, rotating
inertia as extra mass while the clutch is locked, a clutch that holds the engine at 3000 rpm while it slips, a 0.25 s shift dead
time, drag and rolling resistance, and the rear-drive traction limit F <= mu m g (a/L) / (1 - mu h / L) (Gillespie, ch. 2; Wong, Theory
of Ground Vehicles, ch. 3). mu is the peak of the MF 6.2 curve at 4.4 kN and 30 C. The rolling coefficient comes from the tire model
(rolling moment over effective radius and load), so it is not independent of the model. Top speed solves
eta T_net(rpm) w_e = 1/2 rho CdA v^3 + f_r(v) m g v over all gears below the redline.

| Quantity | Reference | Model | Error |
|---|---|---|---|
| 0 to 100 km/h, combustion | 7.906 s | 7.619 s | -3.6 % |
| 0 to 200 km/h | 27.58 s | 28.83 s | +4.5 % |
| 400 m time | 15.698 s | 15.579 s | -0.8 % |
| Speed at 400 m | 42.97 m/s | 42.89 m/s | -0.2 % |
| Top speed | 238.61 km/h | 238.89 km/h | +0.12 % |
| 0 to 100 km/h, electric | 7.904 s | 8.230 s | +4.1 % |
| 400 m, electric | 16.327 s | 16.385 s | +0.4 % |
| Speed at 400 m, electric | 36.05 m/s | 37.38 m/s | +3.7 % |

The peak rear slip ratio in the launch is 0.64 (clutch engagement). Neither the reference nor the model reaches 200 km/h in the electric car:
the DC motor has no field weakening, so the no-load speed V/Ke limits it to about 132 km/h. The first version of the electric reference lacked that
limit and predicted 26.6 s to 200 km/h, which the model never reaches. The limit was added to the reference because the motor model has it.

### Braking

Closed form (Gillespie ch. 3, Wong ch. 3): with beta the front share of brake force at full pedal (from caliper area, radius and the rear
pressure factor, 0.69), a and c the CG distances to the front and rear axle, h = 0.496 m:
front limit beta F <= mu_f (W c/L + F h/L), rear limit (1 - beta) F <= mu_r (W a/L - F h/L), F = m a, mu from the MF peak at the axle load,
three fixed-point iterations. Distance d = m/(2k) ln(1 + k v0^2 / F0), k = rho CdA / 2, F0 = m a + f_r m g. The ideal deceleration is
9.22 m/s^2.

| Speed | ABS distance | Closed form | Error | Mean decel |
|---|---|---|---|---|
| 50 km/h | 12.34 m | 10.34 m | +19.4 % | 7.50 m/s^2 |
| 80 km/h | 28.91 m | 26.35 m | +9.7 % | 8.07 m/s^2 |
| 100 km/h | 43.65 m | 41.01 m | +6.4 % | 8.35 m/s^2 |
| 130 km/h | 71.13 m | 68.79 m | +3.4 % | 8.69 m/s^2 |
| 160 km/h | 104.47 m | 103.23 m | +1.2 % | 9.00 m/s^2 |

The ABS loses most at low speed because the pressure lag (40 ms) and the first release take a fixed time. The simulation never beats the
tire-limited closed form. At 100 km/h the best constant pedal without ABS (0.50) stops in 45.51 m, ABS in 43.65 m, a full pedal without ABS
in 52.00 m (wheel slip magnitude 1.02, locked).

Fade, twelve stops from 100 km/h at a constant pedal of 0.4 without ABS and with no cooling time: distances 56.2, 50.4, 48.5, 47.9, 47.6,
47.5 m for stops 1 to 6 with the hottest disc at 314 C after stop 6, then 47.4, 48.0, 50.0, 53.2, 57.0, 60.9 m for stops 7 to 12 with 563 C at the end.
The first stop is long because cold pads have lower friction. Fade starts at 350 C and the twelfth stop is 28 % longer than the best stop (47.4 m).
With ABS the same twelve stops give 43.65, 43.26, 43.28, 43.29, 43.29, 43.29, 43.29, 43.29, 43.26, 43.15, 43.02, 42.82 m (535 C at the end): the brake keeps more
torque than the tire can use even when faded. A full pedal without ABS at later stops locks the front wheels, which puts the energy into the tire instead of the
disc, so the series uses a pedal below the lock-up pedal.

ABS here is the proportional plus integral slip controller of `vehicle.brakesys` (see docs/vehicle/drivetrain.md). Its gains were chosen from a short search on
the 100 km/h stop, so that distance is not an independent validation of the controller. A first version of the integral gain was applied per step instead of per second, which made
the ABS stop distance depend on dt (42.31 to 45.20 m from 2 to 0.25 ms). That is fixed in `brakesys.flow`.

### Regeneration

The electric car from 27.78 m/s for 5 s with the regeneration request at 1.0 and no friction brake: mean deceleration 1.91 m/s^2 against 0.29 m/s^2
coasting. The battery receives 269.4 kJ out of 340.5 kJ of kinetic energy lost (wheels and rotor inertia included), 79 %. The state of charge rises by 0.33 %.

## Drive cycle

The cycle is not the WLTC. The WLTC class 3 table is not available offline. The cycle keeps the phase names and the published durations
(Low 589 s, Medium 433 s, High 455 s, Extra High 323 s) and maximum speeds (56.5, 76.6, 97.4, 131.3 km/h) of class 3 (UNECE GTR 15) and joins them with
hand-written linear segments, 72 knots, largest acceleration 0.83 m/s^2, distance 26.86 km (the WLTC class 3 distance is about 23.3 km).
The speed controller follows the trace 0.3 s ahead. The full 1800 s runs at 2 ms.

| Quantity | Reference | Model | Gap |
|---|---|---|---|
| Distance (combustion) | 26 860.8 m | 26 862.7 m | +0.007 % |
| Speed tracking rms, max error (combustion) | | 0.115, 0.955 m/s | |
| Engine shaft energy, positive part | 11.63 MJ | 12.37 MJ | +6.3 % |
| Fuel use | | 10.28 L/100 km | indicative |
| Distance (electric) | 26 860.8 m | 26 864.3 m | +0.013 % |
| Speed tracking rms, max error (electric) | | 0.124, 0.842 m/s | |
| Battery energy, net of regeneration | 10.40 MJ | 10.93 MJ | +5.1 % |
| Consumption | | 113.0 Wh/km | |
| State of charge change | | -13.9 % | |

Reference: the road-load integral F = m_eff a + f_r(v) m g + 1/2 rho CdA v^2 over the trace at 0.1 s, with m_eff = m + 4 I_w / r^2. Combustion: positive wheel
energy over the gearbox and differential efficiency. Electric: motor shaft power with those efficiencies in both directions, copper loss R I^2 with I = T/Kt, and the
400 W auxiliary load. The combustion gap contains clutch slip, shift energy, engine inertia work and idle losses that the road-load integral omits. Fuel
comes from the Herbie brake torque map and a constant fuel efficiency, so it is not an emission map. Fuel density 745 kg/m^3.

## Whole-vehicle checks

Energy closure, residual of the ledger (vehicle.hifienergy) dE - integral(P_in - P_diss) relative to the throughput integral(|P_in| + P_diss):

| Scenario | Residual | Relative to throughput |
|---|---|---|
| Launch with shifts, 6 s | -5.3 kJ | -0.68 % |
| ABS stop from 100 km/h, 3.5 s | +4.9 kJ | +0.80 % |
| Circle at 15.7 m/s, 8 s | -0.16 kJ | -0.16 % |
| Rough road, 80 km/h, 12 s | 0.01 kJ | 0.005 % |

The ABS stop residual is the largest (it was -1.58 % before the brake torque went inside the implicit wheel step). The ledger leaves out the steering system losses, so it is a lower bound of the true error. The circle held a lateral
acceleration of 3.80 m/s^2 against 4.93 m/s^2 for the kinematic 50 m circle: the car understeers.

Step convergence. 0 to 100 km/h: 7.638, 7.619, 7.614 s at 2, 1, 0.5 ms (0.07 % between 1 and 0.5 ms). ABS stop from 100 km/h: 43.64, 43.65, 43.69, 43.71 m at 2, 1, 0.5, 0.25 ms
(0.13 % between 1 and 0.25 ms). Constant pedal 0.4 without ABS: 56.34, 56.24, 56.20, 56.20 m. Two earlier causes of dt dependence were fixed: the brake torque was applied after the implicit
wheel solve (stop 51.8, 54.4, 55.5, 55.9 m before the fix), and the ABS integral gain was applied per step (42.3 to 45.2 m).

Determinism: two runs of 3 s with steering and throttle agree to the bit in position, travel, wheel spin, orientation and engine speed.

## Sensitivity

Normalised sensitivity d ln(metric) / d ln(parameter) by central differences on the full model. The 0 to 100 km/h time has a cliff (7.75 s at friction 0.98, 9.00 s at 0.96), so the launch columns use plus and minus 2 %. Ride columns use plus and minus 5 %. See the next section for the cause.
The CG height cannot be
perturbed from outside, because the chassis frame origin is the CG and every hardpoint is measured from it.

| Parameter | 0-100 time | ABS stop 100 km/h | Top speed | Heave frequency | Comfort rms |
|---|---|---|---|---|---|
| Sprung mass | +0.457 | +0.094 | -0.131 | -0.615 | -0.832 |
| Front spring rate | +0.009 | -0.053 | 0 | +0.197 | +0.090 |
| Damper coefficients | -0.002 | -0.009 | 0 | +0.011 | +0.427 |
| Tire friction | -0.556 | -0.800 | 0 | +0.000 | 0.000 |
| Tire pressure | +0.043 | +0.043 | +0.030 | +0.019 | +0.067 |
| Drag area | +0.026 | -0.011 | -0.301 | 0 | +0.001 |
| Rolling resistance (LMY) | +0.017 | -0.001 | -0.074 | 0 | -0.001 |

Checks against closed forms. Stopping distance against friction is -0.80 where distance is proportional to 1/mu without drag would give -1. Heave frequency against mass is -0.62
where sqrt(K/m) gives -0.5, because the spring free length is fixed, so the heavier car sits lower on a stiffer tire. The comfort sensitivity to mass is negative: a heavier body accelerates less.

Dual numbers: top speed from the power balance as a Newton solve in `NmDual` arithmetic with the drag area as the dual variable gives dv/dCdA = -28.2039 m/s per m^2. A central
difference of the same solve gives -28.2039 (difference 2e-5 %). In normalised form this is -0.281 for the dual, -0.291 from full-model terminal speeds at plus and minus 2.5 % of drag area, and
-0.301 from the power-balance scan at plus and minus 2 %. The scan resolution is 0.02 m/s and the engine map has kinks, so the scan value moves by 0.03 with the step.

### The 0 to 100 km/h cliff

A trace of gear, clutch lock, engine rpm and speed in the two runs (2 ms, full throttle from rest):

| Event | Friction 0.98 | Friction 0.96 |
|---|---|---|
| Clutch locks in 1st | 0.92 s | 0.92 s |
| Upshift 1 to 2 (engine at 6500 rpm) | 2.79 s at 12.3 m/s | 2.68 s at 11.5 m/s |
| Clutch relocks in 2nd | 3.31 s | 3.19 s |
| Peak rear slip ratio | 0.74 at 3.34 s | 0.84 at 3.23 s |
| Upshift 2 to 3 | 5.85 s at 23.3 m/s | 3.72 s at 14.3 m/s |
| Clutch relocks in 3rd | 6.48 s at 24.5 m/s | 4.50 s at 16.4 m/s |
| 100 km/h | 7.75 s | 9.00 s |

At friction 0.96 the rear wheels break away after the clutch re-engages in 2nd gear. The automatic shift reads the axle speed to find the engine speed in the
current gear (see docs/vehicle/drivetrain.md), so wheelspin pushes that reading to the 6500 rpm trigger while the car moves at 14.3 m/s, where the kinematic engine speed is
about 3800 rpm. The car upshifts to 3rd at 14.3 m/s instead of 23.3 m/s, pays the 0.25 s shift time, and then climbs from 16 m/s in 3rd gear at 3100 rpm, where the
torque is low. The 1.25 s difference comes from the 2nd gear stretch it skips and the low-rpm 3rd gear acceleration. It is not a shift that happens to land near the 100 km/h
crossing. Mass shows the same step (8.39 s at 0.94 times the sprung mass, 7.52 s at 0.96). I traced only the friction case and assume the mass step has the same cause. The cliff is a property of the shift logic, which has
no wheelspin guard. The metric is a step function of friction near the baseline, and ±2 percent sits at its edge (0.98 gives 7.75 s).

## Limits

- The seat point is a rigid body point. There is no seat or tire envelope. The Wk gain and parameters are from memory (see Ride). Comfort and DLC depend on the single class B road and its seed; a second seed was not run.
- The eigenvalue map freezes the tire stretch states, so the roll mode is 12.6 % above the nonlinear decay. The pairing of modes uses the frequency order and has no eigenvector check.
- The roll closed form does not include camber thrust (34.5 % gap).
- The launch is traction limited and the automatic shift has no wheelspin guard, so the 0 to 100 km/h time is a step function of friction near the baseline (see the cliff section). Its sensitivities hold only to plus or minus 2 percent.
- The ABS stop is 1 to 19 percent longer than the tire-limited closed form.
- Fuel and Wh/km come from a cycle that is not the WLTC and from a brake torque map with constant efficiency. They are indicative.
- The energy ledger leaves out steering friction and column damping.
- The electric car has no field weakening, which limits its top speed to about 132 km/h.

## Reproduce

    tools/run_vehicle_tests.sh rid_        # ride tests, about 40 s
    tools/run_vehicle_tests.sh prf_        # performance tests, about 60 s
    tools/run_vehicle_tests.sh cyc_        # the two cycle tests, about 35 s
    flow run examples/vehicle/metrics_performance.flow   # CSVs in docs/media/data

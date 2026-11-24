# Handling analyses

This document covers the steady-state and static handling measures of the `vehicle.hifi` car. The code is in
`libraries/vehicle-sim/src/vehicle/metrics/handling.flow` (prefix `hnd`) and `libraries/vehicle-sim/src/vehicle/metrics/linear.flow` (prefix `lin`). The
tests are `tests/vehicle/test_hnd_*.flow`. `flow run examples/vehicle/metrics_handling.flow` writes the data
files to `docs/media/data/`.

## What accurate means here

A handling number from this model is accurate when it agrees with the closed-form value built from the same
parameters. The closed forms are linear theory. The simulation adds load transfer, load sensitivity of the
tire, camber change, roll steer and aligning moment, so a difference between the two is expected and is
reported with its likely causes. None of the model parameters was tuned to a reference. No comparison with a
measured vehicle was made, so the figures describe the model and make no claim about a real car.

## Equations and sources

Bicycle model (`linBicycle`). Mass M includes the four unsprung masses. Static axle loads are
Wf = M g b / L and Wr = M g a / L. Axle cornering stiffness is 2 C(Fz/2), where C is the derivative of the
MF 6.2 pure-slip lateral force at zero slip, found by forward-mode autodiff with `NmDual`
(`mfCorneringStiffnessAD`), at the friction scale of the tire at 20 C.

- Understeer gradient K = (Wf/Caf - Wr/Car) / g in rad per m/s^2. Gillespie, Fundamentals of Vehicle Dynamics, ch. 6.
- Yaw rate gain r/delta = v / (L + K v^2). Gillespie ch. 6.
- Sideslip gain beta/delta = (b - a M v^2 / (L Car)) / (L + K v^2), left positive (ISO 8855). Gillespie ch. 6.
- Characteristic speed sqrt(L/K) for K > 0, critical speed sqrt(-L/K) for K < 0. Gillespie ch. 6.
- Yaw rate over steer transfer function from the two state model (v_y, r), Milliken and Milliken, Race Car
  Vehicle Dynamics, ch. 5.

Roll and load transfer (`hndRollGradientClosed`, `hndTransferClosed`).

- Axle roll stiffness K_axle = (t^2/2) kt (kw + kb) / (kt + kw + kb). kw is the spring wheel rate k mr^2,
  kb the antiphase bar wheel rate and kt the tangent vertical tire stiffness at the static load. Milliken
  and Milliken ch. 18 and Gillespie ch. 7.
- Roll gradient phi/ay = ms h / (K_total - ms g h), h the height of the sprung CG above the roll axis.
  The roll axis is interpolated between the front and rear roll centre heights from `kinMetrics`.
- Lateral transfer per wheel of an axle: elastic K_axle phi / t, geometric ms (share) z_rc ay / t, and
  unsprung 2 mu z_w ay / t with the wheel centre height z_w = 0.296 m. Milliken ch. 18.

Static checks use rigid-body statics. On a grade theta the rear minus front load changes by 2 W h sin(theta) / L.
On a bank the low-side minus high-side load is 2 W h sin(bank) / t (Gillespie ch. 7).

Circular test (ISO 4138 constant radius). The car drives a circle of radius 50 m under a steering controller
(proportional, derivative and integral on the radial error, steering wheel rate limited to 0.6 rad/s) while
the speed target rises by 0.15 m/s^2. The understeer gradient is the least-squares slope of
(delta - L r / v) against ay = v r over 0.16 g to 0.40 g, with delta the mean of the two front road wheel
angles from the linkage solve. Using L r / v as the Ackermann term follows ISO 4138, which refers to the
radius driven. The roll gradient and the load transfer slopes use the same window.

Skidpad. The same ramp continues to the limit. The peak is the largest 0.2 s mean of v r over held points (see Skidpad peak). The reference is the sum over the four tires
of the peak |Fy| of the MF 6.2 pure-slip curve at the loads, inclination and friction scale recorded at that
instant, divided by the weight. It is an upper bound for the lateral acceleration, since it ignores
combined slip and the cosine of the steer angle.

g-g envelope. For three speeds and seven longitudinal targets the car holds the target with the speed
controller plus a pedal feedforward while the steering wheel ramps at 0.45 rad/s from 0.8 s. The reported
ay and ax are body-axis accelerations averaged over 0.2 s at the largest ay.

## Validation

All numbers come from the tests listed. The error column is model against reference. The tree includes the
fix of the inclination angle sign in `vehicle.hifi` (camber thrust acted backwards before it).

| Test | Quantity | Reference (source) | Model | Error |
|---|---|---|---|---|
| static | Front axle load, flat | M g (x_cg + b) / L = 7728.39 N | 7728.58 N | +0.002 % |
| static | Rear axle load, flat | 6736.41 N | 6736.15 N | -0.004 % |
| static | Total normal load, 10 % grade | W cos(theta) = 14393.02 N | 14393.02 N | -0.00002 % |
| static | Rear minus front, 10 % grade | -440.1 N (statics) | -452.6 N | 12.5 N |
| static | Total normal load, 8 degree bank | W cos(bank) = 14324.09 N | 14324.05 N | -0.0003 % |
| static | Low minus high side, 8 degree bank | 1325.7 N (t = 1.5 m) | 1294.1 N | -2.4 % |
| static | Aero load at 40 m/s | map: -25.5 N | -26.9 N | 1.4 N |
| circle | Understeer gradient, double wishbone | 0.273 deg/g (bicycle, autodiff) | 0.605 deg/g | +0.332 deg/g |
| circle | Roll gradient, double wishbone | 6.67 deg/g (closed form) | 6.61 deg/g | -0.8 % |
| circle | Front LLTD, double wishbone | 0.518 (closed form) | 0.524 | +0.006 |
| gains | Yaw gain at 15 m/s | 5.536 (bicycle) | 5.382 | -2.8 % |
| gains | Yaw gain at 25 m/s | 8.610 | 8.217 | -4.6 % |
| gains | Yaw gain at 35 m/s | 10.953 | 10.959 | +0.05 % |
| gains | Sideslip gain at 15, 25, 35 m/s | -0.070, -1.039, -2.272 | -0.088, -1.042, -2.383 | 0.018, 0.003, 0.111 |
| skidpad | Peak lateral acceleration | 0.896 g (tire bound at measured loads) | 0.885 g | -1.3 % |
| skidpad | Utilisation front, rear at the peak | 1 | 1.007, 0.963 | |
| circle | Roll gradient, MacPherson front | 4.04 deg/g (closed form) | 4.19 deg/g | +3.7 % |
| circle | Understeer gradient, MacPherson front | | 0.854 deg/g | |

The tolerance bands in the tests are wider than these errors: 0.6 deg/g on the understeer gradient (against
the bicycle value), 15 % on roll gradient, 0.04 on LLTD, 10 % on yaw gain, 5 % on the skidpad bound.
The static checks use 1 % and a 5 N band on the aero load.

At 25 m/s the g-g runs (`handling_gg_envelope.csv`, `test_hnd_gg`) give a lateral peak of 0.82 g with ax
near zero, 0.70 g with 0.50 g of braking and 0.73 g with 0.18 g of drive. The braking point has
(ax / 1 g)^2 + (ay / ay0)^2 = 0.997 against a band of 1.10.

### Skidpad peak

The skidpad ramp starts at 14 m/s and raises the speed by 0.08 m/s^2 so the steering controller can follow.
A row counts as a held point when the radial error is below 4.5 m and v r agrees with the path value
v^2 / (R + e) within 6 percent over the 0.2 s window ending at that row. The first version took the largest
0.2 s mean of v r without this gate and picked up the spin-in: the yaw rate rises faster than the path
curvature, and v r reached 1.06 g while v^2 / R was 0.88 g. The gate removes those rows. The radial error at
the peak is still about 3.5 m, because the car cannot hold the radius at the limit. The number is the lateral
acceleration of the car on a slowly opening spiral, close to but below that of a perfect circle.

### Behaviour at the limit

The front axle reaches its limit first. At the skidpad peak the mean front slip angle is 0.155 rad against
0.141 rad at the rear and the front utilisation is 1.007 against 0.963. The car understeers at the limit.
The characteristic speed from the circle fit is 49 m/s.

### Understeer budget

`hndUndersteerBudget` splits the gradient measured on the circle (0.605 deg/g, window 0.16 to 0.40 g). In steady
circling delta - L/R = (alpha_f - alpha_r) + kinematic steer (Gillespie ch. 6), so the slope of the mean slip
angle difference from the circle data gives the tire part and the rest is kinematic. The tire part is then
rebuilt axle by axle with the MF 6.2 tire, mirrored on the left wheels as in `vehicle.hifi`. For each row of the
window the axle slip angle is found that carries the lateral force M ay b / L (front) or M ay a / L (rear),
and the slope of the difference against ay is taken over the same window. Tire inflation pressure is the cold
value in the rebuild. Test `test_hnd_budget` checks the closure, the ordering of the steps and the residual.

| Step | Gradient (deg/g) | Increment |
|---|---|---|
| Measured gradient K_fit | 0.605 | |
| Measured slip angle part, slope of (alpha_f - alpha_r) | 0.650 | |
| Kinematic part (roll steer, toe change, mean front angle against bicycle angle) | -0.045 | |
| Rebuild 1: linear static stiffness (the bicycle value) | 0.273 | |
| Rebuild 2: nonlinear Fy(alpha) at the static wheel loads, camber zero | 0.342 | +0.069 |
| Rebuild 3: closed-form lateral load transfer with load sensitivity | 0.364 | +0.022 |
| Rebuild 4: measured wheel loads, inclination angles and friction scale | 0.476 | +0.111 |
| Remainder to the measured slip part | 0.175 | |

The 0.332 deg/g gap between the circle and the bicycle value is made of 0.069 from the nonlinearity of
Fy(alpha) at the static loads, 0.022 from load transfer with load sensitivity, 0.111 from the measured loads,
inclination angles and friction scale (this step holds the static design camber, the camber change with roll
and the load transfer that the model shows beyond the closed form), 0.175 that the MF rebuild does not
explain, and -0.045 of kinematic steer that acts the other way. The remainder is the largest single term and
was not split further. Candidates are the transient lag of the stretch states, pressure and heat change,
drive torque (combined slip) and the direction of the tire force. The rebuild covers 73 percent of the
measured slip part.

## Limits

- The bicycle values assume a constant axle load and no camber. They are a reference for the trend.
- The roll closed form uses the roll centre heights at the design pose and a constant CG height of 0.496 m
  above ground. Roll centre migration (about -1.9 m per m of travel for the preset linkage) is not in it.
- The yaw gain test holds speed with the speed controller. A small speed error shows up in the gain.
- The sideslip gain is small at low speed, so its relative error is large there. The test scales the error by
  |ref| + 0.25.
- The skidpad reference ignores combined slip and drive torque, so the model sits slightly below it by design.
  The peak is taken at a radial error of about 3.5 m (see Skidpad peak).
- The g-g runs are short transient ramps (about 2 s) and not steady states. The ax target is not always
  reached: with 0.4 g requested the car delivers 0.18 g at the limit of lateral grip at 25 m/s, and with
  0.8 g of braking requested it delivers about 0.50 g (the same after the brake torque fix of the wheel solve: the missing braking is grip spent on cornering, sqrt(0.50^2 + 0.70^2) = 0.86 g of combined demand), since the tires are also carrying the cornering load.
- The preset car has a tire friction scale of 0.936 at 20 C (see `docs/vehicle/tire.md`). Peak lateral
  accelerations rise as the tires warm.
- The steady-state circle uses a left turn only. The MF 6.2 tire is mirrored on the left side of the car,
  so left and right turns agree by construction up to the ply-steer cancellation.

## Reproduce

    tools/run_vehicle_tests.sh hnd
    flow run examples/vehicle/metrics_handling.flow

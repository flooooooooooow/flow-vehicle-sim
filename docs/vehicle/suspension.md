# Suspension kinematics and spring unit

Modules: `libraries/vehicle-sim/src/vehicle/kinematics.flow` (prefix `kin`), `libraries/vehicle-sim/src/vehicle/suspunit.flow` (prefix `sus`),
`libraries/vehicle-sim/src/vehicle/kinpresets.flow` (prefix `kp`). Tests: `tests/vehicle/test_kin_core.flow`,
`test_kin_planar.flow`, `test_kin_steer.flow`, `test_sus_unit.flow`.

## What the model is

Each corner is a rigid upright joined to the chassis by links. The model solves the position of the
upright for a given wheel travel and rack displacement. It reports the quantities a suspension
designer reads from a kinematic analysis, and it supplies the Jacobians a multibody chassis model
needs. It does not model link mass, bushing compliance in the links, or the dynamics of the upright.
Those belong to the vehicle model that calls it.

## Frames and sign conventions

Chassis frame: x forward, y up, z right, origin at the centre of mass projection. Hardpoints are
given for the left corner (z < 0) and mirrored by z -> -z for the right corner.

| Quantity | Positive when |
|---|---|
| travel q (m) | the wheel centre moves up relative to the chassis (bump) |
| rack (m) | the wheels steer left (positive yaw about +y) |
| camber (ISO 8855) | the top of the wheel leans outward |
| toe | toe-in |
| caster | the steering axis leans back at the top |
| kingpin inclination | the axis leans inboard at the top |
| scrub radius | the axis meets the ground inboard of the tyre centre |
| mechanical trail | the axis meets the ground ahead of the contact patch |
| `susForce` | the force pushes the wheel down relative to the body (opposes bump) |

The rack moves the tie rod inner point along z by `rackZ * rack` with `rackZ = +1` for a rack behind
the wheel centre and `-1` for one ahead. One rack value then steers both corners the same way.

## Equations

The upright pose is the wheel centre `wc` and a rotation `R` (identity at the design pose). A point
fixed in the upright at design offset `l` sits at `wc + R l`. Six residuals, all in metres, are
solved by Newton iteration. The update is `wc <- wc + dp` and `R <- exp(dtheta) R` with the
Rodrigues formula. The Jacobian is analytic. For a distance residual `|p - c| - L` with
`u = (p - c)/|p - c|` the row is `[u, (p - wc) x u]`.

Double wishbone residuals:

1. upper ball joint to the front upper pivot, 2. to the rear upper pivot,
3. lower ball joint to the front lower pivot, 4. to the rear lower pivot,
5. tie rod outer point to the rack end, 6. `wc.y - wc0.y - q`.

MacPherson: rows 1 and 2 are the lower ball joint to the two lower pivots, row 3 is the tie rod,
rows 4 and 5 are two components of `(S - P) x d` (the strut axis passes through the fixed top mount
S, with direction d fixed in the upright and P a point on the axis), row 6 is the travel.

The test topology 2 replaces the tie rod by the condition that the spindle keeps its design x
component. With all hardpoints in one plane it is an exact front-view four-bar.

Source for the method: link-length constraints solved as a rigid body are the standard kinematic
formulation (Milliken and Milliken, Race Car Vehicle Dynamics, ch. 17; Gillespie, Fundamentals of
Vehicle Dynamics, ch. 7 and 8).

Derived quantities:

- Derivative with respect to travel: `J d = e6` gives `dwc/dq` and the upright angular velocity
  `omega` in the chassis frame (`kinJacobian`).
- Contact patch velocity `v = dwc + omega x (CP - wc)`.
- Front-view instant centre: for rotation about x, `IC_z = CP_z + v_y/omega_x`,
  `IC_y = CP_y - v_z/omega_x`. The line from the contact patch through the instant centre meets the
  centreline at the roll centre. The height above the contact patch is `CP_z v_z / v_y`, which
  needs no `omega` and stays finite when the instant centre is at infinity (Milliken ch. 17).
- Side view: the same construction in the x-y plane. Anti-dive is `(v_x/v_y)(wheelbase/h)(brake share)`
  in percent and anti-squat is `-(v_x/v_y)(wheelbase/h)(drive share)`, both for outboard brakes and
  a driven wheel with the force at the contact patch (Gillespie ch. 8).
- Motion ratio of the spring unit `mr = -dL/dq`. The spring point on a lower arm is held in arm
  coordinates (along the pivot axis, along the in-plane perpendicular, along their cross product),
  so its velocity follows from the ball joint velocity in closed form.
- Bump steer `d(toe)/dq`, camber gain `d(camber)/dq` and steer ratio `d(psi)/d(rack)` by central
  differences of solved poses. Roll centre migration is `d(RC height)/dq`.
- Ackermann: for inner angle `d_i` the ideal outer angle satisfies `cot d_o - cot d_i = t / L`
  (Gillespie ch. 6; Milliken ch. 17).

Spring unit (`suspunit.flow`):

- Spring `F = k (L0 - L)` along the axis, damper bilinear in compression speed with separate
  bump and rebound slopes and a knee speed. The force on the wheel along -q is
  `(F_spring + F_damper) mr`, by virtual work.
- Stops: `k x + k3 x^3` past a gap, in bump and rebound.
- Anti-roll bar: twist `theta = (z_this - z_other)/arm` from the droplink heights, torque `Kt theta`,
  force on the wheel `Kt (z_this - z_other) r_a / arm^2` with `r_a = dz/dq` the droplink ratio.
  The antiphase wheel rate is `2 Kt r_a^2 / arm^2` (Milliken ch. 17).
- Compliance steer: `psi = c_lat F_lat + c_long F_x`. It is applied as a rack offset `psi / kinSteerGain`.

## Parameters

All hardpoints are assumptions. No data of a real car is used. The layout follows the typical ranges
in Milliken ch. 17 and Gillespie ch. 7 and 8. Lengths are metres in the chassis frame.

| Parameter | Value | Source |
|---|---|---|
| Wheel centre, front | (1.200, -0.200, -0.775) | `vehicle.presets`: axle 1.2 m, track 1.55 m, rest hub height 0.296 m on a 0.496 m centre of mass height |
| Wheel centre, rear | (-1.400, -0.198, -0.775) | same, rest hub height 0.298 m |
| Front upper pivots | (1.300, -0.130, -0.440), (1.080, -0.140, -0.440) | assumption |
| Front upper ball joint | (1.188, -0.095, -0.675) | assumption |
| Front lower pivots | (1.380, -0.330, -0.420), (1.020, -0.330, -0.420) | assumption |
| Front lower ball joint | (1.205, -0.325, -0.715) | assumption |
| Front tie rod outer | (1.100, -0.270, -0.677) | assumption, arm points at the rear axle centre |
| Front tie rod inner | z = -0.250, y from the instant centre rule | Milliken ch. 17 rule |
| Rear hardpoints | see `kpRearDoubleWishbone` | assumption, fixed toe link, stands in for a multilink |
| MacPherson top mount | (1.168, 0.280, -0.620) | assumption |
| Design camber, toe front | -0.6 deg, 0.10 deg toe-in | assumption |
| Design camber, toe rear | -1.2 deg, 0.15 deg toe-in | assumption |
| Brake share front for anti-dive | 0.75 | from the 3000 : 1000 N m disc torques in `vehicle.presets` |
| Drive share rear for anti-squat | 1.0 | rear wheel drive |
| Spring rate coil | 60 000 N/m | assumption |
| Damper bump low, high | 2800, 1100 N s/m, knee 0.10 m/s | assumption (Gillespie 7.1 ranges) |
| Damper rebound low, high | 4200, 1600 N s/m | assumption |
| Bump stop | gap 0.07 m, 60 kN/m + 4e8 N/m^3 | assumption |
| Rebound stop | gap 0.09 m, 40 kN/m + 2e8 N/m^3 | assumption |
| Anti-roll bar | 1200 N m/rad, lever arm 0.25 m | assumption |

Resulting design-pose values of the presets (model output, left corner):

| Quantity | Front DW | Rear DW | Front MacPherson |
|---|---|---|---|
| Camber (deg) | -0.60 | -1.20 | -0.60 |
| Toe (deg) | 0.10 | 0.15 | 0.10 |
| Caster (deg) | 4.23 | 1.22 | 3.50 |
| Kingpin inclination (deg) | 9.87 | 4.86 | 8.92 |
| Scrub radius (mm) | 33.4 | 41.3 | 36.2 |
| Mechanical trail (mm) | 17.6 | 8.7 | 15.5 |
| Roll centre height (mm) | 70 | 140 | 88 |
| Roll centre migration (m per m) | -1.9 | -1.9 | -3.0 |
| Anti-dive (percent, front 75 percent brake) | 12.5 | | 6.3 |
| Anti-squat (percent) | | 27.6 | |
| Motion ratio | 0.574 | 0.538 | 0.957 |
| Bump steer (deg per m) | 0.46 | 0.003 | -0.23 |
| Camber gain (deg per m) | -35.8 | -31.0 | -23.0 |
| Steer ratio (deg per m of rack) | 564 | fixed | 567 |

The roll centre migration is larger than many production layouts show. The arms are close to
parallel, so the instant centre is far from the wheel and moves quickly. The set is not optimised.

## Validation

Each row is produced by the test named. The reference is independent of the Newton solver unless
stated.

| Test | Quantity | Reference | Model | Error |
|---|---|---|---|---|
| kin_core | Constraint residual, 3 presets, 2 sides, travel -0.1 to 0.1 m, rack +-0.04 m | 0 | 2.5e-15 m | below 1e-11 m limit |
| kin_core | Re-solve from a converged pose | 0 iterations | at most 1 | |
| kin_core | Left at (q, r) against right at (q, -r) mirrored | 0 | 0 | exact |
| kin_core | KPI and caster at design | atan of hardpoint differences, 9.865807 and 4.227219 deg | same to 6 places | below 1e-9 deg |
| kin_core | Warm start against cold start from design, wheel centre | 0 | 8e-16 m | 2 warm iterations |
| kin_core | `kinJacobian` against central difference of solved poses | | | 3.4e-11 m per m |
| kin_planar | Parallelogram, camber over +-0.1 m | 0 | 2.5e-14 deg | |
| kin_planar | Parallelogram, wheel centre arc `-0.80 - Ll (cos(asin(q/Ll)) - 1)` | closed form | | below 1e-12 m |
| kin_planar | Parallelogram roll centre height | 0 (IC at infinity) | 0 | exact |
| kin_planar | Short-long arms, camber against a circle-intersection four-bar | reference solver in the test | | 2.3e-12 deg |
| kin_planar | Instant centre (z, y) by line construction | (-2.5, -0.1) m | (-2.5, -0.1) | below 1e-6 m |
| kin_planar | Roll centre height | 70.588 mm | 70.588 mm | below 1 um |
| kin_planar | Roll centre migration against construction at +-5 mm | -1.811457 | -1.811457 | below 0.2 percent |
| kin_planar | Camber gain: Dual autodiff of the four-bar against the 3D solver's finite difference | 33.7034 deg/m | 33.7110 | 2.3e-4 relative |
| kin_steer | Motion ratio, planar, spring on arm: `(r/Ll) cos(spring angle)` | 0.727607 | 0.727607 | below 1e-9 |
| kin_steer | Droplink ratio `r/Ll` | 0.5 | 0.5 | below 1e-9 |
| kin_steer | Front preset roll centre against a front-view construction through the mean pivots | 70.064 mm | 70.166 mm | 0.10 mm |
| kin_steer | Anti-roll bar antiphase wheel rate, solved geometry at +-2 mm against `2 Kt r_a^2 / arm^2` | 6922.742 N/m | 6922.739 | 5e-7 relative |
| kin_steer | Ackermann outer angle at 10 deg inner, ideal `cot d_o - cot d_i = t/L` | 9.065 deg | 9.712 | +0.646 deg, 29.5 percent Ackermann |
| kin_steer | Steer ratio against `1 / (plan lever of the tie rod about the axis)` | 567.65 deg/m | 564.01 | 0.64 percent |
| sus_unit | Damper points: low slope, knee, high slope, rebound | exact formula | | below 1e-9 N |
| sus_unit | Stop force `k x + k3 x^3` at 20 mm | 4400 N | 4400 | below 1e-6 N |
| sus_unit | Spring force via `kinJacobian` motion ratio against `dE/dq` of solved lengths, DW and MacPherson | | | below 1e-6 relative |
| sus_unit | Static preload: `k (L0 - Ld) mr` against corner weight | 3285.228 N | 3285.228 | below 1e-6 N |
| sus_unit | Compliance steer 0.1 deg/kN at 3 kN applied as rack offset | 0.3000 deg | 0.3002 | 0.07 percent (linear gain) |

The Dual check covers the planar four-bar reference only (a derivative through the circle
intersection formulas with `NmDual`). The 3D solver's derivatives come from the analytic Jacobian
and finite differences.

The Ackermann result is whatever the preset geometry gives. No value was fitted to it. The steering arm points at the rear axle
centre, and the kingpin inclination and the rod angle shift the result away from the ideal.

## Cost

Measured with `clock()` over 20 000 warm-started calls on this machine (2 iterations per call on
average): `kinSolve` 0.44 microseconds, `kinJacobian` 0.26 microseconds, `kinCurvature` 1.35
microseconds (two solves and two Jacobians). Four corners per 1 ms step cost a few microseconds, so
no lookup table is provided.

## API

`kinMakeSpec(topology, side, uf, ur, ubj, lf, lr, lbj, tri, tro, wc, camberDeg, toeDeg, strutTop,
strutLow, springTop, springBottom, arbPoint, rackGain, rho, cgHeight, wheelbase, brakeShare,
driveShare)`; `kinPoseDesign(s)`; `kinSolve(s, travel, rack, guess)`;
`kinSolveFromDesign(s, travel, rack)`; `kinSpindle`, `kinContact`, `kinCamber`, `kinToe`,
`kinSteerAngle`, `kinSpringLength`, `kinSpringPoint`, `kinArbPoint`; `kinJacobian(s, pose)`
returning `KinJac { dwc, omega, dLen, dArb }`; `kinCurvature(s, pose)`; `kinSteerGain(s, pose)`;
`kinMetrics(s, travel, rack)` and `kinMetricsAt(s, pose)` returning `KinMetrics`;
`kinAckermannError`. Presets: `kpFrontDoubleWishbone(side)`, `kpRearDoubleWishbone(side)`,
`kpFrontMacPherson(side)` with side -1 left and +1 right. Spring unit: `SuspUnit`, `susForce`,
`susFreeLength`, `susDamperForce`, `susStopForce`, `susArbForce`, `susComplianceSteer`.

## Limits

- Link and upright masses are not in this module. The caller treats the unsprung mass as a point
  on the travel coordinate.
- The contact patch is a point `rho` below the wheel centre in the wheel plane. Tyre width, camber
  thrust offset and tyre deflection are not in the kinematics.
- Roll centre and instant centre come from one corner moving alone at fixed rack. Real roll centres
  also depend on the opposite side and on the lateral force path, which is a known simplification
  (Milliken ch. 17, "kinematic roll centre").
- Anti-dive and anti-squat assume outboard brakes and drive force at the contact patch. Inboard
  brakes and driveshaft reactions change them.
- The spring and damper share one axis and one motion ratio. A pushrod rocker is not modelled.
- Bushing and arm compliance appear only as the scalar compliance steer coefficients.
- The solver stores work arrays in the spec, so it is not safe to call from two threads at once.
- Newton is local. `kinSolveFromDesign` steps from the design pose in 15 mm and 5 mm increments to
  avoid a bad guess. Hardpoints that lock the mechanism give `converged = false`.
- The presets are plausible, unoptimised assumptions.

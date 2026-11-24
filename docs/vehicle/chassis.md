# Chassis, steering, aerodynamics and road (vehicle.hifi)

This page covers the parts of the high-fidelity model that sit above the tire, suspension and
drivetrain pages: the multibody body, the steering system, the aerodynamic maps, the road surface and
the inertia tensor. The tire, linkage and drivetrain are in [tire.md](tire.md), [suspension.md](suspension.md)
and [drivetrain.md](drivetrain.md).

## Frames and conventions

World frame: right-handed, +Y up. Body frame: +X forward, +Y up, +Z right, origin at the sprung centre
of mass. Corners 0 front left, 1 front right, 2 rear left, 3 rear right. Yaw is positive to the left,
roll positive with the right side down, pitch positive nose up. The tire frame follows ISO 8855 (x
forward in the wheel plane, y left, z up).

## Multibody formulation

Generalised speeds are `u = (v_c, w, qd_1 .. qd_4)`: the centre of mass velocity and angular velocity of
the sprung body in the world frame, and the four wheel travels. Each unsprung mass `m_u` is a point at
its wheel centre `p_i = x_c + R r_i(q_i)`, where `r_i(q)` is the wheel centre in the body frame from the
linkage solve (Newton on the link length constraints, see [suspension.md](suspension.md)). Its velocity is

    v_i = v_c + w x d_i + R J_i qd_i,    d_i = R r_i,    J_i = d r_i / d q_i

so the kinetic energy is `T = 1/2 u^T M u` with

    M = blockdiag(m_s E, R I R^T, 0) + sum_i m_u A_i^T A_i,    A_i = [E, -[d_i]x, 0 .. R J_i .. 0]

Lagrange's equations give `M du/dt = Q - sum_i m_u A_i^T c_i - (0, w x I_w w, 0)` with the velocity
product term

    c_i = w x (w x d_i) + 2 w x (R J_i qd_i) + R C_i qd_i^2,    C_i = d J_i / d q

The generalised forces `Q` hold gravity, the aerodynamic load, and the tire force and moment through the
virtual work of their contact point (`F . dCP/dq` for the travel rows, `r x F` for the rotation rows).
The spring, damper, anti-roll bar and stops are internal and enter only the travel row, as
`-susForce`. The ten by ten system is solved with `nmSolve` at every step.

Sources: Lagrange's equations for constrained rigid bodies in Goldstein, Classical Mechanics, ch. 1 and
5, and Shabana, Dynamics of Multibody Systems, ch. 3. The vehicle application follows Milliken and
Milliken, Race Car Vehicle Dynamics, ch. 16 to 18, where roll, pitch and heave come from the linkage and
springs and are not prescribed.

Integration is semi-implicit Euler on `u`, followed by the position update with the new speeds and an
exact rotation update of the quaternion, as in `vehicle.vehicle`. The wheel spin equation is solved
implicitly and the brake torque acts as a limit that cannot reverse the wheel.

### Contact

The ground point under the wheel centre gives the surface normal `n` from the road gradient. The wheel
plane normal `y_l` (to the left of the car) and `n` give the forward direction `e_x = y_l x n / |y_l x n|`
and `e_r = e_x x y_l`. The loaded radius is `rho = (p_wc - G) . n / (e_r . n)`, the deflection is
`R0 - rho` and the tire force along `n` is the tire vertical spring and damper. The contact patch is at
`p_wc - rho e_r`. Slip speeds are taken from the velocity of that point with the carrier angular velocity.

The tire coefficient set describes one tire. The left tires are the mirror image (lateral speed,
inclination, lateral force, aligning moment and overturning moment change sign), which is the tire side
convention of MF-Tyre. Without it the ply-steer and conicity shifts of the set add across the axle and the car
drifts sideways in a straight line (26 m in 15 s was measured before the mirror was added).

### Sign note on the tire adapter

`tmStep` computes `alpha = -atan(vy / |vx|)` and the coefficient set has a negative cornering
stiffness. That pair gives a lateral force that pushes the car further along its lateral velocity. The
adapter therefore passes `-vy` for the right tires, and `+vy` for the left (the mirrored tire). The force
that comes back is then the restoring one. This was found when the roll angle grew without bound in a standstill
test with the first adapter (the lateral speed fed a force that increased it), and is the one place where the tire module's stated sign
convention and its numbers disagree. The checks that confirm the fix are the straight-line and
steady-state tests in [handling.md](handling.md).

## Parameters of the saloon preset

Every value is an assumption for a mid-size saloon unless a source is named. Units are SI.

| Parameter | Value | Source or note |
|---|---|---|
| Sprung mass | 1315 kg | Sum of the part table in `vehicle.inertia`, assumption |
| Unsprung mass per corner | 40 kg | Assumption, same as `vehicle.presets` |
| Wheel inertia | 1.2 kg m^2 | Assumption |
| Sprung inertia (Ixx, Iyy, Izz) | 381, 1939, 1776 kg m^2 (roll, yaw, pitch axis order x, y, z) | Box parts, assumption; Ixz = 0 by symmetry. Roll sits at the low end of the 400 to 550 range of Gillespie ch. 2 |
| Wheelbase, front and rear axle from CG | 2.6 m, 1.2 m and 1.4 m | As `vehicle.presets` |
| Front and rear spring at the spring | 52 and 48 kN/m | Assumption, ride frequency about 1.3 Hz |
| Anti-roll bar front and rear | 1400 and 900 N m/rad, lever arm 0.25 m | Assumption |
| Damper | bilinear, bump 2800 then 1100, rebound 4200 then 1600 N s/m, knee 0.10 m/s | Assumption, Gillespie ch. 7 ranges |
| Bump and rebound gap | 0.07 and 0.09 m | Assumption |
| Steering rack ratio | 0.0095 m/rad | Assumption, Gillespie ch. 8 |
| Column stiffness | 150 N m/rad | Assumption |
| Brake bias | 69 percent front at full pedal (rear pressure factor 1.45 on the default areas) | Chosen near the ideal distribution at 0.7 g (Gillespie ch. 3) |
| Cold tire pressure | 220 kPa | `NOMPRES` of the tire file |

## Steering system

`vehicle.steersys` is a rack and pinion with column compliance and optional assist.

    T_c = kc (th_w - th_p) + cc (w_w - w_p)
    (J + m_r r^2) th_p'' = T_c - r F_load + T_assist - r F_fric
    T_assist = g(v) sgn(T_c) clamp(|T_c| - T_dead, 0, T_sat) boost

The rack load comes from the moments of the front tire loads about the steering axis (the line through the
two ball joints of the solved linkage) times the steer gain of the linkage, `F_load = - sum M_ka d psi / d x`.
The tests in `tests/vehicle/test_steersys.flow` compare the column frequency (9.696 Hz measured, 9.692 Hz
closed form), the column torque under load (7.600 N m against r F), the wind-up and the effect of assist
(1.76 N m against 7.6 N m).

## Aerodynamic maps

`vehicle.aeromap` holds CdA, front lift area and rear lift area on a grid of front and rear ride height
and side force and yaw moment on the yaw angle of the relative wind:

    q = 1/2 rho v^2,   Fx = -q CdA(hf, hr) cos^2(beta),   Fy = q (LfA + LrA),   Fz = -q CyA(beta),   Mz = q lref CnA(beta)

Ride heights come from the underbody reference point of the chassis above the road at each axle. The
default map is an assumption for a plain saloon (CdA 0.66 m^2 from Cd 0.30 and 2.2 m^2, Hucho,
Aerodynamics of Road Vehicles, ch. 4); a second map adds a splitter and wing for sensitivity runs. The
drag acts at the centre of mass, so it makes no pitch moment, and the vertical loads act at the axles.

## Road surface

`vehicle.roadsurface` is a plane with grade and bank, a friction scale, and optional left and right
longitudinal profiles blended across the track. `rsfInclined(grade, bank)` builds a tilted plane, and
`rsfWithProfile` takes an ISO 8608 profile from `vehicle.metrics.roadprofile`.

## Inertia tensor

`vehicle.inertia` builds the tensor about the combined centre of mass from boxes of uniform density by the
parallel axis theorem. The tests check one box (`m/12 (b^2 + c^2)`), two point masses, the product of
inertia and the positive definiteness of the saloon tensor.

## Limits

- Rollover, wheel lift beyond the stops, body to ground contact and reversing are outside the model.
  The suspension travel has a hard limit and a non-finite step freezes the car and sets `valid = false` in
  the diagnostic.
- The unsprung masses are points. Carrier inertia, steering induced hub motion, link masses and the
  reaction torque of the wheel spin inertia on the body are neglected (the last is about 1 to 2 percent of the
  pitch moment in hard acceleration).
- Drag has no pitch moment, and the road under a wheel is sampled at the wheel centre with no tire envelope.
- The tire normal force uses the rolling radius deflection along the wheel plane, so a cambered tire does
  not shift its contact patch sideways.

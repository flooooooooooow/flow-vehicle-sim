# Aerodynamics and chassis structure

Aerodynamic force models and a structural finite element solver for the vehicle simulation. The
aerodynamics are a vortex lattice method, a source and doublet panel method with a Kutta wake, a
ground effect by images and a reduced-order viscous layer, fitted to tables for three reference
vehicles. The structure is a frame and truss finite element solver with banded Cholesky and subspace
eigenvalue routines, chassis models, a load transfer coupling, suspension checks and a tire ring.
Everything is written in Flow. This document states what each model computes, where each equation
comes from, what was measured against closed forms and what the models cannot do.

## Layout

Flow compiles every module into one C namespace and caps a program at 128 imported modules, so the
code sits in four large modules.

| Module | Contents |
|---|---|
| `libraries/vehicle-sim/src/aero/aero_solvers.flow` | helpers and reporting, closed-form references, vortex lattice, panel method, mesh builders, viscous layer |
| `libraries/vehicle-sim/src/aero/aero_vehicle.flow` | reference vehicles and the drag and downforce build-up, quadratic response surface fit, the evaluator `aero_forces`, the generated coefficient tables |
| `libraries/physics/src/structure/struct_fem.flow` | helpers, banded Cholesky, Jacobi and subspace eigenvalue solvers, the frame and truss finite element model |
| `libraries/physics/src/structure/struct_models.flow` | chassis models, torsion and bending stiffness, load transfer, suspension and fatigue checks, tire ring |

A program imports at most four project modules (the suspension test also imports two Herbie modules).
Each directory that holds programs has its own `flow.toml` with relative `[paths]`, because Flow
resolves imports through the nearest `flow.toml`. The shared `flow.toml` is untouched.

| Path | Contents |
|---|---|
| `tests/aero/`, `tests/structure/` | seven aerodynamics and four structure tests, each a program whose `main` returns 0 when every check passes |
| `examples/aero/` | table generator, figure data, benchmark, plot script |
| `examples/aero/data/` | sweep CSV files (the telemetry schema is in the header of `aero_gen_tables.flow`) |
| `tools/run_aero_structure_tests.sh` | runs every test, one at a time, at low priority |
| `tools/aero_regen_tables.sh` | regenerates the tables and splices them into `aero_vehicle.flow` |
| `docs/media/aero_*.png`, `struct_*.png` | figures |

The import list at the top of `aero_vehicle.flow` and `struct_models.flow` names every export of the
module below it, because Flow has no wildcard import. Regenerate it when an export is added.

Run the tests with `tools/run_aero_structure_tests.sh` (about 17 s). Run one with
`flow run tests/aero/aero_test_vlm.flow`.

## Frames and conventions

Aerodynamic solver frame: x downstream (along the free stream), y to the right, z up, right handed.
The ground is the plane z = 0. The free stream is always +x. Pitch, roll and yaw rotate the geometry.
Vehicle frame of the vehicle code: +X forward, +Y up, +Z right. `aero_forces` converts: drag acts toward
-X, vertical force is Y, side force is Z.

Positive yaw means the relative wind arrives from the right of the vehicle, so the side force is
negative (toward -Z). Positive roll in the vehicle interface is the right side down. Positive pitch is
nose up. The tests check each sign by an independent argument (side force direction, extra downforce
on the side nearer the ground, balance moving rearwards when the nose rises).

## Interface for the vehicle code

```
import aero.aero_vehicle { AeroState, AeroForce, aero_forces }

let st: AeroState = AeroState { speed: v, yaw: beta, rho: 1.225, h_front: hf, h_rear: hr, roll: phi }
let f: AeroForce = aero_forces(car, st, rx, ry, rz)
```

`car` is 0 for the saloon, 1 for the Khronos concept sports car (`spSportsCar`) and 2 for the
downforce car. `speed` is the relative air speed in m/s, `yaw` the wind yaw angle in rad, `h_front`
and `h_rear` the underbody ride heights at the axles in m, `roll` in rad. The point (rx, ry, rz) is where the
moment is reported, in the vehicle frame (+X forward, +Y up, +Z right), measured from the ground point
below the front axle.

`AeroForce` holds `fx, fy, fz` (N), `mx, my, mz` (N m about the chosen point), `x_cp`, `balance_front`,
and the areas `cda`, `cya`, `cla` (m^2). The centre of pressure `x_cp` belongs to the vertical force alone
and is measured behind the front axle. `balance_front` is the front share of the vertical force,
`1 - x_cp / wheelbase`. The balance is meaningful only when the vertical force is large. For a car with
almost no vertical force the lever arm is large and the balance has no physical content.

The tables are fitted over ride heights of a factor 1.35 (saloon, sports car) or 1.6 (downforce car)
around the nominal height, roll of 0.03 rad (0.02 for the downforce car) and yaw of 0.25 rad (0.15). Inputs outside the range are clamped to
1.5 times the range in the fitted variables.

Speed enters through q and through the friction coefficient at the body Reynolds number. The vertical
force scales with the square of the speed to 1e-6, the drag a little less. The coefficients come
from sweeps run at 40 m/s (60 m/s for the downforce car). The separation heuristic is evaluated at that speed.

Ride height maps for the existing `AeroMap` of `vehicle.aeromap` can be filled by calling `aero_forces`
on the grid. No file of the vehicle code is edited here.

For the chassis: `struct_load_transfer(kf, kr, kc, a_f, m_roll, tf, tr)` returns an `StructLLT` with the
front and rear load transfer, the front share (LLTD), the shift against a rigid chassis and the roll angles.
`struct_chassis_torsion(spec)` and `struct_chassis_bending(spec)` return stiffnesses of a tube frame
built from parameters.

## Aerodynamics

### Vortex lattice (`aero_vlm` section)

Horseshoe vortex lattice after Katz and Plotkin, Low-Speed Aerodynamics, 2nd ed. (section 12.4). The
bound segment lies on the panel quarter-chord line, the legs run to infinity along +x, the boundary
condition is applied at the three-quarter-chord point. The segment velocity is the Biot-Savart law.
Forces are Kutta-Joukowski forces on the bound segments. Induced drag is also computed in the
Trefftz plane. Ground effect uses images: the image of a filament is the mirrored filament with
opposite circulation, so the image velocity at P is M V(M P) with M = diag(1, 1, -1). Flapped and
multi-element wings are stacked lattices (`aero_lat_add_flapped`). Spanwise cosine spacing makes
panels narrower than they are long and the circulation oscillates, so the default spacing is uniform.

### Panel method (`aero_panel` section)

Constant-strength source and doublet panels, Dirichlet (Morino) formulation, with a doublet wake and
the Kutta condition mu_wake = mu_upper - mu_lower at the trailing edge (Katz and Plotkin chapters 9, 10
and 13). The solid angle of a polygon is the Van Oosterom and Strackee formula. The integral of 1/r
over a flat polygon is the closed form of Hess and Smith as given by Newman (1986). The tangential
velocity is -grad(mu) by a least-squares gradient over neighbouring panels. Ground effect evaluates the
influence at the mirrored field point. The test `aero_test_primitives.flow` checks the solid angle
and the 1/r integral against midpoint quadrature and the closed-body identity for the doublet potential.

### Viscous layer (`aero_viscous` section) and build-up

| Term | Model | Source |
|---|---|---|
| Skin friction, laminar | Cf = 1.328 / sqrt(Re) | Blasius, White, Viscous Fluid Flow |
| Skin friction, turbulent | Cf = 0.455 / (log10 Re)^2.58 | Prandtl and Schlichting, Boundary-Layer Theory |
| Transition | turbulent value minus A / Re, A = 1050, 1700, 3300 for Re_crit 3e5, 5e5, 1e6 | Schlichting |
| Form factor, body | 1 + 1.5 (d/l)^1.5 + 7 (d/l)^3 | Hoerner, Fluid-Dynamic Drag (not applied to the car body, see below) |
| Form factor, wing | 1 + 2 t/c + 60 (t/c)^4 | Hoerner, Fluid-Dynamic Drag |
| Separation | Stratford's criterion on the body centre line from the potential Cp | Stratford 1959, White |
| Rear pressure | Cp of separated rear panels replaced by Cp_base | Hucho and Hoerner give Cp_base from -0.1 to -0.3 |
| Wheel drag | exposed rotating wheel CD 0.58 on width times diameter, times a shielding factor | Fackrell and Harvey, as quoted by Hucho and Katz (value recalled from those sources) |
| Wheel lift | exposed wheel CL 0.44 on the same area, times the shielding factor | Fackrell and Harvey, as quoted by Katz (recalled) |
| Yaw side force | q (pi/2) H^2 sin(beta) cos(beta), H the height above the ground, ground factor 1 | slender wing theory, Jones, NACA TR 835 |
| Bluff features | sphere 0.47, dome 0.42, plate 1.17 | Hoerner, ch. 3 |

The Stratford step needs the pressure recovery of the potential flow, and the panel solution has no
boundary layer, so the separation point is a property of the heuristic. The body form factor is not
applied to the car body, because the separation step already supplies the pressure drag that the
form factor would add a second time.

Assumptions (each is an input in the vehicle spec and none is fitted to a published car): wheel shielding
0.45 for road cars and 1.0 for exposed wheels, Cp_base -0.15 (-0.20 for the downforce car), miscellaneous
drag area 0.04 m^2 (0.06 for the downforce car), mirror drag, the ground factor 1 of the side force, and
the application point of the side force (40 percent of the length from the nose). The effect of the wheel
shielding factor is printed by `aero_test_vehicle.flow`: wheels carry 13, 18 and 22 percent of the saloon
drag area at shielding 0.3, 0.45 and 0.6.

### Reference vehicles

| Vehicle | Length x width x height (m) | Wheelbase, track (m) | Source of the numbers |
|---|---|---|---|
| Saloon | 4.815 x 1.775 x 1.505 | 2.60, 1.55 | bounding box of `assets/cars/saloon_body_lod2.obj`, axles of `vehicle.kinpresets` |
| Concept sports car | 4.385 x 2.337 x 1.146 | 2.798, 1.958 | bounding box of `assets/cars/concept_body_lod2.obj`, `spSportsCar` |
| Downforce car | 5.40 x 0.80 x 0.70 | 3.60, 1.60 | assumption, in the proportions of a modern single seater |

The body of each is a generic smooth superellipse shell of those overall dimensions. It does not
reproduce the mesh. The underbody plane sits at 0.12 m (saloon, an assumption: the mesh minimum of 0.086 m
includes parts below the floor), 0.108 m (sports car, mesh) and 0.05 m (downforce car, assumption).
The downforce car has a 2-element front wing (span 1.8 m, chord 0.46 m) and a 2-element rear wing
(span 0.95 m, chord 0.42 m) chosen from the ranges in Katz, Race Car Aerodynamics. Their incidence and flap angles were
set before any result was seen and are listed in `aero_spec_downforce`. The car has no floor or diffuser.

## Validation

Every row is a check in a test that fails when the value leaves its band. Reference values are
closed forms, series or an independent quadrature, with the source. Errors are as measured.

### Aerodynamics

| Case | Reference | Computed | Error |
|---|---|---|---|
| Rectangular wing AR 4, 8, 12, alpha 5 deg, CL | Prandtl lifting line, 40 term Glauert series: 0.3515, 0.4222, 0.4537 | 0.3352, 0.4115, 0.4466 | -4.7, -2.5, -1.6 % |
| Same, against Helmbold lift slope | 0.3389, 0.4281, 0.4645 | same | -1.1, -3.9, -3.8 % |
| Elliptic wing AR 8, CL slope | 2 pi AR / (AR + 2) = 5.027 per rad | 4.830 | -3.9 % |
| Elliptic wing, Oswald e (Trefftz) | 1 | 1.012 | +1.2 % |
| Rectangular AR 4, 8, 12, Oswald e | lifting line 0.972, 0.937, 0.907 | 0.996, 0.983, 0.962 | +2.4, +4.9, +6.2 % |
| Near-field against Trefftz drag, AR 8 | | 0.00677 against 0.00686 | 1.3 % |
| Mesh convergence, AR 8 CL at 4x20, 8x40, 16x80 panels | | 0.4142, 0.4115, 0.4113 | change 0.05 % from 8x40 to 16x80 |
| NACA 2412 mean line, zero-lift angle, AR 40, nc 8, 16, 32 | thin airfoil theory -2.077 deg | -1.835, -1.963, -2.025 | 11.7, 5.5, 2.5 % (first order in nc) |
| Ground effect, image method | explicit mirrored lattice solved in free air | circulations equal | 3e-15 |
| Induced drag ratio at equal CL, elliptic AR 6, h/b 0.1, 0.2, 0.3, 0.4, 0.5 | quadrature of the Trefftz integral with images: 0.5155, 0.7093, 0.8112, 0.8702, 0.9064 | 0.5083, 0.7093, 0.8126, 0.8715, 0.9077 | 1.4, 0.01, 0.16, 0.16, 0.14 % |
| Same, against the closed form (16 h/b)^2 / (1 + (16 h/b)^2) of McCormick | 0.719 at h/b 0.1 | 0.508 | -29 % |
| Sphere, Cp = 1 - 9/4 sin^2, 128, 512, 2048 panels | Anderson | rms error 0.052, 0.0149, 0.0040 | second order |
| Sphere, pressure drag | 0 (d'Alembert) | 3.7e-6 on pi r^2 | |
| Cylinder L/D 16, mid-span Cp = 1 - 4 sin^2 | Anderson | rms error 0.0023, max 0.0037 | |
| NACA 0012 wing AR 6, 5 deg, panel against VLM and lifting line | VLM 0.3825, lifting line 0.3954 | 0.3875 | +1.3 %, -2.0 % |
| Panel CL at 12x16, 24x24, 36x32 panels | | 0.3774, 0.3875, 0.3927 | still converging, about 1 % per refinement |
| Panel wing Kutta condition, Cp upper against lower at the trailing edge | equal | 0.1882 against 0.1890 | 0.0008 |
| Panel ground effect lift gain, h/b 0.1, 0.2, 0.3 | VLM 1.2009, 1.0820, 1.0467 | 1.1935, 1.0829, 1.0476 | -0.6, 0.09, 0.08 % |
| Inverted cambered wing downforce, h/c 1.5 to 0.15 | rises monotonically | 0.490 to 0.606 (ratio 1.24) | trend |
| Panel image against explicit mirror sphere | equal | 1e-14 | |
| Fitted tables against the solvers off the grid (9 points per car) | direct `aero_car_eval` | CdA within 0.4 %, ClA within 0.016 m^2 | |
| Fit residuals on the sweep (rms over rms of the quantity) | | CdA 0.1 %, ClA 3 % saloon, 0.4 % downforce car | |

Notes on the larger gaps.

The lattice lift is 1.6 to 4.7 percent below the lifting line and 1 to 4 percent below Helmbold. The
lattice converges (0.05 percent between its two finest meshes), so the gap belongs to the models. Prandtl
lifting line is known to over-predict the lift slope at finite aspect ratio. No lattice-specific reference
for these aspect ratios was available to check which is closer.

The Oswald factor from the Trefftz integral is above the lifting line value for rectangular wings, by up to 6 percent,
and rises with spanwise refinement of the lattice. The elliptic case is within 1.2 percent of 1.

The closed form (16 h/b)^2/(1 + (16 h/b)^2) attributed to Wieselsberger differs from the lattice by
29 percent at h/b 0.1, while the lattice agrees to 1.4 percent with an independent quadrature of the
same Trefftz model. The closed form is quoted as approximate and I did not find its derivation. I report
the difference and use the quadrature as the reference.

### Structure

| Case | Reference | Computed | Error |
|---|---|---|---|
| Cantilever tip deflection, 1 element | P L^3 / 3 E I | exact | 2e-14 |
| Timoshenko cantilever, L/d 3 | P L^3 / 3 E I + P L / (kappa G A) | exact | 6e-13 (shear adds 5.7 %) |
| Simply supported beam, uniform load | 5 q L^4 / 384 E I | exact | 1e-12 |
| Shaft torsion | T L / G J | exact | 2e-14 |
| Pinned and cantilever Euler buckling | pi^2 E I / L^2, pi^2 E I / 4 L^2 | 8 elements | 0.003 %, 0.0002 % |
| Cantilever bending modes 1, 2, 3 | (beta L)^2 sqrt(E I / rho A L^4) / 2 pi | 36.179, 226.73, 634.86 Hz | 5e-6, 2e-4, 1.6e-3 % |
| Simply supported modes, torsion mode | (n pi)^2 ..., sqrt(G/rho) / 4 L | 101.56, 406.23 Hz, 798.3 Hz | 4e-5, 7e-4, 0.026 % |
| Mode 1 error at 2, 4, 8, 16 elements | exact | 4.8e-4, 3.3e-5, 2.1e-6, 1.3e-7 | ratio 15 to 16 (h^4) |
| Triangular truss, member forces and deflection | method of joints, unit load | exact | 1e-14 |
| L frame, tip deflection | P (a^3 + b^3)/3EI + P a b^2 / GJ | 0.055404 m | 1.6e-10 |
| Portal frame sway | 2 x 12 E I / h^3 (rigid beam limit) | | 0.007 % |
| Series springs | sum of 1/k | | 1e-13 |
| Banded Cholesky against dense LU, n 60 | | | 1.3e-15 |
| Reverse Cuthill-McKee, scrambled 40 element beam | chain bandwidth | half bandwidth 11 | tip deflection 1.5e-8 |
| Monocoque torsion | G J / L with Bredt-Batho J | 4.378e6 N m/rad | 3e-13 |
| Free-free monocoque, first torsion and bending | sqrt(G/rho)/2L, beta L = 4.7300 | 646.95, 666.18 Hz | 0.07 %, 1e-4 % |
| Tip mass on a cantilever | Rayleigh effective mass 33/140 | 6.4106 Hz | 0.004 % |
| Tube frame scaling | similarity: K_t scales with the cube, bending with the first power of the scale | | 1.5e-10 |
| Load transfer limits | rigid: kf/(kf+kr); zero chassis stiffness: applied split | 0.6, 0.5 | 4e-10, 8e-7 |
| Load transfer, finite element chassis with springs against the closed form using the measured K_c | | roll angles 0.0666, 0.1001 rad | 2e-11 |
| Wishbone member forces | direct 3 x 3 equilibrium | | 1e-14 |
| Push rod buckling, beam eigenproblem against Herbie `eulerBucklingLoad` | | 18463 N against 18463 N | 0.003 % |
| Beam solver truss force against Herbie `truss2DAxialForce` | | | 1e-9 |
| S-N line points (1e3, 0.9 Su) and (1e6, Se) | definition | | 1e-13, 6e-5 % |
| Tire ring FE against the series, 36, 72, 144 segments | series K_r = 75233 N/m | 75360, 75264, 75241 | 0.17, 0.04, 0.01 % |

The load transfer agreement with the finite element model is exact because the test loads the frame at
the wheel ends and measures K_c at the same two stations, so the closed form is the condensed model of
that frame. It validates the algebra and the sign of the coupling.

## Reference vehicle results (40 m/s, nominal ride height)

| | Saloon | Sports car | Downforce car (60 m/s) |
|---|---|---|---|
| Frontal area (m^2) | 2.17 | 2.17 | 0.47 |
| CdA (m^2) | 0.764 | 0.859 | 0.818 |
| Cd on frontal area | 0.352 | 0.396 | 1.74 |
| Parts of CdA: body pressure, separation, friction, wings, wheels, mirrors, other | 0.061, 0.448, 0.059, 0, 0.136, 0.020, 0.040 | 0.052, 0.445, 0.062, 0, 0.241, 0.018, 0.040 | 0.005, 0.003, 0.037, 0.162, 0.551, 0, 0.060 |
| ClA (m^2, negative is downforce) | -0.290 | -0.491 | -1.879 |
| Parts of ClA: body, separation, wings, wheels | -0.669, 0.276, 0, 0.103 | -0.880, 0.206, 0, 0.182 | -0.103, 0, -2.194, 0.418 |
| Lift coefficient on frontal area | -0.134 | -0.227 | |

Comparison with published ranges (reported by `aero_test_vehicle.flow`):

- CdA of passenger cars, Cd 0.25 to 0.40 on 1.9 to 2.4 m^2 (Hucho, ch. 1 and 4), about 0.5 to 0.95 m^2.
  Both road cars are inside (0.764 and 0.859). The wheel and separation terms are assumptions, so the
  agreement is a consistency check. It does not validate them.
- Lift coefficient of production cars, about -0.05 to +0.40 (Hucho, ch. 1). Both road cars are outside (-0.13 and
  -0.23). The potential flow under a flat underbody has no boundary layer, no venting through wheel arches and no
  rotating wheel wake, and it over-predicts the suction.
- Inverted two-element wings in ground effect, CL on plan area 1.5 to 3 (Katz). The front wing gives
  1.95 and the rear wing 1.44 on plan area. Both are inside. The rear wing is below the front wing because it is not in ground
  effect.
- Single-seater total downforce: published ClA values of 4 to 5 m^2 are a few times this model. The model has no floor
  or diffuser, which a modern single seater uses for about half of its downforce, and it has a front-heavy balance
  (front share 0.93) for that reason.

Yaw sensitivity: the drag area changes by under 1 percent for 7 degrees of yaw in all three vehicles,
because the model has no yaw-induced drag mechanism. Measured road cars gain several percent. The side force is the slender-wing
term with an assumed ground factor.

## What a reduced-order model cannot capture

Compared with CFD or a wind tunnel, these models leave out:

- Separation and its dependence on the geometry. The Stratford step places a separation line on the
  centre line only and replaces the rear pressure by one number. Real wakes of notchback and fastback
  bodies are three dimensional, with trailing vortices from the rear pillars that set a large part of the drag.
- Wheel and wheel house flow. Rotating wheels, tire deformation and the flow through the arches
  produce lift and drag that appear here as two constants and a shielding factor.
- The underbody boundary layer, diffusers, cooling flow and engine bay losses. The potential flow under
  the body over-predicts suction, and the model has no floor at all for the downforce car.
- Interference between body and wings, and between front wing wake and the wheels. Wings and body are
  solved separately and added.
- Vortex roll-up, wake position and vortex breakdown. The wake is flat and fixed along x.
- Flow separation on flaps and slots, the stall of a wing at high incidence and the loss of downforce at very low
  ride height. A 2-element wing in potential flow keeps its lift at any gap.
- Unsteady effects, turbulence and pitch sensitivity of bluff bodies, and any Reynolds number effect other than
  the flat plate friction coefficient.
- Yaw drag growth and yaw side force beyond the slender-wing term.

The numbers are suitable for the trends of ride height, pitch, roll and yaw in a simulation. They are not
suitable for predicting the drag or downforce of a real car.

## Structure model limits

Linear elastic frames and trusses at small displacement. No shell elements, no plasticity, joint flexibility
or weld stiffness, and no thin-walled warping torsion. The Timoshenko element uses the Euler-Bernoulli mass
matrix, so rotary inertia and shear are absent from the mass. The monocoque is a uniform beam. The tube frame
has rigid joints, which over-estimates the stiffness of a welded frame with imperfect joints. Fatigue follows
Shigley with a constant amplitude block, no notch factor and no weld detail. The tire ring includes carcass
bending and a radial foundation and leaves out the inflation pressure that dominates a real tire. Equation and
table numbers of the books are not quoted in the source comments because they were not checked against the
books, only the chapter or section.

The reference tube frame (2.4 m wheelbase, 1.4 m track, 0.6 m high, 6 bays, 25 mm by 2 mm tubes, diagonals on all
four faces, 4130 steel with E 205 GPa and G 80 GPa) is an assumption. Its torsional stiffness is 1.92 kN m/deg,
its vertical bending stiffness 15.5 kN/mm and its first free-free elastic frequency 12.7 Hz with 250 kg of
lumped payload. Without diagonals the torsional stiffness is 0.28 kN m/deg, with side diagonals only 0.31.

## Benchmarks

CPU seconds of one process on a loaded laptop. Run `nice -n 10 flow run examples/aero/aero_bench.flow` and
`flow run tests/structure/struct_bench.flow`.

| Solver | Size | Seconds | Unknowns per second |
|---|---|---|---|
| Dense LU | 1000 | 0.058 | 17 000 |
| Dense LU | 2000 | 0.47 | 4 300 |
| Vortex lattice with images (solve and forces) | 960 panels | 0.09 | 11 000 |
| Vortex lattice with images (solve and forces) | 1920 panels | 0.55 | 3 500 |
| Panel method, sphere (mesh, influence, solve, Cp) | 1152 panels | 0.15 | 7 700 |
| Panel method, sphere | 2048 panels | 0.68 | 3 000 |
| Banded static solve, beam | 384 000 dofs | 0.092 | 4.2 million |
| Four modes by subspace iteration | 1200 dofs | 0.009 | |

The dense solvers scale with the cube of the number of unknowns. The tables for three vehicles
(1125 solves) take several minutes on a loaded machine.

## Figures

![lift curve and polar](media/aero_liftcurve_polar.png)
![Cp distributions](media/aero_cp_distributions.png)
![ground effect](media/aero_ground_effect.png)
![vehicle curves](media/aero_vehicle_curves.png)
![mode shapes](media/struct_mode_shapes.png)
![chassis twist](media/struct_chassis_twist.png)
![load transfer](media/struct_load_transfer_stiffness.png)
![benchmarks](media/aero_struct_benchmarks.png)

## Compiler notes

Found while building this. Each was run on this machine with Flow 2.0.0.

1. A program outside the repository root cannot import `../..` paths: `Unsafe import path`. A `flow.toml`
   next to the program with relative `[paths]` entries works and keeps the shared file untouched.
2. `export let` is a parse error (`'let' is a reserved word`). A static array is private to its module, so
   the generated tables sit behind exported accessor functions.
3. There is no wildcard import (`import m { * }` fails to parse). The import list is written out.
4. Duplicate `extern` declarations with the same signature in one module or in several compile.
5. Flow caps a program at 128 imported modules and mis-renames at module index 100 or above (report from the
   coordinator; I did not reproduce it). The code is in four modules for that reason.
6. `println` prints six decimals, so the tests print through `fputs` and `fprintf` on one stdio stream.
7. `flow run` writes its output into the shared Flow checkout `build/`, so every test and example has a unique prefix.

## Sources

Katz and Plotkin, Low-Speed Aerodynamics, 2nd ed. Anderson, Fundamentals of Aerodynamics. Hucho (ed.),
Aerodynamics of Road Vehicles, 4th ed. Katz, Race Car Aerodynamics, 2nd ed. Hoerner, Fluid-Dynamic Drag and
Fluid-Dynamic Lift. Schlichting and Gersten, Boundary-Layer Theory. White, Viscous Fluid Flow. Stratford, J. Fluid
Mech. 5 (1959). Newman, J. Ship Research 30 (1986). Van Oosterom and Strackee, IEEE Trans. Biomed. Eng. 30 (1983).
McCormick, Aerodynamics, Aeronautics and Flight Mechanics. Jones, NACA TR 835 (1946). Cook, Malkus, Plesha and Witt,
Concepts and Applications of Finite Element Analysis, 4th ed. Bathe, Finite Element Procedures. Przemieniecki,
Theory of Matrix Structural Analysis. Golub and Van Loan, Matrix Computations. Shigley, Mechanical Engineering Design.
Milliken and Milliken, Race Car Vehicle Dynamics. Riley and George, SAE 2002-01-3300. Megson, Aircraft Structures.
Rao, Mechanical Vibrations. Den Hartog, Advanced Strength of Materials. Abbott and von Doenhoff, Theory of Wing
Sections. Herbie `structures.flow`, `truss.flow` (MIT, unmodified).

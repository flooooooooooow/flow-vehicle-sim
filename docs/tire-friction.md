# Tire and road friction

Modules in `libraries/vehicle-sim/src/friction` (prefix `fric_`): `fric_model` (the wheel call), `fric_surface` (surface table),
`fric_env` (water, temperature, Stribeck, heat partition), `fric_soil` (deformable ground), `fric_tools`
(steady-state runner), `fric_rig` (a planar car for tests and examples), `fric_cases` (three manoeuvres) and
`fric_view` (headless viewer). Tests are in `tests/friction`, examples in `examples/friction`. Run all tests with
`tools/run_friction_tests.sh`. The skid marks that use this model are described in [skid-marks.md](skid-marks.md).

The model is an addition to the MF 6.2 tire of [vehicle/tire.md](vehicle/tire.md). It reuses `MfParams`, `TmParams`
and `mfSteady`, and it does not edit any file of `libraries/vehicle-sim/src/vehicle`, `libraries/game-engine/src/world` or `libraries/game-engine/src/render`.

## What it adds

| Behaviour | Existing `tmStep` | `fric_wheel` |
|---|---|---|
| Stiction | Spring from the slip stretch, clamped at a slip limit | Bristle state held by a radial return at a physical cap. A load below the break-away force holds without creep |
| Locked wheel | MF force at kappa = -1, lateral force from the combined-slip weights | Kinetic force along the sliding velocity vector (friction circle), Stribeck decrease from the static peak |
| Surface | One friction scale per step | Table of ids, wetness, water depth, hydroplaning, temperature, load, wear |
| Loose ground | Friction scale only | Optional Bekker sinkage, compaction drag and Janosi-Hanamoto thrust |
| Heat | Sliding power from the lagged slip, half into the tire | Sliding power F . w from the true slip velocity, share from the thermal effusivities |

## Interface for drive-pro

```
fric_wheel(p: FricParams, s: FricState, i: FricInput, dt: f64) -> FricOut
```

The call has the shape of `tmStep(p, s, i, dt)`. It is a pure function. `FricState` (bristle deflection, two
thermal nodes, wear) is returned in `FricOut.state` and passed back in on the next step.

Inputs (`FricInput`): `omega` wheel spin (rad/s), `vx`, `vy` contact velocity in the tire frame (ISO 8855, y to the
left, `vy > 0` when the contact moves left), `gamma` inclination, `fz` load (N), `mirror` (+1 for the tire as
measured, -1 for the mirror image on the left side of a car), `surface` id (the ids of `libraries/game-engine/src/world/surface.flow`
plus `FRIC_PAINT = 20` and `FRIC_KERB = 21`), `wetness` 0 to 1 from `world_surface_at`, `waterDepth` in m
(negative: derive it from the wetness), `pressure` (Pa), `ambient`, `roadTemperature`, `windSpeed`, `tSurface`
(set to -999 to use the internal thermal state, or pass the surface temperature of the existing `TmState`).

Outputs (`FricOut`): `fx`, `fy`, `mz`, `mx` (same sign convention as `hvTire` after its mirroring: `fy` is positive
to the left), `rollingMoment` (N m, opposes forward spin), `rollResistance` and `sinkage` on soil, `slipPower`
(W), `powerTire` and `powerRoad` (W), `slipSpeed` (m/s), `slipX`, `slipY`, `sliding` (0 to 1, the weight of the
sliding law), `mu` (|F|/Fz) and the diagnostics `lambda`, `hydroplane`, `temperatureFactor`.

To swap it in: replace the `tmStep` call by `fric_wheel`, pass `-vy` the same way `hvTire` does only if the caller
uses the tmStep sign (`fric_wheel` takes the physical sign), pass the wetness and surface id of
`world_surface_at` instead of scaling `tire.muX` and `tire.muY`, and feed `slipPower`, `slipSpeed`, `fz`, the
contact point and `sinkage` to the skid recorder. `fric_rig.flow` is a worked example of both calls side by side
(`model` 0 or 1). `fric_params()` gives the 205/60 R15 tire and `fric_params_soil()` switches on the deformable
ground.

## Equations

Notation: `w = (vx - Re omega, vy)` slip velocity, `Re` from `tmEffectiveRadius`, `kappa = -(vx - Re omega) / |vx|`.

**Bristle state.** `z = (zx, zy)` in metres, in the direction of the force. Pacejka, Tire and Vehicle Dynamics
(3rd ed., 2012), section 8.2 (relaxation length):

    dz/dt = -w - (|vx| / sigma) z,    sigma = K / C

`K` is the MF 6.2 slip stiffness (N per unit slip, `mfSlipStiffness`) and `C` the carcass stiffness of the tire
file (`cfx`, `cfy`). The step is the exact solution for constant `w`, as in `tmStep`. At speed `z / sigma` is the
slip and at rest the state is a spring of stiffness `C`, so the contact holds a load. The elasto-plastic form of the
LuGre model (Canudas-de-Wit, Olsson, Astrom and Lischinsky, IEEE TAC 40 (1995) 419 to 425; Dupont, Hayward,
Armstrong and Altpeter, IEEE TAC 47 (2002) 787 to 792) has no drift below break-away, which the radial return gives
here.

**Radial return.** `|z / sigma|` is limited to `cap = capLow + (capHigh - capLow) smoothstep(0, capSpeed, |vx|)`,
with `capHigh = 0.60`, `capLow = 0.20`, `capSpeed = 3 m/s`. The cap at rest is the full-sliding slip of the brush
model, 3 mu Fz / K, which is 0.15 (longitudinal) to 0.20 (lateral) for this tire (Gim and Nikravesh, Int. J.
Vehicle Design 11 (1990); Pacejka 2012, chapter 3).

**Force.** With `e = z / sigma` per axis and `b = smoothstep(0.55, 0.95, |e| / cap)`:

    F = (1 - b) F_steady(e) + b F_slide + clamp(c dz/dt)

`F_steady` is `mfSteady` at `kappa = ex`, `alpha = atan(-ey)` (MF 6.2 with its own combined-slip weights), or on
deformable ground the thrust curve below. `F_slide` has the direction `-w / |w|` above 0.5 m/s of sliding (friction
circle, the direction of the slip state below that) and the magnitude of the friction ellipse radius along that
direction, with semi-axes `Dx = mux Fz` and `Dy = muy Fz` of the MF at the current load, scale and temperature,
times the Stribeck factor

    f(v) = rk + (1 - rk) exp(-(|w| / vs)^2)

(steady state of the LuGre model with delta = 2). `rk` is the kinetic to peak ratio of the surface, `vs` its
Stribeck velocity. The damper `c = min(0.10 * 2 sqrt(Cfx Fz / g), 0.8 m_q / dt)` acts on `dz/dt`, which is zero in
steady state, and its force is limited to a tenth of the peak force of the axis.

**Stiffness.** The convection term is integrated exactly, the deflection is bounded by the radial return, and
the contact stiffness is the finite carcass stiffness (381 913 N/m longitudinal, 157 632 N/m lateral). The coupled
wheel and chassis modes have the frequencies `sqrt(C Re^2 / I)` (171 rad/s for I = 1.2 kg m^2) and `sqrt(C / m)`
(31 rad/s for a quarter car), so the explicit coupling is stable while `dt` times the larger frequency stays below
2. That allows 11 ms for the wheel and more for the chassis. The damping coefficient is capped at `0.8 m_q / dt`
with `m_q = I / Re^2` so the explicit damper is stable too. A LuGre model with the usual `sigma0` of 100 to
200 1/m times the load has a much higher stiffness and needs an implicit step. This model avoids that by taking the
stiffness from the tire.

**Surface and environment** (`fric_env`, `fric_surface`). The friction scale is

    lambda = scale(surface) . (1 - (1 - wetFactor) w) . lambdaHP . lambdaT

and enters MF 6.2 as `lmux` and `lmuy` (`mfScaleMu`), as `drive.worldlink` does.

- Wetness `w`: the world wetness in 0 to 1, or `1 - exp(-d / 0.3 mm)` from a water depth `d` (assumption). The
  table interpolates linearly in `w`, as `docs/world-interface.md` states. Wetness 1 means 2 mm of water for the
  hydroplaning law.
- Hydroplaning. Horne and Dreher, "Phenomena of Pneumatic Tire Hydroplaning", NASA TN D-2056 (1963):
  `Vp = 9 sqrt(p)` knots with `p` in psi, which is `6.36 sqrt(p)` km/h with `p` in kPa (Gillespie, Fundamentals of
  Vehicle Dynamics, 1992). At 220 kPa that is 26.15 m/s. The loss is
  `1 - (1 - 0.12) smoothstep(0.70, 1.15, v / Vp) (d / 3 mm)^2` for `d` up to 3 mm. The onset at 0.70 of `Vp`, the floor
  of 0.12, the 3 mm and the square law are assumptions. Wear lowers `Vp` by up to 30 percent (assumption).
- Temperature. Gaussian bell `g(T) = 0.90 + 0.10 exp(-(T - 90)^2 / (2 . 38^2))` divided by `g(40 C)`. The shape
  follows the viscoelastic master curve (Grosch, Proc. R. Soc. A 274 (1963) 21 to 39; Persson, J. Chem. Phys.
  115 (2001) 3840; Moore, The Friction and Lubrication of Elastomers, 1972). The numbers are assumptions, chosen
  to give the 6 percent gain from 40 C to the optimum of the existing thermal model. Each surface has a
  sensitivity from 1 (asphalt) to 0.1 (sand) that blends the factor toward 1.
- Load and pressure: MF 6.2 (`PDX2`, `PDY2`, `PPX3` and the others). The sliding law uses the same `Dx` and `Dy`.
- Wear: `dwear = P dt / 2e8 J` (assumption).
- Heat. The sliding power `P = -(Fx vsx + Fy vy)` is split by the thermal effusivities `e = sqrt(k rho c)`, tire
  share `e1 / (e1 + e2) = 0.36` with rubber `e = 723` and asphalt `e = 1287` (Blok, 1937; Jaeger, 1942; material
  properties are assumptions). The tire surface and carcass nodes use the capacities and conductances of
  `docs/vehicle/tire.md`.

**Deformable ground** (`fric_soil`). Wong, Theory of Ground Vehicles (4th ed., 2008), chapter 2; Bekker, Introduction
to Terrain-Vehicle Systems (1969); Janosi and Hanamoto (1961). With tire width `b`, diameter `D`, load `W`:

    z    = (3 W / (b (3 - n) (kc/b + kphi) sqrt(D)))^(2 / (2 n + 1))
    Rc   = b (kc/b + kphi) z^(n+1) / (n + 1)
    L    = (D / 2) acos(1 - 2 z / D)
    Fmax = b L c + W tan(phi)
    F    = Fmax (1 - (K / (i L)) (1 - exp(-i L / K)))        at slip i

The friction ceiling `Fmax / W` replaces the peak of MF 6.2 on the surfaces with a soil row when
`FricParams.soil = 1`, and the compaction drag `Rc` is added to the rolling moment. The wheel is treated as
rigid, so a pneumatic tire on firm soil sinks less than computed.

## Parameters

| Parameter | Value | Unit | Source |
|---|---|---|---|
| MF 6.2 coefficients, cfx, cfy, thermal capacities and conductances | `tmPassenger205` | | docs/vehicle/tire.md (tire file, assumptions as listed there) |
| scale, wetFactor per surface | asphalt 1.00 / 0.62, gravel 0.72 / 0.85, dirt 0.62 / 0.72, grass 0.45 / 0.65, sand 0.60 / 0.80, rock 0.80 / 0.70, snow 0.28 / 0.90, ice 0.12 / 1.00, water 0.20 / 1.00 | 1 | docs/world-interface.md (the world uses them) |
| scale, wetFactor, paint and kerb | 0.90 / 0.45 and 0.85 / 0.60 | 1 | assumption |
| rk, hard surfaces | 0.713 asphalt, paint, kerb; 0.75 rock | 1 | asphalt: MF 6.2 `Fx(kappa = 1) / peak` at 3924 N, measured in `fric_test_mf`. Others assumption |
| rk, loose surfaces | gravel 0.97, dirt 0.95, grass 0.95, sand 0.97, snow 0.80, ice 0.65, water 0.85 | 1 | assumption |
| rk wet | asphalt 0.64, paint 0.55, kerb 0.62, others a few percent lower | 1 | assumption |
| vs (Stribeck velocity) | 3 m/s on hard ground, 1 m/s on loose ground | m/s | assumption. LuGre tire papers use 1 to 12 m/s |
| Bekker, dry sand | n 1.1, kc 990 N/m^2.1, kphi 1.528e6 N/m^3.1, c 1040 Pa, phi 28 deg, K 10 mm | | Wong, as quoted in NASA TM-20250006958. Checked on 2026-11-20 |
| Bekker, gravel | n 0.8, kc 3000, kphi 2.5e6, c 1000 Pa, phi 38 deg, K 12 mm | | assumption |
| Bekker, dirt | n 0.7, kc 5000, kphi 1.2e6, c 4000 Pa, phi 25 deg, K 25 mm | | assumption |
| Bekker, grass | n 0.9, kc 4000, kphi 3.0e6, c 5000 Pa, phi 27 deg, K 15 mm | | assumption |
| Bekker, packed snow | n 1.0, kc 5000, kphi 3.0e6, c 2000 Pa, phi 14 deg, K 20 mm | | assumption. The values of Wong's tables for snow could not be confirmed and give 0.5 m of sinkage, so they are not used |
| Bell: floor 0.90, T_opt 90 C, width 38 K, T_ref 40 C | | | assumption |
| Hydroplaning: onset 0.70, full 1.15, floor 0.12, depth 3 mm, wetness 1 = 2 mm | | | assumption (Vp from Horne and Dreher) |
| capHigh 0.60, capLow 0.20, capSpeed 3 m/s, blend 0.55 to 0.95 | | | assumption |
| damping 0.10 of critical, wheel inertia 1.2 kg m^2 (m_q 13 kg) | | | assumption |
| Tire width | 0.205 | m | designation |
| Rubber and asphalt k, rho, c | 0.25, 1100, 1900 and 0.8, 2300, 900 | W/m/K, kg/m3, J/kg/K | assumption |

## Validation

Every row is produced by a test in `tests/friction`. "Reference" is a closed form, a value of the coefficient set, or the
table of the surface. The tolerance of each check is in the test.

| Test | Quantity | Reference | Model | Error |
|---|---|---|---|---|
| mf | Fx over kappa in [-0.30, 0.30], steady, dry asphalt, 40 C, 20 m/s | MF 6.2 | | under 5e-7 of the peak (4095.8 N) |
| mf | Fy over alpha in [-0.25, 0.25] rad | MF 6.2 | | under 5e-7 of the peak (3480.4 N) |
| mf | combined grid, kappa -0.2 to 0.2, alpha -0.12 to 0.12 | MF 6.2 | | under 5e-7 |
| mf | Fx at kappa 0.35, 0.45, 0.6, 1.0 (where the sliding law blends in) | MF 6.2 | | -0.3, -5.0, -5.8, -0.01 percent of the peak |
| mf | Fy at alpha 0.30 and 0.45 rad | MF 6.2 | | 0.0 and +15.9 percent of the peak |
| mf | locked wheel Fx over the MF peak | rk = 0.713 | 0.71299 | 1.4e-5 |
| mf | direction of the force against the sliding direction, locked wheel at alpha 0.5 rad | 0.5 rad | 0.5 rad | under 1e-6 rad |
| dyn | parked 60 s on a 10 percent slope, wheel locked | no creep | 1.10 mm settle, 1.85 mm excursion, speed 0, drift after 12 s under 1e-7 m | pass |
| dyn | 20 percent slope on ice (above the friction) | slides | 22.2 m/s after 20 s | pass |
| dyn | locked wheel deceleration, 16 to 8 m/s | rk mux g = 7.298 m/s2 | 7.2085 | 1.2 % |
| dyn | stop distance from 20 m/s | v^2 / (2 a) = 27.74 m | 27.54 m | 0.7 % |
| dyn | friction work against the kinetic energy | 80000 J | 80338 J | 0.42 % |
| dyn | heat into tire plus road against the work | equal | equal | under 1e-9 |
| dyn | thermal ledger, stored energy against heat in minus heat out | equal | 27257.5 J both | under 1e-9 |
| dyn | tire share of the heat | 0.360 | 0.3597 | 0.1 % |
| dyn | determinism, two runs | identical | identical | 0 |
| dyn | mirror: right tire (vy, gamma) against left tire (-vy, -gamma) | Fx equal, Fy and Mz opposite | | under 1e-9 |
| dyn | axle sum of Fy at zero slip angle (shift of the file 83.2 N) | 0 | 0 | under 1e-9 |
| dyn | stop distance at dt 0.5, 1, 2, 4 ms | | 27.558, 27.551, 27.542, 27.531 m | 0.1 % |
| dyn | maximum Fx at those steps | below 1.3 x peak = 5356 N | 4470 to 4474 N | pass |
| dyn | wheelspin launch, speed at 3 s at dt 0.5, 1, 2, 4 ms | | 21.45843 to 21.45844 m/s | under 1e-6 |
| env | dry scale of 11 surfaces against the table | table | 1.000, 0.7185, 0.6196, 0.5484, 0.5989, 0.7999, 0.2784, 0.1175, 0.1981, 0.8984, 0.8498 | under 0.01 |
| env | wetness 1 at 10 m/s against the wet factor | 0.62, 0.85, 0.72, 0.90, 1.00 | 0.6196, 0.8509, 0.7189, 0.8916, 1.0000 | under 0.01 |
| env | hydroplaning speed at 220 kPa | 6.36 sqrt(220) km/h = 26.20 m/s | 26.154 m/s | 0.19 % |
| env | friction factor at 3 mm and v / Vp = 0.5, 0.7, 0.9, 1.0, 1.15 | | 1, 1, 0.633, 0.348, 0.120 | |
| env | peak force at 1.2 Vp against 0.5 Vp on 3 mm of water | 0.12 | 0.108 | the peak slip moves with the scale |
| env | temperature factor at 5 C and 90 C measured in the wheel | 0.96403, 1.0615 | 0.96401, 1.0601 | 0.14 % |
| env | Stribeck at 0.3, 1, 3, 10 m/s | closed form 0.997, 0.970, 0.819, 0.713 | same | under 1e-4 |
| env | peak mu_y at 2 kN and 8 kN | 0.910625, 0.813950 (tire file) | 0.910588, 0.813895 | 4e-5 |
| env | sinkage, load recovered from the closed form of the sinkage (dry sand) | 3924 N | 3924 N | under 1e-9 |
| env | compaction, integral form against the closed form of Wong | | 1174.959 N both | under 1e-9 |
| env | wheel on sand, slip 0.1, thrust | Fmax (1 - ...) = 1371.4 N | 1371.4 N | under 1e-3 |

Sinkage and compaction drag at 3924 N: gravel 35.6 mm and 709 N, dirt 47.4 mm and 828 N, grass 41.0 mm and 755 N,
dry sand 99.4 mm and 1175 N (R/W 0.30), packed snow 52.4 mm and 851 N.

The agreement with MF 6.2 is by construction below the start of the blend, because the same equations run and the
damper term vanishes in steady state. The test shows that nothing else changes the curve. The deviation from MF above
a slip of 0.35 is the intended effect of the sliding law.

## Comparison on three manoeuvres

`examples/friction/skid_demo.flow` drives the planar car of `fric_rig` (Chrono Audi mass, wheelbase and
track, the 205/60 R15 tire, quasi-static load transfer, rear drive of 150 kW) with both tire models. The existing model is
`tmStep` with the friction scale of the surface table, as `drive.worldlink` applies it. Telemetry is in
`docs/media/data/skid_*.csv`.

| Manoeuvre | Surface | Metric | Existing MF 6.2 model | fric_wheel |
|---|---|---|---|---|
| brake | dry asphalt | stopping distance (m) | 51.7 | 52.0 |
| brake | dry asphalt | mean deceleration (g) | 0.771 | 0.747 |
| brake | dry asphalt | peak mu used | 1.14 | 1.17 |
| brake | wet asphalt | stopping distance (m) | 87.3 | 103.0 |
| brake | wet asphalt | mean deceleration (g) | 0.454 | 0.418 |
| brake | wet asphalt | peak mu used | 0.69 | 0.73 |
| handbrake | dry asphalt | peak lateral acceleration (g) | 0.76 | 0.86 |
| handbrake | dry asphalt | peak yaw rate (rad/s) | 3.51 | 2.87 |
| handbrake | dry asphalt | heading change at 6 s (rad) | 4.00 | 3.99 |
| handbrake | dry asphalt | speed at 6 s (m/s) | 10.4 | 10.4 |
| handbrake | wet asphalt | peak lateral acceleration (g) | 0.51 | 0.51 |
| handbrake | wet asphalt | peak yaw rate (rad/s) | 2.69 | 2.17 |
| handbrake | wet asphalt | heading change at 6 s (rad) | 3.79 | 5.66 |
| handbrake | wet asphalt | speed at 6 s (m/s) | 13.4 | 7.7 |
| donut | gravel | peak lateral acceleration (g) | 0.49 | 0.71 |
| donut | gravel | mean yaw rate 5 to 12 s (rad/s) | 0.68 | 0.92 |
| donut | gravel | peak yaw rate (rad/s) | 3.15 | 3.23 |
| donut | gravel | maximum tire temperature (C) | 42 | 135 |
| donut | dry asphalt | peak lateral acceleration (g) | 0.66 | 0.71 |
| donut | dry asphalt | mean yaw rate 5 to 12 s (rad/s) | 1.12 | 1.26 |
| donut | dry asphalt | peak yaw rate (rad/s) | 3.64 | 4.20 |
| donut | dry asphalt | maximum tire temperature (C) | 54 | 175 |

Reading the table. Dry braking agrees within 0.6 percent because both models use the same MF curve at speed. The wet
braking distance is 18 percent longer with `fric_wheel` because it loses grip toward the hydroplaning speed (100 km/h is
1.06 of `Vp`) on 2 mm of water. The tire temperatures differ because `fric_wheel` heats with the true slip speed,
which is the wheel speed `Re omega` minus the ground speed, while `tmStep` uses the lagged slip ratio times the ground
speed. For a spinning wheel at low speed the second is several times smaller. Neither temperature is validated. The
handbrake and donut differences are the effects of the sliding law on a locked or spinning wheel. They have no
measured reference here.

Figures:

![mu against slip](media/fric_mu_slip.png)

The steady curves follow MF 6.2 (dashed) on dry asphalt up to the blend, then fall to the kinetic level. Wet asphalt
has the lower, rounder peak. Gravel and snow with the soil model have no peak, as loose ground has none. Ice shows a
small peak and a drop. The lateral curve of the dry tire is not symmetric because the tire file has ply-steer shifts.
Beyond 18 degrees the model sits below MF because the friction circle takes over.

![mu against speed](media/fric_mu_speed.png)

On 3 mm of water the peak friction falls from 0.65 to 0.07 between 0.7 and 1.15 of the Horne speed (26.2 m/s,
dotted). With 2 mm it falls to 0.39 and with 1 mm to 0.59. The right panel is the Stribeck decrease of the locked wheel
from 1.04 at rest to 0.74 above 6 m/s.

![mu against temperature](media/fric_mu_temperature.png)

Asphalt peaks at 90 C with a 10 percent gain over 0 C. Gravel changes by 3 percent.

![friction ellipse](media/fric_ellipse.png)

Each curve is a sweep of the slip ratio at a fixed slip angle. At 2 to 6 degrees the shape is close to an ellipse
and agrees with MF 6.2 (dashed). At 14 and 25 degrees the model has less force than MF. MF 6.2 gives a larger combined force there than the
friction circle with the kinetic level allows. The sliding law causes this, and it leaves the model below MF at very
large slip.

## What the long drive found

`tests/drive/drive_soak.flow` drives the car of the app for 15 minutes on the road, flat out on the road and across
country, at the live step, and flags any frame in which the car gains more than 12 J/kg of kinetic and potential
energy, turns faster than 12 rad/s or loses its position. It found two faults. Both threw the car.

1. **A wheel far above its load range.** The friction coefficient of MF 6.2 is a straight line in the load,
   `mu = pdx1 + pdx2 dfz` with `pdx2` below zero. A tire file is fitted up to about twice its nominal load. A wheel that
   takes the landing of a jump carried 35 times the nominal load for a few steps, the coefficient went to -2.3, and the
   sliding tire pushed the car forward: 114 to 144 km/h in five frames. `mfSteady` and `mfSlipStiffness` now read the
   coefficients at 2.5 times the nominal load for any load above it (`MF_LOAD_RANGE`), and the forces grow with the
   load from there. `tests/vehicle/test_mf_load_range.flow` loads the tire from 0.1 to 50 times its nominal load.
2. **A suspension linkage that did not solve.** `kinSolve` took plain Newton steps from the pose of the step before
   and returned whatever it had after 14 of them. From a guess on the far side of a toggle point the wheel centre
   ended metres from the car, the tire saw 0.3 m of deflection and answered with 750 kN. The solve now halves a step
   that does not lower the residual, falls back to a walk from the design pose, and when the linkage cannot reach the
   travel and rack asked for it returns the last pose it could reach. `tests/vehicle/test_kin_robust.flow` solves every
   corner of the sports car from far guesses. With the old solver the farthest wheel centre in that test is 392 m
   from the car.

After both fixes a 45 minute run of the three drives has no such frame.

## What a driver would measure

`tests/drive/full_realism.flow` measures the car of the app in the live step and holds each number to a band from road
tests.

| Measure | Value | Road tests |
|---|---|---|
| Stop from 100 km/h, assists on, dry | 40.7 m, 0.97 g | 33 to 40 m |
| The same stop on a wet road | 1.43 times the dry distance | 1.2 to 1.6 times |
| The same stop with the wheels locked | 1.18 times | 1.1 to 1.4 times |
| Cornering at 70 km/h, steering key held, dry | 0.84 g | 0.9 to 1.1 g on a skidpad |
| The same on a wet road | 0.78 of dry | 0.6 to 0.8 |
| Stop from 50 km/h on grass | 0.48 g | 0.35 to 0.55 g |
| 0 to 100 km/h | 15.5 s | 3.5 to 5.5 s for a sports car |

Two things changed to get there. A full steering key used to ask for 7 m/s2 of lateral acceleration whatever the
surface, without the understeer of the car, and reached 0.55 g on a dry road. It now asks for 0.88 of the friction
scale of the surface under the car times g, with the understeer term (`drvSimStep`). And the dry friction scale of
grass went from 0.55 to 0.45, in the world table and in the friction table.

The launch is slow because the engine of the app is the 1.6 litre of the engine simulation: about 150 Nm and 75 kW at
the wheels of a 1,500 kg car. The tires are not the limit there.

## Limits

- The model has one tire, one pressure and the thermal parameters of the existing model. All thermal values are
  assumptions. None of the surface friction or Stribeck values is fitted to measurements.
- Agreement with MF 6.2 holds up to slip ratios of 0.30 and slip angles of 0.25 rad. Between 0.35 and 0.6 the blend
  with the sliding law changes the force by up to 6 percent of the peak, and at 0.45 rad of slip angle by 16 percent.
- The relaxation length is the same on every surface. On loose ground the real stiffness of the soil and the
  stretch of the carcass act in series, which is not modelled.
- Soil: rigid wheel formula, one terrain row per surface, no bulldozing, no multi-pass compaction. The gravel,
  dirt, grass and snow rows are assumptions. Sinkage does not lower the terrain. The values are orders of magnitude.
- Hydroplaning uses the Horne and Dreher speed for a smooth wet road. Tread pattern, drainage and road texture are
  folded into the depth threshold. The loss law is an assumption.
- Reverse driving works through `|vx|`. The aligning moment is multiplied by a smooth sign of `vx`. MF 6.2 has no such factor
  and the choice is an assumption.
- The recoil when a locked car stops comes from the finite stiffness. In the one-wheel test the car settles
  1.1 mm from where it stopped. Rubber hysteresis is not modelled beyond the damper.
- Camber, turn slip and the overturning moment use MF 6.2 where the weight `b` is zero. `Mz` and `Mx` go to zero
  in full sliding. The rolling moment always follows MF 6.2. `Mx` was already unverified in `docs/vehicle/tire.md`.
- The rig is a planar car with quasi-static load transfer. It has no suspension travel, so a wheel does not
  leave the ground in it. The drive-pro integration has to supply the real load.
- The vehicle models of `libraries/vehicle-sim/src/vehicle` call their tire inside the step, so this work could not be swapped into
  them without editing `libraries/vehicle-sim/src/vehicle`. The comparison uses the rig for both models. The numbers of the table
  are not numbers of `vehicle.hifi`.

## Commands

```
tools/run_friction_tests.sh
nice -n 10 flow run examples/friction/skid_demo.flow > build/skid_demo.out
python3 tools/friction_report.py build/skid_demo.out
nice -n 10 flow run examples/friction/fric_curves.flow > build/fric_curves.out
python3 tools/friction_figs.py build/fric_curves.out
```

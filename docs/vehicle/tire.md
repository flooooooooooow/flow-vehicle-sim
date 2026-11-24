# Tire model

Modules: `libraries/vehicle-sim/src/vehicle/mf62.flow` (steady-state forces, prefix `mf`) and `libraries/vehicle-sim/src/vehicle/tiremodel.flow`
(transient slip, thermal state, vertical spring, rolling resistance, prefix `tm`). Tests:
`tests/vehicle/test_mf62.flow`, `test_tiremodel.flow`, `test_tiremodel_thermal.flow`. The older
`vehicle.tire` module is unchanged and still drives the existing examples.

## Coefficient source

The coefficients are the MF-Tyre/MF-Swift 6.2 example file `TNO_car205_60R15.tir` (205/60 R15,
Delft-Tyre, MF-Tool 6.2 template `TNO_mfswift62`, dated 7 Aug 2013, "Copyright TNO 2013"). This
is the tire of the TNO documentation examples. It was read on 2026-11-20 from the copy at
`https://github.com/Tencent/TAD_Sim`, commit `b3252cdc8de4730b65c3ec6852ac2862c9d5ecc1`, path
`simcore/catalogs/Dynamics/TASS_car205_60R15.tir` (the header inside the file still reads
`TNO_car205_60R15.tir`). TAD_Sim is Apache 2.0 except for third-party components. The file
carries a TNO copyright line and no licence text of its own. The numeric values of a tire
characterisation are used here and cited. The repository is private. Confirm the redistribution
terms with TNO before this repository goes public.

All 124 coefficients of the longitudinal, lateral, aligning, overturning and rolling sections are
copied unchanged into `mfPassenger205()`, together with `FNOMIN`, `NOMPRES`, `UNLOADED_RADIUS`
and `LONGVL`. The turn-slip section is not used. Vertical, structural and effective-radius values
come from the same file (table below). The thermal parameters are assumptions.

Pacejka's book (Tire and Vehicle Dynamics, 3rd ed., 2012) gives the equations. It gives no
complete coefficient table for this tire. The agreement below is with the coefficient set. No
printed table of the book was used.

## Sign convention

TYDEX W, which is ISO 8855 with x forward, y left, z up in the tire frame.

| Quantity | Convention |
|---|---|
| kappa | `-Vsx / abs(Vcx)`, positive when driving, Fx > 0 forward |
| alpha | `-atan(Vcy / abs(Vcx))`. A tire moving left has alpha < 0. Positive alpha gives Fy < 0 (PKY1 < 0) |
| gamma | Positive when the top leans to the right (toward -y). Camber thrust points toward the lean |
| Mz | `-t Fy' + Mzr + s Fx`. Positive alpha gives Mz > 0 |
| My | Negative for forward rolling. `tmStep` returns the positive moment that opposes spin |

Conversion to the SAE convention of `vehicle.tire` (Fy positive for positive slip angle): flip the
sign of alpha, gamma and Fy. Vehicle frame to tire frame: the old vehicle frame has +Z to the
right and +Y up. The tire frame has y left. The tire y component of a vector is minus the
vehicle Z component of that vector, and the tire z axis equals the vehicle Y axis.

## Steady-state equations (mf62)

Notation as in Pacejka (2012) appendix 3 and the TNO MF-Tyre 6.2 Help Manual. `dfz = (Fz - Fz0')/Fz0'`,
`Fz0' = LFZO FNOMIN`, `dpi = (p - NOMPRES)/NOMPRES`, `gamma* = sin(gamma)`, `alpha* = tan(alpha)`.
The basic form is `D sin(C atan(B x - E (B x - atan(B x))))`.

Pure slip (4.E9 to 4.E30):

    Fx0 = Dx sin(Cx atan(Bx kx - Ex (Bx kx - atan(Bx kx)))) + SVx,   kx = kappa + SHx
    Dx  = mux Fz,  mux = (PDX1 + PDX2 dfz)(1 + PPX3 dpi + PPX4 dpi^2)(1 - PDX3 gamma*^2) lmux*
    Kx  = Fz (PKX1 + PKX2 dfz) exp(PKX3 dfz)(1 + PPX1 dpi + PPX2 dpi^2) LKX,  Bx = Kx / (Cx Dx)
    Fy0 = Dy sin(Cy atan(By ay - Ey (By ay - atan(By ay)))) + SVy,   ay = alpha* + SHy
    Ky  = PKY1 Fz0' (1 + PPY1 dpi)(1 - PKY3 |gamma*|) sin(PKY4 atan((Fz/Fz0') / ((PKY2 + PKY5 gamma*^2)(1 + PPY2 dpi)))) LKY
    SHy = (PHY1 + PHY2 dfz) LHY + (Kygamma0 gamma* - SVygamma) / Ky
    SVy = Fz (PVY1 + PVY2 dfz) LVY lmuy' + SVygamma,  SVygamma = Fz (PVY3 + PVY4 dfz) gamma* LKYC lmuy'

Combined slip (4.E50 to 4.E67): `Fx = Gxa Fx0`, `Fy = Gyk Fy0 + SVyk` with the cosine weights of the
RBX, RCX, REX, RHX, RBY, RCY, REY, RHY and RVY coefficients.

Aligning moment (4.E31 to 4.E49 and the combined-slip equivalents): pneumatic trail `t` with
`Bt, Ct, Dt, Et`, residual moment `Mzr` with `Br, Dr`, equivalent slips `sqrt(a^2 + (Kx/Ky)^2 kappa^2)`,
and the moment arm `s` of Fx. Overturning moment `Mx` (4.E69) and rolling resistance moment
`My` (4.E70) with the QSX and QSY coefficients.

Scaling factors: all 25 of the TNO list are in `MfScale` (`lfzo lcx lmux lex lkx lhx lvx lcy lmuy ley
lky lkyc lkzc lhy lvy ltr lres lxal lyka lvyka ls lmx lvmx lmy`, plus `lmuv`). The speed dependence
of the friction coefficient `lmuv` is not in the file and is set to 0 (assumption). The friction
amplification factor of `lmu'` is `A_mu = 10` (4.E7).

Not modelled: turn slip (all turn-slip factors 1), reverse rolling (the sign of `Vcx` is not
tracked, call with `vx >= 0` and let `tmStep` handle the sign through `abs`), road roughness and
enveloping. The expressions for `Mzr` (the factor `lmu'` and `cos(alpha)`), `Mx` and `My` were written
without a copy of the manual open. They have no independent numeric check beyond the sign, trail
and rolling tests listed below. Treat `Mx` as unverified.

`Fy0` as an `NmDual` function (`mfFy0Dual`) gives the slope by autodiff. `mfCorneringStiffnessAD`
returns the slope at alpha = 0, which includes the shifts.

## Tire model (tiremodel)

Vertical force, from the tire file (Pacejka 2012, section on vertical stiffness):

    Fz = FNOMIN (Q_FZ1 x + Q_FZ2 x^2)(1 + PFZ1 dpi) + c rate,   x = deflection / R0
    Q_FZ1 = sqrt((Cz R0 / FNOMIN)^2 - 4 Q_FZ2)

plus a stop of stiffness `BOTTOM_STIFF` after the deflection `R0 - rim radius - BOTTOM_OFFST`. The
force is zero for deflection <= 0, so the tire is a spring that can lift off. The slip states use
the exact exponential update, so the relaxation lengths impose no step limit. The tests run at
4, 2, 1 and 0.25 ms.

Effective rolling radius: `Re = R0 (Q_RE0 + Q_V1 (omega R0 / V0)^2) - (FNOMIN / Cz)(D_REFF atan(B_REFF Fz/FNOMIN) + F_REFF Fz/FNOMIN)`.

Transient slip. Two stretch states per tire, relaxation lengths `sigma_k = Kx / Cfx`, `sigma_a = |Ky| / Cfy`
(Pacejka 2012, section 8.2; Kelly and Sharp, "Time-dependent tyre modelling", Vehicle System
Dynamics 1998, for the stretch formulation):

    du/dt = -Vsx - |vx| u / sigma_k,   dv/dt = -vy - |vx| v / sigma_a
    kappa' = u / sigma_k,   alpha' = atan(v / sigma_a)

Each step is the exact solution for constant inputs. The states integrate the slip velocity, so
at standstill the tire holds a spring force `Cfx u` or `Cfy v`.

The thermal model has surface, carcass and gas nodes with the heat flows listed in the header of
`tiremodel.flow`. Sliding power `|Fx| |vx| |kappa'| + |Fy| |vx| |tan alpha'|` heats the surface with a
share `slipHeatShare` (the rest goes into the road). Rolling power `|M_roll omega|` heats the
carcass. The structure follows the lumped models of Sorniotti and Kelly and of Farroni et al
(TRT, tyre/road thermal models) with three nodes. The gas pressure is the ideal gas law at
constant volume, `p_abs = p_abs,cold Tg / Tg,cold`. The friction coefficients are scaled by a
bell in the surface temperature, normalised at the temperature of the measurement.

Rolling resistance is the MF 6.2 moment `My` (QSY1 to QSY8), which has the speed, load, pressure
and camber dependence of the file. The speed form `f0 + f1 v + f4 v^4` of the file follows the
SAE and Wong (Theory of Ground Vehicles, ch. 1) practice. ISO 28580 is the measurement standard
for such coefficients.

## Parameters

| Parameter | Value | Unit | Source |
|---|---|---|---|
| FNOMIN | 4000 | N | tir file |
| NOMPRES, INFLPRES | 220000 | Pa | tir file |
| UNLOADED_RADIUS | 0.3135 | m | tir file |
| rim radius | 0.1905 | m | tir file |
| VERTICAL_STIFFNESS | 209651.5 | N/m | tir file |
| VERTICAL_DAMPING | 500 | N s/m | tir file |
| Q_FZ2, PFZ1 | 15.416, 0.7097 | 1 | tir file |
| BOTTOM_OFFST, BOTTOM_STIFF | 0.01, 2e6 | m, N/m | tir file |
| Q_RE0, Q_V1, BREFF, DREFF, FREFF | 0.9974, 7.724e-4, 8.39, 0.2587, 0.07355 | 1 | tir file |
| LONGITUDINAL_STIFFNESS Cfx | 381913.4 | N/m | tir file, held constant in load |
| LATERAL_STIFFNESS Cfy | 157632.5 | N/m | tir file, held constant in load |
| slip range | 1.5 | 1, rad | tir file (KPUMAX, ALPMAX) |
| atmosphere | 101325 | Pa | standard |
| cSurface, cCarcass, cGas | 1500, 8000, 80 | J/K | assumption (about 1 kg tread layer, 6 kg belt and body, 0.1 kg air) |
| kSurfaceCarcass, kCarcassGas, kSurfaceRoad | 120, 25, 12 | W/K | assumption |
| kSurfaceAir0, kSurfaceAir1 | 4, 2.5 | W/K, W/K/(m/s)^0.8 | assumption |
| kCarcassAir0, kCarcassAir1 | 3, 1.2 | W/K, W/K/(m/s)^0.8 | assumption |
| kGasAir | 3 | W/K | assumption |
| slipHeatShare | 0.5 | 1 | assumption |
| tempOptimum, tempReference, tempCurvature | 90, 40, 2.5e-5 | C, C, 1/K^2 | assumption (the test temperature of the tir file is not stated) |
| LMUV | 0 | 1 | assumption |

The thermal rates give a steady rolling temperature rise of 18.6 K at the carcass at 27 m/s
(`test_tiremodel_thermal`). That is plausible and is not validated against measurements.

## Validation

Every row is produced by the named test. "Reference" is a closed form or a value derived from
the coefficient set itself. A match with a value derived from the coefficients checks that the
code evaluates the equations as written. It does not validate the tire against a real tire.

| Test | Quantity | Reference | Model | Error |
|---|---|---|---|---|
| mf62 | Mean peak Fy/Fz, nominal load | PDY1 = 0.878400 | 0.878400 | 5.5e-8 |
| mf62 | Positive and negative peak Fy/Fz | | +0.8718 and -0.8850 | shifts SVy, SHy |
| mf62 | Mean peak Fx/Fz | PDX1 = 1.042200 | 1.042200 | 1.6e-7 |
| mf62 | Cornering stiffness, nominal load | PKY1 Fz0 sin(PKY4 atan(1/PKY2)) = -53306.9 N/rad | -53306.9 | 0 (same expression) |
| mf62 | Autodiff slope at alpha_y = 0 against B C D | B C D | | 2.1e-10 |
| mf62 | Slope at alpha = 0, autodiff against central difference | | -53284.7506, -53284.7506 | under 1e-9 |
| mf62 | Peak mu_y at 2 kN and 8 kN | 0.910625, 0.813950 (PDY1 + PDY2 dfz) | same | under 1e-6 |
| mf62 | Camber thrust, gamma 0.05 rad | Kygamma0 sin(gamma) = -180.0 N | -181.8 N | 1.0 % |
| mf62 | Pneumatic trail at 0.002 rad | R0 QDZ1 = 28.19 mm | 28.15 mm | 0.14 % |
| mf62 | Mz sign at alpha 0.04 rad | Mz and Fy opposite | 43.9 N m, -1914.6 N | pass |
| mf62 | Cornering stiffness at +20 % pressure | closed form -46944 N/rad | same | under 1e-9 |
| mf62 | Peak mu_x at +20 % pressure | PDX1 (1 + PPX3 0.2 + PPX4 0.04) = 1.024807 | 1.024806 | 1e-6 |
| mf62 | LMUY 0.8, LKY 1.2 | 0.8 and 1.2 | 0.800000 and 1.2 | under 1e-9 |
| mf62 | Fy(a) + Fy(-a), Fx(k) + Fx(-k), as a share of peak | 0 | 2e-5, 5e-4 | shifts |
| mf62 | Friction ellipse (Fx/Fx,max)^2 + (Fy/Fy,max)^2 over kappa, alpha in [-0.4, 0.4] | 1 | worst 1.079, 0.600 at the lowest point where both pure forces exceed 90 % of peak | up to +7.9 % outside |
| tiremodel | Tangent vertical stiffness at nominal load | 209651.5 N/m | 209651.5 | 1.4e-12 |
| tiremodel | Deflection at 4000 N | | 20.31 mm | |
| tiremodel | Re at nominal load against R0 - rho/3 | 0.30673 m | 0.30411 m | 0.85 % |
| tiremodel | Rolling coefficient at 80 and 100 km/h | 0.006 to 0.012 for passenger tires | 0.00958, 0.01048 | in range |
| tiremodel | Rolling moment at 80 km/h against 4.E70 | 11.6658 N m | 11.6658 | under 1e-6 |
| tiremodel | Pressure +20 % on rolling moment | 1.2^QSY8 = 0.92816 | 0.92816 | under 1e-6 |
| tiremodel | Gas pressure at 80 C | ideal gas 285766.67 Pa | 285766.67 | 1e-12 |
| tiremodel | Friction scale at reference, symmetry about optimum | 1, equal | 1.000000, 1.050000 both sides | 0 |
| tiremodel | Fy hot over cold at the same slip | scale ratio 1.1396 | 1.1461 | 0.57 % |
| tiremodel | Lateral state against first-order lag, sigma_a 0.338 m | exact | | 2e-15 |
| tiremodel | Force fraction at 0.05 s | 1 - exp(-x/sigma) = 0.9480 | 0.9546 | 0.7 points (shift offset) |
| tiremodel | Standstill spring, u = 0.5 mm | Cfx u = 190.96 N | 190.77 N | 0.1 % |
| tiremodel | Standstill sliding at 1 m/s | bounded | 3262 N largest | pass |
| thermal | Heat ledger over 60 s of combined slip | integral of (heat in - heat out) = 141843.5 J | 141843.5 J | 7e-15 |
| thermal | Steady state against the 3 by 3 nodal solve | 33.04, 38.58, 36.59 C | same | under 1e-6 K |
| thermal | Convergence in dt, deflection state against the 0.25 ms run | | error 1.2e-4, 5.3e-5, 2.2e-5 m at 4, 2, 1 ms | first order |
| thermal | Fy at the end of the run, 4 ms, 1 ms, 0.25 ms | | 2422.7, 2428.5, 2429.9 N | 0.3 % at 4 ms |
| thermal | Determinism | two runs | identical | exact |

The ellipse band of 1.10 in the test is a regression bound set after the first measurement. It
is not a derived limit.

## Limits

- The data is one tire at one pressure and one temperature. Pressure and temperature effects
  come from the pressure terms of the file (PPX, PPY, PPZ, PFZ1) and from the assumed thermal
  model. The file gives a cornering stiffness that falls by 11.9 % for +20 % pressure
  (`PPY1 = -0.6249`). Measured passenger tires usually stiffen with pressure, so the pressure
  coefficients of this example file should not be read as physical.
- The model has no turn slip, no road surface roughness filtering and no reverse rolling.
- At zero slip the MF returns a small force from the shifts (`Fx` = 18.8 N, `Fy` = 70 N at nominal
  load). They are part of the measured data (plysteer and conicity).
- The relaxation lengths use the file's constant carcass stiffnesses `Cfx` and `Cfy`. Their load
  dependence is not modelled.
- The stretch states are first order in dt for varying inputs. The error at dt = 1 ms in the
  convergence run is 0.2 % of the lateral deflection.
- The thermal parameters are assumptions. The structure and the closure are tested. The values
  are not tested against measurements.
- The elastic energy of the stretch states is `1/2 C u^2`, which is exact only in the linear
  range. The ledger term from the states is approximate at large slip. The thermal ledger closes
  exactly.
- `Mx` and the residual moment `Mzr` are not checked against reference data.

# Drivetrain and brake systems

Modules for the research-grade vehicle model: a clutch, a synchro-less gearbox, differentials, a
centre coupling, compliant half-shafts, a brake system with fade, and three driver-assist
controllers. They live beside the existing `vehicle.driveline` and `vehicle.brakes`, which keep
serving the standalone model unchanged. Herbie supplies the engine map, the motor, the battery and
the thermal lump (`herbie.engine`, `herbie.motors`, `herbie.battery`, `herbie.thermal`,
`herbie.mechanics`).

| Module | Prefix | Contents |
|---|---|---|
| `libraries/vehicle-sim/src/vehicle/drivetrain.flow` | `dtr` | Clutch, gearbox, final drive, axles, half-shafts, combustion and electric source. |
| `libraries/vehicle-sim/src/vehicle/diffs.flow` | `dif` | Open, clutch-pack LSD, Torsen style, locked, centre coupling. Pure torque split functions. |
| `libraries/vehicle-sim/src/vehicle/torquemap.flow` | `tq` | The engine adapter records and the default Herbie engine. |
| `libraries/vehicle-sim/src/vehicle/brakesys.flow` | `bks` | Pressure lag, pad friction versus temperature, disc heat, ABS, TCS, ESC. |
| `libraries/vehicle-sim/src/vehicle/drivetrainrig.flow` | `dtrRig` | A four-wheel bench used by the tests. |

Tests: `tests/vehicle/test_dif_split`, `test_dtr_clutch`, `test_dtr_gearbox`, `test_dtr_shaft`,
`test_dtr_awd`, `test_dtr_energy`, `test_dtr_electric`, `test_bks_basic`, `test_bks_control`.

## Interface

Wheel order is 0 front left, 1 front right, 2 rear left, 3 rear right. Wheel torque is positive
when it drives the car forward. Speeds are rad/s. Yaw rate is about +Y, so positive turns left, and
steer is positive to the left. Reverse is not modelled.

    dtrInit(p, gear, speed, wheelRadius, soc) -> DtrState
    dtrStep(p, s, u: DtrInput, dt) -> DtrOut
    dtrStepWithTorque(p, s, u, tq: TqOut, dt) -> DtrOut      # caller supplies the engine record
    dtrStoredEnergy(p, s), dtrElasticEnergy(p, s) -> joules
    bksInit(p, ambient) -> BksState
    bksStep(p, s, i: BksIn, dt) -> BksOut

`DtrInput` holds `throttle`, `clutchPedal` (-1 selects the automatic clutch, otherwise 0 engaged to
1 released), `gearRequest` (-1 automatic, 0 neutral, n a gear), `regen`, `torqueCut` (from the
traction control), `ambient` and the four wheel speeds `w0` to `w3`.

`DtrOut` holds the next state and:

- `t0` to `t3`: wheel torque from the half-shaft, N m. The parent adds it to the wheel equation
  `I dw/dt = t - R Fx - Tbrake`.
- `d0` to `d3`: slope of that torque against the wheel speed, `-(c + k dt / 2)` N m s/rad, for an
  implicit wheel update.
- `rpm`, `engineTorque`, `enginePower`, `gear`, `clutchSlip`, `clutchTorque`, `locked`.
- `fuelRate` (kg/s), `fuelPower` (chemical W), `soc`, `batteryPower` (terminal W, positive on
  discharge), `batteryCurrent`, `batteryHeat`, `motorPower` (electrical), `motorLoss`.
- Power ledger in W, all averaged over the step: `clutchLoss`, `gearLoss`, `diffLoss` (includes the
  centre coupling), `couplingLoss`, `shaftLoss`, `wheelPower` (sum of `t_i w_i`),
  `engineFrictionPower`, plus `storedRate` and `elasticRate`, and `shiftEnergy` in joules.

`dtrStep` sub-steps internally. A step longer than `maxSubstep` (0.25 ms) is split, with the wheel
speeds and the engine record held over the step and the torques and powers averaged.

`bksStep` takes the pedal, the vehicle speed, the four wheel speeds and slip ratios, the yaw rate,
the steer angle and three enable flags. It returns four brake torque magnitudes `t0` to `t3` (the
caller applies each against the wheel rotation and never reverses a stopped wheel), the heat per
disc, the pad friction coefficients, the flags `absActive`, `tcsActive`, `escActive`, the ESC
wheel, an `engineCut` in 0 to 0.9 to feed `DtrInput.torqueCut`, and the dissipated power.

## Equations

Sources are given where an equation comes from a text. Equations marked "derived" were worked out
for this module and the derivation is short enough to follow in the code comments.

### Driveline states

    engine           Je dwe/dt = Te - Tc
    input shaft      Ji dwi/dt = Tc - Tg,           wi = R Wp while a gear is engaged
    gear mesh        Tout = e R Tg,                 e = eta if Tg wi >= 0, else 1/eta
    propeller        Jp dWp/dt = Tout - Tf - Tr,    Wp = s Wf + (1 - s) Wr
    centre coupling  Tf = s T' - Tb,  Tr = (1 - s) T' + Tb,
                     Tb = Tmax tanh(dW / s0) + cv dW,  dW = Wf - Wr
    axle mean        2 Id dW/dt = ed Tin - Ts1 - Ts2
    axle difference  Id dD/dt = (t1 - t2) - (Ts1 - Ts2),  side gear speeds W +- D/2
    half-shaft       Ts = k th + c (wd - w),  dth/dt = wd - w

`T' = Tout - Jp dWp/dt` is the torque available to the centre coupling. Substituting the kinematic
constraints gives a two by two linear system for the front and rear axle accelerations. It is
solved in closed form every substep for both clutch states. This is derived. The power
conservation of the coupling follows from `Wp = s Wf + (1 - s) Wr`: the coupling dissipates
`Tb (Wf - Wr)`. The efficiency `e` takes its sign from the previous substep. Gear and differential
efficiencies follow the usual two-direction convention for geared power flow (Wong, Theory of
Ground Vehicles, power train efficiency, and `herbie.mechanics.gearOutputTorque`).

### Clutch

The torque capacity is `Tcap = mu n rm F`, the product of friction coefficient, number of friction
surfaces, mean radius and clamp load (Gillespie, Fundamentals of Vehicle Dynamics, ch. 2, on
driveline torque transfer; Kelly and Wong for the dry friction clutch). The module takes `Tcap`
as a parameter. It is `creep + (Tmax - creep) * engage` with the automatic clutch, where `engage`
follows the engine speed from `engageRpmStart` over `engageRpmSpan` and ramps over `clutchRampTime`
after a shift. A manual pedal gives `Tmax (1 - pedal)`.

While slipping, `Tc = Tcap clamp(slip / s0, -1, 1)` with `s0 = 0.5 rad/s`. This is a regularised
Coulomb law. There is no Stribeck term. The clutch locks when `|slip| < 0.5 rad/s` and the torque
needed to hold it is below `0.9 Tcap`. It releases when that torque exceeds `Tcap`. The 0.9 margin
is the hysteresis that prevents chatter. While locked the engine follows the propeller shaft and
the required torque is `Tc = Te - Je R ap`.

### Gearbox without synchros

A shift disengages the gear for `shiftTime` (0.25 s) with the clutch open and the throttle cut. The
input shaft inertia joins the engine during that time. At re-engagement the input shaft, which
turned with the engine, is forced to `R Wp`. The speed mismatch must be matched before the gear
goes in, and the clutch slip does that after engagement. The energy `1/2 Ji (we - R Wp)^2` is
reported as `shiftEnergy`. The carrier side is treated as heavy, so its speed does not change in
the impulse.

Automatic shifting uses the kinematic engine speed of the current gear, `Wp R`. Up at 6500 rpm.
Down below 2200 rpm if the lower gear would stay under 92 percent of the upshift speed. Engine
speed is not used because a slipping clutch or a speed that dropped during a shift triggered
repeated shifts in an earlier version.

### Differentials (`vehicle.diffs`)

`difSplit(p, tc, w1, w2)` splits the carrier torque `tc` (after the efficiency loss) into `t1 + t2
= tc` with `d = w1 - w2`.

- Open: `t1 = t2 = tc / 2`.
- Clutch-pack LSD: `Tl = Tpre + K |T|` with `K = n mu rm / (2 rp tan a)`, where `a` is the power
  ramp angle for `T >= 0` and the coast ramp angle otherwise. The axial force is
  `Fa = |T| / (2 rp tan a)` from two ramps at radius `rp`, and the pack carries `n mu rm Fa`. The
  output difference is `Tl tanh(d / s0)`. Derived. Milliken and Milliken (Race Car Vehicle Dynamics)
  and Wong (Theory of Ground Vehicles) describe ramps and clutch packs in words and without these
  symbols.
- Torsen style: the split is `r : 1` in favour of the slower side with `r = 1 + (TBR - 1) tanh(|d| /
  s0)`. TBR is the torque bias ratio as manufacturers define it. The split formula is an
  assumption: it is the boundary case where the faster side has the lower traction. A real Torsen
  bias depends on the torque of the low-traction wheel, which this function does not see.
- Locked: `Tl = cL d` with `cL = 300 N m s/rad`. The equal-speed constraint is a stiff damper.

The centre coupling is `Tb = Tmax tanh(d / s0) + cv d` in `difCoupling`, a clutch-type torque limit
with a viscous part.

### Half-shafts

`k = 6000 N m/rad` and `c = 25 N m s/rad` per half-shaft. A solid steel shaft 25 mm in diameter and
0.6 m long gives `G J / L = 5.1 kN m/rad`, so `k` is of the right size. The damping value is an
assumption.

### Brakes (`vehicle.brakesys`)

    disc torque    T = 2 mu p A r_eff          (Limpert, Brake Design and Safety; Gillespie ch. 3)
    line pressure  dp/dt = (p_cmd - p) / tau,  tau = 0.04 s
    pad friction   mu = mu0 g(T) (1 - dmax d)
    g(T)           1 - 0.2 ((150 - T) / 130)^2 below 150 C,  1 from 150 C to 350 C,
                   1 - 0.45 smoothstep((T - 350) / 300) above 350 C
    fade memory    dd/dt = ku max(0, (T - 350) / 100) (1 - d) - kd d  for T < 350 C
    disc heat      herbie.thermal lump, h = h0 (1 + 0.04 v)

The shape of `g(T)` (a cold dip, a plateau, a fall with temperature) follows the usual description
of organic pad behaviour. All its numbers, and the memory rates `ku = 0.002/s` and `kd = 0.0005/s`,
are assumptions chosen to match the 350 C onset and 0.55 minimum of `vehicle.brakes`.

ABS. A proportional plus integral controller on the slip ratio `lam = -kappa` about the target
`0.12`. The integral state `m` moves at `500 (0.12 - lam)` per second, limited to +8 and -25 per
second. The first version applied the gain per step, so the integral gain scaled as 1/dt and the
stop distance moved with the step size; it is now per second. The brake torque is scaled by `m + 3.2 (0.12 - lam)`, clamped to [0, 1], so the proportional
term acts at once. The first version of this module was a three-phase rule cycle (release above 0.15,
apply below 0.09, hold between, after the cycle described in the Bosch Automotive Handbook and
Burckhardt, Fahrwerktechnik: Radschlupf-Regelsysteme). On the full vehicle with the earlier wheel solve the rule cycle stopped the car in about 52 m from 100 km/h and the PI form in 43.8 m, so the PI form replaced it (that comparison was not repeated after the wheel solve changed). The gains were set by a short search on that stop and are not an independent validation. Inactive below 3 m/s.

TCS. A driven wheel with slip above 0.12 gets brake torque `4000 (kappa - 0.12)` N m up to 600 N m.
The engine cut is `(kappa_max - 0.10) / 0.10` up to 0.9.

ESC. Reference yaw rate `r_ref = v d / (L + K v^2)` with `K` the understeer gradient (Gillespie
ch. 6). The error is compared with a 0.05 rad/s deadband. Oversteer brakes the outer front wheel.
Understeer brakes the inner rear wheel (van Zanten, "Bosch ESP Systems: 5 Years of Experience",
SAE 2000-01-1633). Brake torque is `4000 (|e| - 0.05)` N m up to 1500 N m. Active above 5 m/s.

## Parameters

Units are SI. "Preset" means the value matches `vehicle.presets`. "Assumption" means a typical
figure with no specific source.

| Parameter | Value | Unit | Source |
|---|---|---|---|
| Gear ratios 1 to 6 | 3.6, 2.2, 1.5, 1.14, 0.9, 0.75 | | Preset |
| Final drive | 3.9 | | Preset |
| Electric ratio | 6.0 | | Preset |
| Gearbox efficiency | 0.96 | | Assumption, near the 0.92 overall of the preset |
| Differential efficiency | 0.97 (Torsen 0.95) | | Assumption |
| Engine map, crank inertia 0.18, friction 12 + 0.03 w, LHV 43e6, efficiency 0.32 | | | Preset |
| Idle, redline, upshift, downshift | 900, 7200, 6500, 2200 | rpm | Preset |
| Shift time | 0.25 | s | Preset |
| Input shaft inertia `Ji` | 0.02 | kg m^2 | Assumption |
| Propeller and carrier inertia `Jp` | 0.05 | kg m^2 | Assumption |
| Side gear and half-shaft inertia `Id` | 0.05 | kg m^2 | Assumption |
| Clutch capacity | 450 | N m | Preset |
| Creep torque | 15 | N m | Preset |
| Engage ramp | 1100 rpm over 1300 rpm, 0.25 s | | Assumption, Preset for the rpm window |
| Half-shaft stiffness, damping | 6000, 25 | N m/rad, N m s/rad | Torsion formula, assumption |
| Centre coupling `Tmax`, `s0`, `cv` | 400, 2, 5 | N m, rad/s, N m s/rad | Assumption |
| LSD preload, ramps, n, mu, rm, rp | 60, 45 and 70 deg, 6, 0.12, 0.06, 0.05 | N m, m | Assumption |
| Torsen TBR | 3.0 | | Assumption |
| Front caliper area, effective radius | 0.00251, 0.14 | m^2, m | Assumption, gives 3160 N m at 100 bar |
| Rear caliper area, effective radius | 0.00093, 0.12 | m^2, m | Assumption, gives 1004 N m |
| Pad mu0 | 0.45 | | Assumption |
| Disc lump | 8 kg, 460 J/kg/K, 40 W/m^2/K, 0.25 m^2 | | Preset |
| ABS | target slip 0.12, integral rate limits 25 and 8 per s, proportional gain 3.2 | | Assumption |
| ESC `K`, deadband | 0.0023 rad/(m/s^2), 0.05 rad/s | | Assumption |

## Engine adapter

The drivetrain asks an engine for one record and receives one record (`vehicle.torquemap`).

    TqIn  { crankSpeed: rad/s, throttle: 0..1, crankAngle: rad, dt: s }
    TqOut { torque: N m, grossTorque: N m, frictionTorque: N m, inertia: kg m^2,
            fuelRate: kg/s, fuelPower: W, frictionPower: W }

`torque` is the net torque that accelerates the crank, positive when the engine drives forward.
`inertia` is the rotating inertia the engine presents on the crank (crank, flywheel, pulley).
`fuelPower` is chemical power, the fuel mass rate times the lower heating value. `frictionPower`
is the friction torque times the crank speed.

The default implementation `tqEvaluate(TqEngine, TqIn)` calls `herbie.engine.mappedEngineStep` with
a zero time step and a zero load. Only the torque map, the friction and the fuel model are used. The
drivetrain integrates the crank speed itself, because the clutch torque couples to it.

A crank-resolved engine plugs in by computing a `TqOut` from its own state and calling
`dtrStepWithTorque(p, s, u, tq, dt)`. It reads its crank speed from `s.engineSpeed` and the crank
angle from its own state. It returns the instantaneous torque for the step in `torque`. The record
is held constant across the substeps of one call, so the engine should supply the torque averaged
over the step. If its own crank inertia differs from the Herbie value it reports that in `inertia`.
The idle governor and rev limiter live in `dtrStep`. A crank-resolved engine
that has its own governor passes the throttle through unchanged and calls `dtrStepWithTorque`.

## Validation

Every row is a printed result from the named test on this commit. The tolerance is what the test
asserts. Closed forms are derived in the test header.

| Subsystem | Quantity | Reference | Model | Error | Tolerance |
|---|---|---|---|---|---|
| Clutch | Final wheel speed after engagement, dt 1 ms | momentum 6.34049 rad/s | 6.34018 | -0.005 % | 0.3 % |
| Clutch | Final wheel speed, dt 0.25 ms | 6.34049 | 6.32981 | -0.17 % | 0.3 % |
| Clutch | Energy dissipated, dt 1 ms | 1/2 Jred we0^2 = 5696.4 J | 5798.4 J | +1.79 % | 3 % |
| Clutch | Energy dissipated, dt 0.25 ms | 5696.4 J | 5749.7 J | +0.93 % | 1 % |
| Clutch | Lock events, last event time | few, early | 3 events, last at 0.112 s | | at most 4, under 1 s |
| Gearbox | Wheel torque sum against `Te R eg ed`, gears 1 to 6 | product | | -0.17, -0.069, -0.033, -0.019, -0.012, -0.009 % | 0.5 % |
| Gearbox | Shift duration | 0.25 s | 0.250 s | 0.000 s | 2.5 ms |
| Gearbox | Engine rpm at shift trigger | 6500 | | 0.014 % | 3 % |
| Differentials | Open split | 400 and 400 N m | exact | 0 | 1e-9 |
| Differentials | `t1 + t2 - tc` for four kinds, seven speed differences | 0 | | 0 | 1e-9 |
| Differentials | LSD power locking torque, 800 N m | 405.5987 N m | 405.5987 | 0 | 1e-6 relative |
| Differentials | LSD coast locking torque | 185.8000 | 185.8000 | 0 | 1e-6 relative |
| Differentials | Torsen torque ratio at large speed difference | 3.0 | 3.000000 | 0 | 1e-6 |
| Differentials | Loss at all speed differences | at least 0 | 0 | | 1e-9 |
| Half-shaft | Damped frequency, dt 0.5 ms | 42.2979 rad/s | 42.2980 | +0.0002 % | 0.5 % |
| Half-shaft | Damped frequency, dt 0.125 ms | 42.2979 | 42.3020 | +0.010 % | 0.5 % |
| Half-shaft | Decay rate `zeta wn`, dt 0.5 ms | 3.757 /s (zeta 0.0885) | 3.485 | -7.2 % | falls with dt |
| Half-shaft | Decay rate, dt 0.125 ms | 3.757 | 3.657 | -2.7 % | 4 % |
| Half-shaft | Energy lost against elastic energy drop, dt 0.125 ms | | | -2.5 % | |
| AWD | Front torque share, equal axle speeds | 0.400 | 0.400001 | 0.0003 % | 0.004 absolute |
| AWD | Total wheel torque | 1198.454 N m | 1198.458 | 0.0003 % | 0.4 % |
| AWD | Front share with the rear axle 5 % faster | (0.4 T' - Tb) / T' = 0.648964 | 0.648965 | 1e-6 | 0.006 absolute |
| Whole driveline | Energy closure, AWD full-throttle launch, 6 s, 590 kJ, dt 1 ms | 0 residual | 2392 J | 0.41 % of engine work | 1 % |
| Whole driveline | Wheel speed at 2 s against a 0.125 ms run, dt 2, 1, 0.5 ms | | | 0.193, 0.095, 0.044 % | first order |
| Whole driveline | Determinism, two runs | bit-identical | identical | 0 | exact |
| Electric | Energy closure, 4 s drive and 3 s regeneration, dt 1 ms | 0 | -60 J | -0.014 % of flows | 1 % |
| Electric | Peak terminal power, regeneration power, SOC | | 82.5 kW, -21.3 kW, SOC rises 0.8978 to 0.8984 | | |
| Brakes | Fade factor at 250, 500, 650, 20 C | 1, 0.775, 0.55, 0.8 | exact | 0 | 1e-9 |
| Brakes | Static disc torque front, rear | 3162.6, 1004.4 N m | 3160.9, 1003.9 | -0.05 % | 0.2 % |
| Brakes | Pressure fraction at t = tau | 0.632121 | 0.632121 | 0 | 1e-6 |
| Brakes | Energy ledger of the disc, 20 s | 0 | | -0.0004 % | 1 % |
| Brakes | Fade damage after 600 s at 500 C | 0.83470 | 0.83468 | -0.002 % | 1 % |
| Brakes | Damage after 600 s recovery | 0.618346 | 0.618345 | 0 | 1 % |
| ABS | Stopping distance 27.78 to 3 m/s, one braked wheel, synthetic tire | ideal 38.89 m at mu 1.0 | 39.61 m (+1.9 %); locked wheel 49.29 m (+26.8 %) | | within 6 %, under 0.9 of locked |
| ABS | Mean slip ratio, target 0.12 | 0.12 | 0.120, maximum 0.120 | | 0.06 to 0.16 |
| ABS | Distance at the full and the half step | | 39.61, 39.62 m | 0.015 % | 1 % |
| TCS | Peak slip of a spinning driven wheel | | 43.3 off, 0.145 on | | under half of off |
| ESC | Wheel chosen in six cases | 1, 2, 0, 3, none, none | same | | exact |

Two measured numbers that were not compared with a reference: with no tire limit the rear-drive
bench (1500 kg, full throttle, automatic gears) reaches 100 km/h in 7.34 s, and uses 0.115 kg of
fuel in 12 s. The existing standalone model gives 7.99 s with a tire limit. They are different
setups and the 7.34 s is a sanity figure.

## Limits

- The energy ledger uses start-of-substep powers against end-of-substep stored energy. Closure
  error is first order in the step. The 0.41 % closure at 1 ms halves with the step.
- The semi-implicit half-shaft update adds a numerical anti-damping of about `wn dt / 2` to the
  damping ratio. Lightly damped modes, such as the 6.7 Hz shuffle mode here with `zeta = 0.088`,
  decay too slowly by 7 percent at 0.5 ms and 3 percent at 0.125 ms.
- The shift engagement impulse treats the carrier side as heavy. The momentum the carrier gives to
  the input shaft is not subtracted from its stored energy, about `Ji dw R Wp`, 100 J per shift at
  most, which is under 0.02 percent of the launch energy.
- The gear and differential efficiency flips sign with the power flow, with the sign taken from the
  previous substep. Near zero torque the torque changes by the ratio `1/eta^2` between substeps.
- The clutch is regularised Coulomb friction with a locking rule. It has no Stribeck effect, no
  clutch thermal model and no torsional damper.
- No reverse gear, no torque converter, no dual clutch. The engine cannot stall in the model because
  the automatic clutch opens at low rpm, but a manual pedal held down at standstill stalls it.
- The Torsen split is always at the maximum bias ratio once the speed difference exceeds `s0`. The
  LSD has one clutch pack between the two side gears.
- Half-shaft inertia `Id` is large for numerical conditioning. The side gear mode at about 80 Hz is
  stiff. Keep dt at or below 2 ms.
- The electric motor is a DC motor with an ideal converter and no field weakening, as in the
  existing model.
- All brake, ABS, TCS and ESC parameters are assumptions. The ABS was tested on a single-wheel rig
  with a synthetic tire. The full vehicle has not run it. The ESC test checks which wheel it chooses
  and the torque formula. It makes no claim about closed-loop stability.
- All brake heat goes to the disc. There is no heat flow to the pad, the caliper or the wheel.
- The torque record from a crank-resolved engine is held across the substeps of one call.

## Reproduce

    tools/run_vehicle_tests.sh dif
    tools/run_vehicle_tests.sh dtr
    tools/run_vehicle_tests.sh bks
    tools/check_names.sh

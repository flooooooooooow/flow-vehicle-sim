# Thermal management and electric powertrain

A thermal network solver, vehicle thermal systems, a battery pack, a permanent magnet drive and a standalone
drive cycle, written in Flow. The code is in `libraries/vehicle-sim/src/thermal` and `libraries/vehicle-sim/src/electric`, the tests in `tests/thermal`
and `tests/electric`, the examples in `examples/thermal`. Nothing here is a safety case, and no model is validated
against a real vehicle. Every parameter is an assumption unless a source is named.

## Layout

| Module | Prefix | Contents |
|---|---|---|
| `thermal.tnet` | `tn_` | Lumped network, backward Euler with Newton. Linear, radiation and advective links, boundary nodes. |
| `thermal.tcorr` | `tc_` | Air properties, film coefficients, Walther oil viscosity, small helpers. |
| `thermal.hx` | `hx_` | NTU relations, radiator link, pump, thermostat, fan relay, flow split, intercooler outlet. |
| `thermal.engcool` | `ec_` | Engine coolant loop, heater core, oil circuit, heat split, friction scale from oil temperature. |
| `thermal.brake` | `bt_` | Disc and pad network, heat partition, fade. |
| `thermal.tire` | `tt_` | Tire tread, carcass and gas network, grip scale. |
| `thermal.cabin` | `cb_` | Cabin air and interior, solar load, A/C and heater power, blower. |
| `electric.cell` | `cell_` | 2-RC cell, OCV, Arrhenius resistances, hysteresis, Bernardi heat. |
| `electric.pack` | `pk_` | Series-parallel pack, variation, cooling plate, current limits. |
| `electric.est` | `ekf_`, `soh_` | Extended Kalman filter for SOC, capacity SOH. |
| `electric.ageing` | `ag_` | Empirical capacity fade. |
| `electric.pmsm` | `pm_` | dq machine, MTPA, field weakening, saturation, losses. |
| `electric.inverter` | `inv_` | Average loss model and a switching resolved model with dead time. |
| `electric.foc` | `foc_`, `dp_` | Current PI loops and a time domain drive plant with energy accumulators. |
| `electric.drive` | `el_` | Drive operating point, limits, derating, motor thermal network. |
| `electric.cycle` | `dc_` | Drive cycle with thermal state and energy ledgers. |
| `electric.rng` | `rn_` | Seeded generator for variation and sensor noise. |

All Flow modules share one C namespace. `tools/run_thermal_tests.sh` checks that no function or struct name in
these two trees collides with any name in `src` or `third_party`. `flow.toml` gained two `[paths]` lines for
`thermal` and `electric`.

## Integration interface

Functions marked pure depend only on their arguments. The others change a state struct through a pointer and
take no hidden inputs. Temperatures are kelvin, powers watts, torque N m, speed rad/s.

| Need | Function | Notes |
|---|---|---|
| Pack terminal limits and thermal derating | `pk_limits(pack, params) -> PkLim` | `iDis`, `iChg`, `pDis`, `pChg` and the derating factors. Reads cell state and module temperature. |
| Current for a power request | `pk_current_for_power(pack, params, p_watts)` | Positive is discharge. |
| Advance the pack | `pk_step(pack, params, i, dt, coolant_in, coolant_g, ambient) -> PkOut` | `coolantOut` and `coolantHeat` give heat to the coolant. |
| Motor torque limit at a speed | `el_torque_limit(p, wm, vdc, tw, tm, tinv)` | Pure. Shaft torque after losses and thermal derating. |
| Regeneration limit | `el_regen_limit(p, wm, vdc, tw, tm, tinv, p_battery_max)` | Pure. |
| Drive efficiency and losses | `el_drive(p, t_shaft, wm, vdc, tw, tm) -> ElDrive` | Pure. DC power, copper, iron, mechanical and inverter loss, `eta`. |
| Heat rejected to each component | `el_therm_step(...)`, `el_heat_to_coolant`, `pk_step` (`heat`, `coolantHeat`), `ec_step` (`radDuty`, `heaterDuty`), `bt_step`, `tt_step` | Each model owns a network. Read temperatures with the `*_temp` getters. |
| Auxiliary power draw | `cb_step(...) -> CbOutputs.auxPower`, `ec_fan_power` | Compressor, blower, PTC heater, radiator fan. |
| Oil viscosity into engine friction | `ec_friction_scale(params, oil_temperature)` | Pure. Multiply the engine friction torque by it. |
| Engine heat split | `ec_heat_split(params, fuel_power, brake_power) -> EcHeat` | Pure. The parts sum to the fuel power. |
| Tire thermal hook | `tt_step(state, params, slip_power, roll_power, speed, road_t, ambient, dt)`, `tt_grip_scale(params, tread_t)` | `slip_power = Fx (w R - vx) - Fy vy`. |
| Brake disc temperature | `bt_step(state, params, power, speed, omega, ambient, dt)`, `bt_fade(params, t)` | `power` is friction power on one disc. |

A state struct that holds a network owns heap storage. Call the matching `*_free` when done, and use `tn_clone`
for an independent copy. A step is deterministic.

## Models and sources

**Network.** For each free node `C dT/dt = S - (heat leaving by links) + (heat entering by links)` with every link
flow taken at the new temperatures. Backward Euler is first order and A-stable (Incropera, Bergman and Lavine,
section 5.9). Radiation links `R (Ta^4 - Tb^4)` are solved by Newton iteration. The advective link `G (Ta - Tb)`
acts on the downstream node only, so a loop with balanced flows conserves energy exactly. The discrete balance
`sum C dT = dt (sum S - boundary flow)` holds to solver tolerance for any step.

**Engine cooling.** Radiator by the effectiveness-NTU method with the cross flow relation of Incropera
Table 11.3. The radiator is placed in the network as a link with conductance
`mc x / (1 - x)`, `x = eps Cmin / mc`, which reproduces `eps Cmin (T_in - T_air)` at steady state. Pump flow
follows `Q = n sqrt(a / (b + K))`, so the affinity laws hold. The wax thermostat is a linear lift between 82 and 95 C
with a first order lag. Heat split follows the energy balance of Heywood, chapter 12. The exhaust and ambient fractions,
oil share and head share are assumptions. Oil viscosity uses the Walther equation of ASTM D341 through two assumed
anchor points (54 mm^2/s at 40 C, 10 mm^2/s at 100 C). The friction exponent 0.4 is an assumption.

**Brakes.** Friction power splits by thermal effusivity (Carslaw and Jaeger, Chichinadze, Limpert). Film coefficient
from a rotating disc and the vehicle speed in quadrature. The rotating disc coefficients are recalled from the
literature and not checked against the original paper.

**Tires.** Three node network. Tread share of sliding heat is the effusivity ratio. Grip multiplier is a generic
Gaussian in tread temperature (assumption).

**Cabin.** Air and interior nodes, shell conductance, ventilation, solar load. A/C compressor power is `q / COP` with
`COP = 0.35 T_evap / (T_cond - T_evap)`, `T_evap` 278.15 K, `T_cond` ambient plus 15 K. The result is a COP of 2.16 at 35 C.

**Cell.** Plett, Battery Management Systems vol 1, for the 2-RC circuit with exact discretization. The OCV curve and
the entropic coefficient are rounded typical NMC shapes and do not come from a datasheet. Heat is the dissipated form
`I^2 R0 + v1^2/R1 + v2^2/R2` plus the entropic term `-I T dU/dT` (Bernardi, Pawlikowski and Newman 1985). The
circuit form of `I (U - V)` includes power that charges the RC capacitors, which is stored and not heat.

**Pack.** Parallel groups solve `V_g = E_g - I R_g` exactly for unequal cells. Cell to cell spread is drawn with 1 percent
capacity, 4 percent resistance and 0.3 percent SOC sigma (assumed). Cells in one module share a thermal node, so
temperature gradients inside a module are not resolved. Derating maps are assumptions typical of a BMS and are given in
the header of `libraries/vehicle-sim/src/electric/pack.flow`.

**Estimators.** EKF on `[z, v1, v2]` after Plett (2004). Process noise was set once and not tuned per case.

**Ageing.** This is an empirical model. The functional form is the one Wang et al. (2011) fit to graphite and LiFePO4
cells: `Q_loss = B exp(-(Ea - alpha C)/(Rg T)) Ah^z`. The cells here are NMC. `B` is chosen so that 20 percent is lost after
1500 full cycles at 25 C and 1 C, which is a stated life target and not a measurement. Use it for trends in temperature
and C-rate. Do not use it to predict life.

**Machine.** Amplitude invariant dq model after Krause et al., chapter 5. `T = 1.5 p (psi_d i_q - psi_q i_d)`.
Optional saturation with `atan` flux curves, no cross saturation. Iron loss `(kh we + ke we^2) psi_s^2`, a Bertotti
style separation with coefficients scaled so that iron loss is about 1 kW at base speed and peak torque. The shape of the
efficiency map depends on that choice. Magnet flux falls 0.11 percent per kelvin and copper resistance rises 0.393 percent per
kelvin.

**Inverter.** Conduction loss closed forms of Casanellas (1994), also in Holmes and Lipo and in Mohan. The test integrates
the duty and current waveforms numerically and compares. The switching resolved model inserts the dead time at every edge and
accumulates conduction and switching loss for each carrier period.

## Validation

All figures come from `tools/run_thermal_tests.sh` on this commit. A test fails if its quantity leaves the stated band.
A reference marked "closed form" is an analytic result. "Numerical" means an independent calculation inside the test.

| Test | Quantity | Reference | Measured | Band |
|---|---|---|---|---|
| tnet | RC cooling, dt = tau/100, error at t = tau | closed form | 0.183 K, ratio 2.0 on halving dt | first order |
| tnet | Two node steady state | closed form | exact to 1e-9 K | 1e-9 |
| tnet | Pin fin base heat rate, 20 cells | Incropera eq 3.72 and 3.77, 3.7156 W | error 0.0026 W (0.07 percent), ratio 4.0 against 10 cells | 0.2 percent |
| tnet | Pin fin tip temperature, 20 cells | closed form | 0.0086 K | 0.02 K |
| tnet | Energy balance, radiation and sources | by construction of the discrete scheme | residual 8e-10 J | 1e-6 relative |
| tnet | Stiff network, step 10 s over 1e-4 s time constant | closed form | 0.022 K off | 0.15 K |
| tnet | Radiation cooling | 1/T^3 closed form | 0.018 K at dt 0.05 s | 0.5 K |
| tnet | Advective tank, closed loop energy | closed form | 0.028 K, loop residual 1e-9 J | 0.05 K |
| hx | Cross flow fit against 200 x 200 cell solution | numerical | 0.8, 0.3, 0.15 percent at three points | 2 percent |
| hx | Cross flow fit against parallel flow limit | ordering | dips 3.1 percent below at NTU 0.2 | 5 percent |
| hx | Equivalent link reproduces `eps Cmin dT` | NTU | exact | 1e-6 W |
| tcorr | Air viscosity and conductivity | Incropera Table A.4 | within 1 percent and 1.5 percent | as stated |
| engcool | Engine energy balance, 1 h | fuel = work + exhaust + ambient + stored + rejected | residual 1e-5 J | 1e-6 relative |
| engcool | Time to thermostat opening | lumped C dT / Q | 124.6 s, ratio 0.83 | 0.5 to 1.3 |
| engcool | Steady heat out against heat in | balance | equal to 1e-7 | 2 percent |
| brake | Temperature rise in a stop from 100 km/h | adiabatic limit 48.52 K | 48.49 K | 90 to 100 percent |
| brake | Energy balance | by construction | 1e-9 J | 1e-6 relative |
| cell | 60 s pulse | closed form | 8e-15 V | 1 mV |
| cell | Energy: chemical minus terminal | dissipation plus RC storage | residual 4e-11 J | 0.5 percent |
| cell | Arrhenius ratio at -10 C | exp(...) = 2.4896 | exact | 1e-9 |
| pack | Heat balance | stored + coolant + ambient | 1e-8 J | 1e-6 relative |
| pack | Coolant rise | heat / (mdot cp) | 0.7841 K against 0.7843 K | 0.002 K |
| est | EKF SOC RMSE after 900 s, 20 percent initial error, 5 mV and 1 A noise, 0.5 A bias, 8 percent capacity mismatch | truth | 0.17 percent | 2 percent |
| est | Coulomb counting, same inputs | truth | 1.41 percent | less than twice EKF |
| est | Capacity SOH | true 0.92 | 0.9296 (error 0.0096) | 0.04 |
| ageing | Constant condition integration | closed form | equal to 9 digits | 1e-9 |
| pmsm | Torque formula | closed form | exact | 1e-9 |
| pmsm | MTPA id against analytic locus | Morimoto, Krause | 0.36 A worst of 4 points | 0.5 A |
| pmsm | Brute force angle scan at 250 A | analytic | 0.008 A | 0.05 A |
| pmsm | Voltage and current limits at 12 speeds | limit | never exceeded | 1e-9 |
| pmsm | Base speed | closed form 2687 rpm | torque at 0.97 base equals peak, at 1.15 base is 96.6 percent | 0.1 percent, below 99 percent |
| pmsm | Constant power region | flat | 100.8 and 102.5 kW at 2 and 3 times base | 15 percent |
| inverter | Conduction loss, 36 cases | waveform integral | 4e-11 relative | 1e-4 |
| inverter | Dead time voltage error | 4 vdc td fsw / pi = 8.913 V | 8.913 V | 2 percent |
| foc | Current rise time | 2.2 / alpha = 1.167 ms | 1.10 ms, no overshoot | 25 percent |
| foc | Energy residual, 3 s with regeneration | integrator | 4.7e-8 at 50 us, 1.6e-5 at 100 us | 1e-6 at 50 us |
| drive | Loss ledger, 24 points | identity | 4e-16 | 1e-9 |
| drive | Peak drive efficiency | plausibility only | 0.955 at 6500 rpm, 50 percent of the torque limit | 0.93 to 0.98 |
| cycle | Terminal energy against road load and loss terms | ledger | 1e-15 relative | 0.1 percent |
| cycle | Heat generated against stored and rejected | ledger | 2e-14 relative | 1e-6 |
| cycle | Charge throughput against SOC drop | coulomb | 7.399 Ah against 7.397 Ah | 1 percent |
| cycle | Pack power delivered against requested | tracking | 129 J of 10.4 MJ | reported |

The ledger closure of the drive cycle is nearly exact because every term comes from the same variables. It checks
the accounting of gear, regeneration, friction brakes and machine losses against the DC power. The independent
quantity is the pack tracking error in the last row.

The drive efficiency peak and shape are a result of the assumed iron loss, device data and machine parameters, so the map
shows the behaviour of the model and does not validate a motor.

## Drive cycle results

Standalone, backward facing, 1650 kg car, level road. The speed trace is WLTC-like and synthetic. It uses the WLTP class 3
phase durations and peak speeds. The shape is hand written. Its distance is 24.75 km, mean 49.5 km/h, peak 131.3 km/h, peak
acceleration 0.57 m/s^2 and peak deceleration 1.04 m/s^2. The official cycle is 23.27 km and 46.5 km/h with accelerations
near 1.5 m/s^2, so drive losses here are a little low.

| Scenario | Consumption | Range to 5 percent SOC | Final SOC | Peak cell module | Peak winding | Regenerated |
|---|---|---|---|---|---|---|
| 23 C, no HVAC | 117 Wh/km | 284 km | 0.826 | 23.5 C | 38.4 C | 0.29 kWh |
| 35 C, solar 800 W/m^2, A/C to 24 C | 145 Wh/km | 229 km | 0.808 | 35.4 C | 50.4 C | 0.18 kWh |
| -7 C, PTC heating to 22 C, pack at -7 C | 233 Wh/km | 140 km | 0.749 | -5 C | 22.3 C | 0 kWh |

Range is the distance times `(SOC0 - 0.05)` over the SOC used. In the cold run the pack derating blocks charging, so
regeneration is zero and friction brakes absorb 0.34 kWh. The current limit is active in 23 steps. There is no pack heater.

Energy ledger of the baseline, kWh: aero 1.252, rolling 1.001, gear 0.094, iron 0.189, mechanical 0.072, inverter 0.062,
copper 0.029, auxiliary 0.200, net battery energy 2.899.

## Metrics and figures

`examples/thermal/elec_cycle_telemetry.flow` writes a CSV at 1 Hz (the model steps at 0.5 s). Schema:

| Column | Unit |
|---|---|
| `t_s` | s |
| `v_kmh` | km/h |
| `rpm` | motor speed |
| `shaft_torque_Nm` | N m |
| `p_dc_kW`, `p_aux_kW`, `p_term_kW` | drive DC power, auxiliary power, pack terminal power requested, kW |
| `i_pack_A`, `v_pack_V`, `soc` | pack current (discharge positive), voltage, mean SOC |
| `t_cell_max_C`, `t_cell_min_C`, `t_coolant_C`, `t_winding_C`, `t_magnet_C`, `t_inverter_C`, `t_cabin_C` | C |
| `p_cu_kW`, `p_fe_kW`, `p_mech_kW`, `p_inv_kW`, `p_gear_kW`, `p_fric_kW`, `p_pack_heat_kW` | loss powers, kW |
| `drive_eta` | drive efficiency, zero at rest |
| `limited` | 1 when a limit was active |

The other CSV files are `elec_effmap.csv`, `thermal_warmup.csv` and `thermal_brake.csv` in `docs/media`, with column
names in the first row. `examples/thermal/plot_thermal_electric.py` makes the figures with matplotlib.

![efficiency map](media/elec_effmap.png)
![warm-up](media/thermal_warmup.png)
![cycle](media/elec_cycle.png)
![brake fade](media/thermal_brake.png)

In the warm-up figure the thermostat opens at 125 s and then holds the jacket at 82 C with a lift of 0.05. The head settles near 115 C, which is
high for an aluminium head and follows from the assumed 55 percent head share and the film conductance. In the brake figure the
first stop heats the disc by 48 K. Ten stops from 120 to 30 km/h reach 542 C and a fade factor of 0.61. That scenario is chosen for
the example. It is not tuned to a number.

## Step cost

`nice -n 10 flow run examples/thermal/thermal_bench.flow`, Apple silicon, `clock()` resolution one microsecond.

| Call | Cost |
|---|---|
| `tn_step`, 10 nodes with radiation | 0.74 us |
| `ec_step`, 7 free nodes | 0.48 us |
| `bt_step` | 0.25 us |
| `pk_step`, 192 cells, 24 nodes | 28 us |
| `pk_limits` | 9.9 us |
| `pm_solve` | 10 us |
| `el_drive` | 34 us |
| `el_torque_limit` | 138 us |
| `inv_avg_loss` | a few ns, near the clock floor |
| FOC update and RK4 plant step | 0.23 us |
| `dc_step`, whole vehicle step | 506 us |

The full cycle (3600 steps) takes about 2 s of compute per scenario.

## Limits

- Quantities are lumped. Cells in a module share a temperature and the machine has four thermal nodes.
- Forward rotation only in the drive functions. Reverse is not handled.
- The machine has no cross saturation. Iron loss is a flux and frequency model with assumed coefficients.
- Inverter device data are fixed and do not depend on junction temperature. No DC link ripple or ESR loss.
- The cycle is quasi static for the machine. The current loops are tested separately in the time domain.
- No chiller and no pack heater. The A/C compressor model is a fixed fraction of the Carnot COP.
- The ageing model is empirical and its coefficients come from a different chemistry.
- The pump, radiator, thermostat and heat split parameters are assumptions. No engine data were used.
- Tire, brake and cabin models have no test against measured data.
- The cross flow NTU relation is a fit with up to 3.1 percent deviation at low NTU.
- The vehicle model in `libraries/vehicle-sim/src/vehicle` does not call these modules yet. Their interfaces are listed above.

## Compiler notes

No new compiler defect was found. Two known behaviours cost time: `else if` must be written `elif`, and `expect` is reserved.
Every test needs `flow.toml` path entries to resolve imports, as described in `docs/compiler-notes.md`.

## Reproduce

    tools/run_thermal_tests.sh                 # all tests and the name collision check
    tools/run_thermal_tests.sh pmsm            # name filter
    flow run examples/thermal/elec_effmap.flow > docs/media/elec_effmap.csv
    python3 examples/thermal/plot_thermal_electric.py

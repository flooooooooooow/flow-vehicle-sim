# Vehicle metrics

This page lists every metric the high-fidelity vehicle model produces, with its definition, unit, the
function that computes it and the command that regenerates it. The model is described in
[vehicle-simulation.md](vehicle-simulation.md). Each analysis has its own page with the equations, sources and
validation numbers.

Regenerate every CSV and figure:

    tools/run_metrics.sh              # all stages, about two minutes
    tools/run_metrics.sh handling     # one stage: curves, lap, handling, transient, performance, plots

The stages run `examples/vehicle/metrics_<stage>.flow` from the repository root. They write CSV files to
`docs/media/data/`, and `tools/plot_report.py` turns the CSV files into the PNG figures in `docs/media/`
(it needs python3 with matplotlib). The tests that check each metric against a reference are in
`tests/vehicle/` and run with `tools/run_vehicle_tests.sh`.

## Telemetry recorder

`vehicle.metrics.telemetry` writes one CSV row per sample at a stated rate. The lap example samples at 50 Hz:

    flow run examples/vehicle/metrics_lap.flow     # writes docs/media/data/lap_telemetry.csv

`telOpen(path, rateHz)` opens the file, `telStep` is called once per vehicle step (it integrates the energy
ledger and the fuel use and writes a row when a sample is due) and `telClose` returns the number of rows.
Numbers are written with nine significant digits. A row has 99 columns.

Sign conventions. World X is forward at the start, Y up and Z to the right. Yaw is positive to the left, roll
positive with the right side down and pitch positive nose up. Accelerations are kinematic values in the body
axes (no gravity term), lateral positive to the left. Wheel columns come in the order front left, front
right, rear left, rear right, each with the suffix fl, fr, rl or rr.

| Column | Unit | Meaning |
|---|---|---|
| `time_s` | s | Simulation time |
| `x_m` | m | Position, world X |
| `y_m` | m | Position, world Y (up) |
| `z_m` | m | Position, world Z (right) |
| `speed_ms` | m/s | Speed along the body forward axis |
| `ax_ms2` | m/s^2 | Longitudinal acceleration, body axis, no gravity term |
| `ay_ms2` | m/s^2 | Lateral acceleration, body axis, left positive |
| `az_ms2` | m/s^2 | Vertical acceleration, body axis, up positive |
| `yaw_rad` | rad | Heading angle, left positive |
| `roll_rad` | rad | Roll angle, right side down positive |
| `pitch_rad` | rad | Pitch angle, nose up positive |
| `yaw_rate_rads` | rad/s | Yaw rate about the body up axis |
| `roll_rate_rads` | rad/s | Roll rate about the body forward axis |
| `pitch_rate_rads` | rad/s | Pitch rate about the body right axis |
| `steer_wheel_rad` | rad | Steering wheel angle |
| `road_wheel_rad` | rad | Mean front road wheel angle from the linkage |
| `sideslip_rad` | rad | Sideslip angle of the centre of mass, left positive (ISO 8855) |
| `slip_ratio_fl` | 1 | Slip ratio, driving positive (FL) |
| `slip_angle_fl_rad` | rad | Slip angle, ISO 8855 (positive when the velocity points left of the wheel plane) (FL) |
| `camber_fl_rad` | rad | Inclination angle, ISO 8855 (top leans right positive) (FL) |
| `fz_fl_n` | N | Normal load (FL) |
| `fx_fl_n` | N | Longitudinal force, forward positive (FL) |
| `fy_fl_n` | N | Lateral force, left positive (FL) |
| `util_fl` | 1 | Friction limit utilisation sqrt((Fx/(mu_x Fz))^2 + (Fy/(mu_y Fz))^2) (FL) |
| `travel_fl_m` | m | Suspension travel, bump positive (FL) |
| `travel_rate_fl_ms` | m/s | Suspension velocity (FL) |
| `damper_force_fl_n` | N | Damper force at the wheel along the travel (FL) |
| `tire_surface_fl_c` | C | Tire surface temperature (FL) |
| `tire_carcass_fl_c` | C | Tire carcass temperature (FL) |
| `tire_pressure_fl_pa` | Pa | Tire inflation pressure, gauge (FL) |
| `brake_temp_fl_c` | C | Brake disc temperature (FL) |
| `wheel_speed_fl_rads` | rad/s | Wheel spin speed, forward positive (FL) |
| `slip_ratio_fr` | 1 | Slip ratio, driving positive (FR) |
| `slip_angle_fr_rad` | rad | Slip angle, ISO 8855 (positive when the velocity points left of the wheel plane) (FR) |
| `camber_fr_rad` | rad | Inclination angle, ISO 8855 (top leans right positive) (FR) |
| `fz_fr_n` | N | Normal load (FR) |
| `fx_fr_n` | N | Longitudinal force, forward positive (FR) |
| `fy_fr_n` | N | Lateral force, left positive (FR) |
| `util_fr` | 1 | Friction limit utilisation sqrt((Fx/(mu_x Fz))^2 + (Fy/(mu_y Fz))^2) (FR) |
| `travel_fr_m` | m | Suspension travel, bump positive (FR) |
| `travel_rate_fr_ms` | m/s | Suspension velocity (FR) |
| `damper_force_fr_n` | N | Damper force at the wheel along the travel (FR) |
| `tire_surface_fr_c` | C | Tire surface temperature (FR) |
| `tire_carcass_fr_c` | C | Tire carcass temperature (FR) |
| `tire_pressure_fr_pa` | Pa | Tire inflation pressure, gauge (FR) |
| `brake_temp_fr_c` | C | Brake disc temperature (FR) |
| `wheel_speed_fr_rads` | rad/s | Wheel spin speed, forward positive (FR) |
| `slip_ratio_rl` | 1 | Slip ratio, driving positive (RL) |
| `slip_angle_rl_rad` | rad | Slip angle, ISO 8855 (positive when the velocity points left of the wheel plane) (RL) |
| `camber_rl_rad` | rad | Inclination angle, ISO 8855 (top leans right positive) (RL) |
| `fz_rl_n` | N | Normal load (RL) |
| `fx_rl_n` | N | Longitudinal force, forward positive (RL) |
| `fy_rl_n` | N | Lateral force, left positive (RL) |
| `util_rl` | 1 | Friction limit utilisation sqrt((Fx/(mu_x Fz))^2 + (Fy/(mu_y Fz))^2) (RL) |
| `travel_rl_m` | m | Suspension travel, bump positive (RL) |
| `travel_rate_rl_ms` | m/s | Suspension velocity (RL) |
| `damper_force_rl_n` | N | Damper force at the wheel along the travel (RL) |
| `tire_surface_rl_c` | C | Tire surface temperature (RL) |
| `tire_carcass_rl_c` | C | Tire carcass temperature (RL) |
| `tire_pressure_rl_pa` | Pa | Tire inflation pressure, gauge (RL) |
| `brake_temp_rl_c` | C | Brake disc temperature (RL) |
| `wheel_speed_rl_rads` | rad/s | Wheel spin speed, forward positive (RL) |
| `slip_ratio_rr` | 1 | Slip ratio, driving positive (RR) |
| `slip_angle_rr_rad` | rad | Slip angle, ISO 8855 (positive when the velocity points left of the wheel plane) (RR) |
| `camber_rr_rad` | rad | Inclination angle, ISO 8855 (top leans right positive) (RR) |
| `fz_rr_n` | N | Normal load (RR) |
| `fx_rr_n` | N | Longitudinal force, forward positive (RR) |
| `fy_rr_n` | N | Lateral force, left positive (RR) |
| `util_rr` | 1 | Friction limit utilisation sqrt((Fx/(mu_x Fz))^2 + (Fy/(mu_y Fz))^2) (RR) |
| `travel_rr_m` | m | Suspension travel, bump positive (RR) |
| `travel_rate_rr_ms` | m/s | Suspension velocity (RR) |
| `damper_force_rr_n` | N | Damper force at the wheel along the travel (RR) |
| `tire_surface_rr_c` | C | Tire surface temperature (RR) |
| `tire_carcass_rr_c` | C | Tire carcass temperature (RR) |
| `tire_pressure_rr_pa` | Pa | Tire inflation pressure, gauge (RR) |
| `brake_temp_rr_c` | C | Brake disc temperature (RR) |
| `wheel_speed_rr_rads` | rad/s | Wheel spin speed, forward positive (RR) |
| `engine_rpm` | 1 | Engine (or motor) speed |
| `engine_torque_nm` | N m | Net engine torque at the crank |
| `engine_power_w` | W | Net engine power at the crank |
| `gear` | 1 | Gear (1 to 6; the electric car reports 1) |
| `clutch_slip_rads` | rad/s | Clutch slip speed |
| `throttle` | 1 | Throttle input |
| `brake_pedal` | 1 | Brake pedal input |
| `soc` | 1 | Battery state of charge (electric car) |
| `battery_power_w` | W | Battery terminal power (electric car) |
| `battery_current_a` | A | Battery current (electric car) |
| `fuel_flow_kgs` | kg/s | Fuel mass flow (combustion car) |
| `fuel_used_kg` | kg | Fuel mass used since the recording started |
| `drag_n` | N | Aerodynamic drag force |
| `downforce_front_n` | N | Aerodynamic downforce on the front axle (negative is lift) |
| `downforce_rear_n` | N | Aerodynamic downforce on the rear axle (negative is lift) |
| `side_force_n` | N | Aerodynamic side force, right positive |
| `power_input_w` | W | Drive power into the vehicle (net engine shaft power, or battery terminal power) |
| `power_dissipated_w` | W | Sum of the dissipation terms of the power ledger |
| `energy_residual_j` | J | Energy balance residual: (E - E0) minus the integral of (P_in - P_diss) |
| `lap` | 1 | Lap counter |
| `sector` | 1 | Sector index |
| `split_s` | s | Time since the start of the lap |

The per-wheel block repeats for fr, rl and rr. The energy residual column checks the model: it is the change of
the mechanical energy of the whole vehicle minus the time integral of drive power in minus dissipation, so it
stays near zero when every loss is counted. It does not include the steering system losses.

## Handling

| Metric | Definition | Unit | Function | Command |
|---|---|---|---|---|
| Understeer gradient (ISO 4138) | Slope of the steer angle minus L/R against lateral acceleration, constant radius ramp, fitted over 0.16 to 0.40 g | deg/g | `hndCircleAnalysis` | `flow run tests/vehicle/test_hnd_circle.flow` |
| Understeer gradient, linear model | (Wf/Caf - Wr/Car)/g with the cornering stiffness from forward-mode autodiff of the MF 6.2 lateral force | deg/g | `linBicycle`, `linUndersteerGradient` | `flow run tests/vehicle/test_hnd_linear.flow` |
| Understeer budget | Split of the gradient into linear tire, nonlinear tire, load transfer, camber and kinematic parts | deg/g | `hndUndersteerBudget` | `flow run tests/vehicle/test_hnd_budget.flow` |
| Characteristic or critical speed | sqrt(L/K) for K > 0, sqrt(-L/K) for K < 0 | m/s | `linCharacteristicSpeed`, `linCriticalSpeed` | `flow run tests/vehicle/test_hnd_linear.flow` |
| Yaw rate gain | r/delta at constant speed and small steer | 1/s | `hndSteadyGains`, `linYawGain` | `flow run examples/vehicle/metrics_handling.flow` |
| Sideslip gain | beta/delta at constant speed | 1 | `hndSteadyGains`, `linSideslipGain` | same |
| Roll gradient | Roll angle per lateral acceleration in the circle test | deg/g | `hndCircleAnalysis`, `hndRollGradientClosed` | `flow run tests/vehicle/test_hnd_circle.flow` |
| Lateral load transfer distribution | Front share of the total lateral load transfer | 1 | `hndCircleAnalysis`, `hndTransferClosed` | same |
| Skidpad lateral g | Largest lateral acceleration on R = 50 m with a slow speed ramp | g | `hndSkidpad` | `flow run tests/vehicle/test_hnd_limit.flow` |
| g-g diagram | Longitudinal and lateral acceleration pairs from steering ramps at held acceleration, and their limits | g | `hndGgSweep` | `flow run tests/vehicle/test_hnd_gg.flow` |
| Static loads, grade and bank | Wheel loads against statics | N | `hndMeasureRest`, `hndOnIncline` | `flow run tests/vehicle/test_hnd_static.flow` |

## Transient handling

| Metric | Definition | Unit | Function | Command |
|---|---|---|---|---|
| Step steer response (ISO 7401) | Yaw rate gain, 10 to 90 percent rise time, peak time, overshoot, 5 percent settling time, sideslip and roll at about 4 m/s^2, 100 km/h | various | `trnStepSteer` | `flow run tests/vehicle/test_trn_step.flow` |
| Sine with dwell | Yaw rate ratio 1.0 s and 1.75 s after the steering returns to zero, lateral displacement at 1.07 s, 80 km/h, with and without ESC | 1, m | `trnSineDwell` | `flow run tests/vehicle/test_trn_swd.flow` |
| Frequency response sweep | Yaw rate, lateral acceleration and roll rate over steering angle by lock-in at 0.1 to 3 Hz, magnitude and phase (Bode data) | 1/s, rad | `trnBode` | `flow run tests/vehicle/test_trn_bode.flow` |
| ISO 3888-1 double lane change | Pass or fail by speed, from the footprint corners against the cone lines, and the highest passable speed by bisection | km/h | `dlcRun`, `dlcMaxSpeed` | `flow run tests/vehicle/test_dlc.flow` |

## Ride and road holding

| Metric | Definition | Unit | Function | Command |
|---|---|---|---|---|
| Natural frequency and damping ratio | Eigenvalues of the one-step map of the vehicle at static equilibrium (heave, pitch, roll, wheel hop), lambda = ln(mu)/dt | Hz, 1 | `ridEigen` | `flow run tests/vehicle/test_rid_eigen.flow` |
| Ride comfort | Weighted r.m.s. vertical acceleration at the seat (ISO 2631-1 weighting Wk) over an ISO 8608 road | m/s^2 | `ridRoadRun`, `cmfWeightedRms` | `flow run tests/vehicle/test_rid_road.flow` |
| Comfort category | ISO 2631-1 verbal scale from the weighted r.m.s. | 1 | `ridCategory` | same |
| Road holding | Dynamic load coefficient: standard deviation of the tire load over its mean, and the lowest load ratio | 1 | `ridRoadRun` | same |
| Damper trade-off | Comfort against dynamic load coefficient at 0.5, 1 and 2 times the damper rate | m/s^2, 1 | `ridRoadRun` | `flow run examples/vehicle/metrics_performance.flow` |

## Performance

| Metric | Definition | Unit | Function | Command |
|---|---|---|---|---|
| 0 to 100 km/h, 0 to 200 km/h, 400 m | Launch with full throttle, auto clutch and gear | s | `prfLaunch` | `flow run tests/vehicle/test_prf_launch.flow` |
| Top speed | Root of wheel power equals aero plus rolling power at the top gear, and the long-run terminal speed | km/h | `prfTopSpeedReference`, `prfTerminalSpeed` | same |
| Braking distance and deceleration | Stop from a given speed with ABS, and with the best constant pedal | m, m/s^2 | `prfBrake`, `prfBestPedal` | `flow run tests/vehicle/test_prf_brake.flow` |
| Brake fade | Disc temperature and stopping distance over repeated stops | C, m | `prfBrake` | same |
| Electric 0 to 100 km/h and regeneration | Launch of the electric car and the energy returned | s, J | `prfLaunch`, `prfRegen` | `flow run tests/vehicle/test_prf_launch.flow` |
| Sensitivity | d ln(metric) / d ln(parameter) by central differences, and by `NmDual` for the top speed against CdA | 1 | `prfPerturb`, `prfTopSpeedDual` | `flow run tests/vehicle/test_prf_sensitivity.flow` |

## Drive cycle

`vehicle.metrics.cycle` runs the whole vehicle over a simplified cycle with the WLTC class 3 phase durations
and peak speeds. It is not the WLTC. Fuel consumption (L/100 km at a density of 745 kg/m^3) and battery
energy per kilometre (Wh/km at the terminals, including regeneration) come from `cycRun`. An independent
road-load integral (`cycReference`) gives the reference.

    flow run tests/vehicle/test_cyc_combustion.flow
    flow run tests/vehicle/test_cyc_electric.flow

## Whole-vehicle checks

| Check | Function | Command |
|---|---|---|
| Energy closure (drive energy in against kinetic, potential and elastic energy plus the dissipated energy) | `heEnergy`, `hePower`, `prfLedgerClose` | `flow run tests/vehicle/test_hifi_energy.flow`, `flow run tests/vehicle/test_prf_checks.flow` |
| Step size convergence | `prfTime100`, `prfBrake` | `flow run tests/vehicle/test_prf_checks.flow` |
| Determinism | | `flow run tests/vehicle/test_prf_checks.flow` |

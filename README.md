# Flow Vehicle Sim

Vehicle dynamics, tires, drivetrains, combustion and electric powertrains, thermal models, aerodynamics and engine sound, written in Flow.

**Status.** Version 0.1.4. The models are checked against published references where one exists (Magic Formula 6.2 for the tire, EPA part-load data for the engine) and against their own conservation tests elsewhere. No model here is validated against a measured car. Not safety qualified.

## Install

The repository is `flooooooooooow/flow-vehicle-sim`. Add these lines to the `flow.toml` of your program:

```toml
[paths]
physics = "flow_packages/flow-physics/src/physics"
softbody = "flow_packages/flow-physics/src/softbody"
structure = "flow_packages/flow-physics/src/structure"
deform = "flow_packages/flow-physics/src/deform"
vehicle = "flow_packages/flow-vehicle-sim/src/vehicle"
engine = "flow_packages/flow-vehicle-sim/src/engine"
aero = "flow_packages/flow-vehicle-sim/src/aero"
electric = "flow_packages/flow-vehicle-sim/src/electric"
thermal = "flow_packages/flow-vehicle-sim/src/thermal"
friction = "flow_packages/flow-vehicle-sim/src/friction"
audio = "flow_packages/flow-vehicle-sim/src/audio"
herbie = "flow_packages/flow-vehicle-sim/third_party/herbie/src"

[dependencies]
flow-physics = { git = "https://github.com/flooooooooooow/flow-physics", tag = "v0.1.4" }
flow-vehicle-sim = { git = "https://github.com/flooooooooooow/flow-vehicle-sim", tag = "v0.1.4" }
```

Then run `flow pkg install`.

## Use

`examples/vehicle/hello_vehicle.flow`:

```flow
# The sports car from rest to 100 km/h at full throttle, with the combustion and the electric drivetrain.
#   flow run examples/vehicle/hello_vehicle.flow

import vehicle.hifi { HvParams }
import vehicle.drivetrain { dtrCombustionSaloon, dtrElectricCar }
import vehicle.params.sportscar { spSportsCar }
import vehicle.metrics.performance { prfTime100 }

function main() -> i32 {
    let combustion: HvParams = spSportsCar(dtrCombustionSaloon())
    let electric: HvParams = spSportsCar(dtrElectricCar())
    println("0 to 100 km/h, combustion:", prfTime100(combustion, 0.001), "s")
    println("0 to 100 km/h, electric:  ", prfTime100(electric, 0.001), "s")
    return 0
}
```

```
0 to 100 km/h, combustion: 9.079313 s
0 to 100 km/h, electric:   12.127865 s
```

## Modules

| Root | Owns | Modules | Lines |
|---|---|---|---|
| `vehicle` | The 14 degree of freedom car (`vehicle.hifi`), suspension kinematics, steering, brakes, differentials, drivetrain, tire models, presets, metrics | 55 | 13090 |
| `engine` | A crank-angle combustion engine: cylinders, valves, gas exchange, spark, control, dyno, maps | 16 | 3680 |
| `aero` | Panel and vortex lattice solvers and the aerodynamic map of a car | 2 | 3302 |
| `electric` | Cell, pack, inverter, permanent magnet machine, field oriented control, ageing | 10 | 2152 |
| `thermal` | A thermal network with brakes, tires, engine cooling, cabin and heat exchangers | 7 | 1401 |
| `friction` | Tire to surface friction on asphalt, gravel, soil and snow, with a test rig | 7 | 1204 |
| `audio` | Engine and exhaust sound from the cylinder pressure: ducts, waveguides, mechanical noise, rendering | 16 | 3278 |
| `herbie` | A vendored copy of Herbie at commit 318a75c, unmodified, in `third_party/herbie` | 19 | 1621 |

## Depends on

| Package | Why |
|---|---|
| `flow-physics` | `vehicle.enginecar` builds a car on the rigid-body world |
| `herbie` | Vendored in `third_party/herbie`, so no download is needed. Engine, battery and structural formulas |

## Test

```sh
tools/run_vehicle_tests.sh    # dynamics, tires, drivetrain, metrics: 57 programs
tools/run_audio_tests.sh      # engine sound: 9 programs
tools/run_thermal_tests.sh    # thermal network: 4 programs
tools/run_asset_tests.sh      # car parameters from the asset files: 4 programs
for t in tests/engine/*.flow tests/electric/*.flow tests/aero/*.flow tests/friction/*.flow; do flow run "$t"; done
```

108 test programs and one module of tire reference data. Each program returns 0 on success.

## Limits

- Rollover, wheel lift beyond the suspension stops, body contact with the ground and reversing are outside the 14 degree of freedom model.
- The tire is not validated against measurement. Its thermal parameters and friction bell are assumptions. Agreement with Magic Formula 6.2 holds up to a slip ratio of 0.30 and a slip angle of 0.25 rad.
- The suspension linkage has no link mass and no bushing compliance.
- The engine has no intake or exhaust wave dynamics.
- The electric machine has no cross saturation, and the drive functions handle forward rotation only.
- Soil is a rigid wheel formula with no bulldozing and no multi-pass compaction.
- Engine sound uses a wall loss evaluated at 500 Hz, which over-damps low frequencies.

## Documents

- [Vehicle simulation](docs/vehicle-simulation.md): the car model, its equations and tests.
- [Handling, suspension, tire, drivetrain, performance, transient](docs/vehicle): one file per subject.
- [Vehicle metrics](docs/vehicle-metrics.md): the telemetry channels and their units.
- [Tire friction](docs/tire-friction.md): surfaces, the blend with Magic Formula 6.2, limits.
- [Engine simulation](docs/engine-simulation.md) and [engine acoustics](docs/engine-acoustics.md).
- [Thermal and electric](docs/thermal-electric.md): the network and the electric drive.
- [Aerodynamics and structure](docs/aero-structure.md): the solvers and their validation.
- [Wheel interface](docs/api-wheel.md) and [parity notes](docs/beamng-parity.md).

## Licence

MIT. See `LICENSE`. Herbie is MIT, vendored unmodified. The Audi meshes used by the asset tests come from Project Chrono (BSD 3-Clause), listed in `THIRD_PARTY_NOTICES.md`.

# BeamNG.drive parity matrix

This file is the roadmap for the soft-body work in `libraries/physics/src/softbody`. It compares features of the
soft-body vehicle simulator BeamNG.drive with what this repository has. BeamNG.drive is a
commercial product. The comparison uses only publicly described techniques: a node-beam
(mass-spring) physics engine, triangles for collision and aerodynamics, pressurised tyres built
from beams and a fixed physics rate near 2000 Hz. No BeamNG data, assets, names or code are used.

Status values are `done`, `in progress`, `not started` and `out of scope`. A row is `done` only
when a test or an example in this repository exercises it. The last column says what is matched
and what is not. Where a number is compared with a published reference, the reference is cited in
`docs/softbody.md` and the error is reported there.

| Feature | BeamNG.drive | This repository | Status | Notes |
| --- | --- | --- | --- | --- |
| Soft-body chassis (nodes and beams) | Thousands of nodes and beams per vehicle | `sbworld`: structure-of-arrays nodes and beams, procedural sedan of a few thousand nodes | done | Node and beam counts are of the same order. The sedan is generated from parameters. It is not a modelled production car. |
| Beam kinds | Normal, anisotropic, bounded, support, pressured, limiter | Normal, anisotropic, bounded (spring outside a length window, damper always), one-sided support, angle limiter as a bounded beam | done | Definitions are our own and follow the general idea. Pressured beams are triangles with a gas volume, see tyres. |
| Plastic deformation and breakage | Deform threshold, permanent length change, break strength | Yield force in tension and compression, linear hardening, minimum rest length, break force | done | Verified against the closed form of 1D plasticity in `soft_plastic`. No Bauschinger effect. |
| Integration and rate | Fixed step near 2000 Hz | Semi-implicit Euler at 0.0005 s, critical step reported and checked at load time | done | Stability bound is a Gershgorin bound plus a power iteration estimate. |
| Multithreading | Parallel beam solve | Persistent thread pool, fixed-order reduction, bit-identical for any thread count | done | Tested with 1, 2, 3, 4, 7 and 14 threads in `soft_determinism`. |
| Pressurised soft tyres | Tyre built from beams, pressure on triangles | Gas-volume pressure on closed triangle groups (isothermal) | in progress | The gas law and the pressure force are verified by `soft_pressure` (volume error 0.0005 percent). A tyre with tread and rim is not built. The sedan wheels are unpressurised rings. |
| Node-triangle collision | Nodes against triangles | Hashed broadphase, node against triangle, penalty with damping and Coulomb friction | done | Tested for momentum conservation and stacking. No triangle-triangle or edge-edge contact. |
| Self collision | Between parts of one vehicle | Optional per group, skips triangles near the node by beam adjacency | done | Cost grows with triangle count. Off in the crash test. |
| Collision with the static world | Terrain and objects | Plane, height grid, boxes | done | Terrain is a regular grid sampled from any height function. |
| Aerodynamics on triangles | Drag and lift per triangle | Normal pressure from the relative wind with a simple shield factor, skin friction | in progress | Verified against 1/2 rho A Cn v^2 on a plate (`soft_aero`). The model is a normal-pressure model with no separation. The sedan drag area is 0.54 m^2 for an input Cn of 0.3, which is a printout and not a validation. |
| Wheels and suspension as beams | Beams with bump stops and dampers | Bounded beams give the spring-damper and the bump stop | in progress | The sedan has hubs and six spring beams per wheel. Bounded beams are tested through the solver only. The wheels do not turn and the car is not driven. |
| Driveline, engine, ECU | Full simulation | Crank-resolved engine and vehicle model exist in `libraries/vehicle-sim/src/engine` and `libraries/vehicle-sim/src/vehicle` | not started | They are not coupled to the soft body. |
| Thermals | Engine and brake temperatures | `libraries/vehicle-sim/src/thermal` exists on another branch | not started | No coupling to damage. |
| Damage-dependent behaviour | Broken radiator, bent axle | Beam breakage and permanent set only | not started | No component model. |
| Fire | Fire and burning | none | out of scope | |
| Traffic and AI | AI vehicles | none | out of scope | |
| Terrain and deformable ground | Soft soil | Rigid terrain only | not started | |
| Sound | Engine and crash audio | none | out of scope | |
| Vehicle editor | In-game editor | Text and JSON files only | out of scope | |
| Mod format | JBeam files | Reader for a JBeam-like JSON subset of our own definition | done | Nodes, beams, triangles, option rows. Slots are parsed and ignored. |
| Game modes | Many | none | out of scope | |
| Rendering of deformed meshes | Skinned render mesh on the beam skeleton | Collision triangles drawn with the Flow software renderer, coloured by plastic strain | in progress | No separate render mesh or skinning. |
| Particle effects | Sparks, smoke, debris | none | out of scope | |
| Crash validation | Tuned against real crash tests | Frontal barrier at 56 km/h compared with published ranges | in progress | `soft_crash` runs the 56 km/h case: peak 50.1 g, crush 0.79 m, stop at 105 ms. Peak and crush are above the expected ranges. Parameters were adjusted after early runs, so this is not validation. The offset, side-pole and rollover cases are not done. |
| Performance near 2000 Hz | Real time with headroom | Measured steps per second for 1, 4 and 14 threads | done | One thread runs the sedan at 3.3 times real time at rest. Thread scaling was not shown on the loaded test machine. See `docs/softbody.md`. |

## Order of work

1. Solver, collision, loader and tests (done).
2. Sedan generator and frontal barrier test (done, results above the expected peak and crush).
3. Performance measurement and the first optimisation pass (done, thread scaling open).
4. A pressurised tyre, the offset barrier, side pole and rollover cases (not started).
5. Coupling to the vehicle model (not started).

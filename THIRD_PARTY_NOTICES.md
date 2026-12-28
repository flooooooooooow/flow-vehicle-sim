# Third party notices

## Project Chrono vehicle data (Audi)

Used for the real-car model: suspension hardpoints, masses, inertia, spring and damper values,
tire coefficients, engine map and the 3D meshes and textures of the body, rims and tires.

| Field | Value |
|---|---|
| Source | https://github.com/projectchrono/chrono, folder `data/vehicle/audi` |
| Upstream commit | `f54cc661a47053011a4aacdc37a94fa1656a4316` |
| Author of the files in git | Asher Elmquist, 2021-05-03 (commit `c185edf30`) |
| Copyright | Copyright (c) 2016, Project Chrono Development Team |
| Licence | BSD-3-Clause |
| Location here | `assets/vehicles/chrono_audi/` |
| Per file hashes | `assets/vehicles/chrono_audi/SOURCE.md` |

The full licence text is in `assets/vehicles/chrono_audi/LICENSE-Chrono-BSD-3-Clause.txt`. The
licence applies to the Chrono repository as a whole. The data folder has no licence file of its
own and does not record who made the meshes and textures.

Modified files are listed here. `assets/vehicles/chrono_audi/derived/` holds meshes with vertex
colours baked from the upstream textures and reduced meshes. They are produced by
`tools/bake_audi_mesh.py` and are modified versions of the files above. The paint colour is replaced
by a brighter red. Hashes of all files are in `assets/vehicles/chrono_audi/SOURCE.md`.

Redistribution follows the BSD-3-Clause terms. The names of the Project Chrono Development Team
and its contributors are not used to endorse this project.

## Assets considered and not used

| Candidate | Reason |
|---|---|
| Chrono `sedan` | The rear suspension location is 125 mm lower than the front in the chassis frame, with the same tire, so no level ride height exists in the data. The audi data is level. |
| Chrono `bmw` | 42 MB of files, over the size budget of this change. |
| Chrono `gclass`, `Nissan_Patrol` | 14 MB each. Not examined further. |
| Quaternius, Kenney and Blender Foundation models | No hardpoints, masses or tire data to parameterise the dynamics. Not used. |

## Car visuals assets (assets/cars)

Checked 2026-11-20. Full provenance, file hashes and the list of changes are in `assets/cars/SOURCE.md`.

### Car Concept (concept_*.obj)

| Item | Value |
|---|---|
| Source | https://github.com/KhronosGroup/glTF-Sample-Assets/tree/main/Models/CarConcept |
| Author | Eric Chadwick, Darmstadt Graphics Group GmbH, 2024 |
| Licence | Creative Commons Attribution 4.0 International (CC-BY-4.0), logos excluded |
| Attribution | "Car Concept" by Eric Chadwick, Darmstadt Graphics Group GmbH, CC BY 4.0, from the Khronos glTF Sample Assets. Changed: decimated, recoloured into material groups, converted to OBJ. |
| Location here | `assets/cars/concept_*.obj`, licence texts `LICENSE-khronos-carconcept.md` and `LICENSE-CC-BY-4.0.txt` |

The Khronos page says the model started from "Free Concept Car 004 - public domain (CC0)" by Unity Fan
on Sketchfab. The Sketchfab API lists that model with the licence label "Free Standard". This project
relies on the CC-BY 4.0 grant of the Khronos asset. The Khronos and 3D Commerce logos are not included.
The attribution above is repeated in the footer of `docs/car-visuals.md`.

### Chrono sedan mesh (saloon_body_*.obj)

| Item | Value |
|---|---|
| Source | https://github.com/projectchrono/chrono, `data/vehicle/sedan/sedan_chassis_vis.obj` at commit `f54cc661a47053011a4aacdc37a94fa1656a4316` |
| Copyright | Copyright (c) 2016, Project Chrono Development Team |
| Licence | BSD-3-Clause, `assets/cars/LICENSE-Chrono-BSD-3-Clause.txt` |
| Changes | Frame change, a stretch along x of 6 percent between the wheel arches, vertex colours from the MTL file, decimation, material groups. |

The earlier entry above that rules out the Chrono `sedan` concerns its dynamics data. Only its mesh is used
here, and the physics of the saloon stay those of `vehicle.hifipreset`.

### Considered and not used

| Candidate | Reason |
|---|---|
| Khronos ToyCar (CC0) | The model is a toy car. Its proportions are far from a road car. |
| Poly Haven | The only car model in the catalogue (checked with the public API) is a car under a cover. Rims and tyres are separate scrap props. |
| Kenney and Quaternius vehicle packs | Stylised low polygon cars. Not looked at in detail. |
| Sketchfab models | Download needs a login. The only one of interest is the upstream of Car Concept above. |
| Chrono `bmw` (42 MB) and other Chrono meshes | Brand named or over the size budget. |

## EZ-Tree (nature.eztree)

| Item | Value |
|---|---|
| Use | The tree skeleton generator `libraries/game-engine/src/nature/eztree.flow` is a port to Flow of the branch and leaf generation of `src/lib/tree.js` and `src/lib/rng.js`. The species use the numbers of six presets from `src/lib/presets` |
| Source | https://github.com/dgreenheck/ez-tree |
| Copyright | Copyright (c) 2024 Daniel Greenheck |
| Licence | MIT, `libraries/game-engine/third_party/ez-tree/LICENSE` |
| Not used | The textures, the leaf and bark materials, the trellis and the application |

## Herbie (dependency)

| Item | Value |
|---|---|
| Use | Engine, battery, motor, thermal and map models of the vehicle code |
| Copyright | Copyright (c) 2026 Herbie Contributors |
| Licence | MIT, `flow_packages/herbie/LICENSE` after `flow pkg install` |
| Source | https://github.com/flooooooooooow/herbie at tag `v0.3.1` |

## DejaVu Sans fonts (src/hud)

| Item | Value |
|---|---|
| Use | Glyph outlines of the HUD and menu text, flattened to line segments by `tools/hud_gen_font.py` |
| Copyright | Copyright (c) 2003 Bitstream, Inc. DejaVu changes are in the public domain. Glyphs imported from the Arev fonts are copyright Tavmjong Bah. |
| Licence | The Bitstream Vera licence with the DejaVu changes, `src/hud/FONT_LICENSE.txt` |

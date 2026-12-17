# Third-party meshes

| file | upstream model | used for |
| --- | --- | --- |
| `meshes/pickup.dae` | `pickup` | the body of the reinforcement van (DUBA) |
| `materials/textures/pickup_diffuse.jpg`, `materials/textures/wheels2.jpg` | `pickup` | its textures, referenced by the mesh |
| `meshes/pickup_diffuse.jpg`, `meshes/wheels2.jpg` | `pickup` | the same two files, byte for byte, beside the mesh |
| `meshes/pioneer_chassis.dae` | `pioneer3at/meshes/chassis.dae` | the body of the scouting robots (CRC-1, CRC-2) |
| `meshes/pioneer_wheel.dae` | `pioneer3at/meshes/wheel.dae` | their wheels |

All of them are taken unmodified from the Gazebo model database,
https://github.com/osrf/gazebo_models (the pioneer files are only renamed).
They are visuals: the collisions, the masses, the inertias and the drive
parameters are the project's own, in `perimeter_defense_sim/vehicles.py`.
`pickup.dae` names its two textures by bare file name, and Gazebo Harmonic
looks for such a name beside the mesh, not in the model's `materials/textures`
directory, so each of the two is shipped in both places. The upstream layout is
kept for provenance; the copies in `meshes/` are what the renderer finds.
The scouts keep the dimensions of the upstream `pioneer3at` model
(0.501 x 0.300 x 0.19 m body, 0.110 m wheels, 0.250 m wheel base,
0.402 m track), so the meshes fit at scale 1:1.

## Licence

Software License Agreement (Creative Commons Attribution 3.0 Unported)

Copyright 2012 Nathan Koenig

Licensed under the Creative Commons Attribution 3.0 Unported License (the
"License"); you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://creativecommons.org/licenses/by/3.0/

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the
License for the specific language governing permissions and limitations under
the License.

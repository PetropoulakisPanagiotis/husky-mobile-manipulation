# Café model credits

The MuJoCo Café uses these OpenRobotics models from Gazebo Fuel.

| Model | Credits | License |
| --- | --- | --- |
| [Cafe, Fuel version 3](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Cafe) | Nate Koenig | [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/) |
| [Office Desk, Fuel version 1](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Office%20Desk) | [Original desk geometry](https://sketchfab.com/3d-models/desk-low-poly-ed62a64f51bf4d80a13e1344093c3909) by Pedro Belthori. PBR textures and SDF by Cole Biesemeyer. | [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) |
| [Office Chair, Fuel version 1](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Office%20Chair) | [Original chair](https://sketchfab.com/3d-models/red-pleather-rolling-office-chair-d36c84dc98284e93b6719cc67ea01514) by zhixson. SDF by Cole Biesemeyer. | [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) |

The Husky port converts the visual meshes to metres, adapts the materials for MuJoCo, and expresses the source collision boxes and cylinders in MJCF. The world layout comes from `hsky_gazebo/worlds/cafe.sdf`. Heights in the MuJoCo world are measured from the indoor floor.

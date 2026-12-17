# Sensor Mesh Assets

## Independently generated housing models

The OS0, Hokuyo UST-10LX and PhidgetSpatial Precision MOT0110 visual meshes are
unofficial, independently generated exterior housing approximations for robot
visualization and simulation. The [OS0 generator](generate_os0.py) and the
[Hokuyo and Phidgets generator](generate_sensor_proxies.py) construct geometry using dimensions and original design choices. It does not
import manufacturer CAD, mesh vertices, triangles, textures or logos. The
previous visual meshes were inspected for dimensional bounds and coordinate
compatibility only.

| Asset | Housing envelope (mm) | STL units | URDF scale | Mesh origin |
| --- | --- | --- | --- | --- |
| `ouster_os0.stl` | 110 × 110 × 96.7 incl. base | m | 1 | Baseplate bottom center, connector toward +Y |
| `hokuyo-ust-10lx.stl` | 50 × 50 × 70 | cm | `0.01 0.01 0.01` | Bottom center; housing extends along +Z |
| `phidget_spatial_precision_mot0110.stl` | 37.846 × 38.989 × 13.380 | mm | `0.001 0.001 0.001` | Top center; housing extends along -Z |

The OS0 proxy uses a 110 mm square mounting flange and the existing 22.5 mm
offset to the housing bottom. Its 87 mm diameter and 74.2 mm capped height
follow the [Rev 7 datasheet](https://data.ouster.io/downloads/datasheets/datasheet-rev7-v3p0-os0.pdf).
The optical band, connector and cooling ribs are stylized. Xacro rotates the
connector to sensor -X. The visual is a single closed solid in metres.

The Hokuyo proxy uses a rounded base, circular optical housing and top cap.
Its envelope represents the nominal sensor body, excluding the rear cable and
connector protrusions. The Phidgets proxy represents the assembled enclosure
with a simplified perimeter seam; connector details, mounting holes, internal
electronics and branding are omitted. The approximations are not manufacturing
CAD or metrologically validated models.

## Robot description compatibility

The filenames and export units match
[`20_sensor_assembly.xacro`](../../../urdf/model/20_sensor_assembly.xacro).
The replacements are visual meshes only. Existing mounting transformations,
calibrated sensor frames, collision geometry, masses and inertia tensors are
unchanged. The Hokuyo collision box remains 50 × 50 × 70 mm. The Phidgets visual
retains its existing Xacro rotation; the IMU reference frame must not be inferred
from the enclosure geometry.

## Dimensional references

- Hokuyo UST-10LX [official product page](https://www.hokuyo-aut.jp/search/single.php?serial=167)
  and [specification sheet](https://hokuyo-usa.com/application/files/9916/8011/8552/UST-10LX_Specifications_REV.pdf).
- Phidgets MOT0110_0 [mechanical drawing](https://www.phidgets.com/productfiles/MOT0110/MOT0110_0/Documentation/MOT0110_0_Mechanical.pdf).

These references provide dimensional information, not a license grant for the
original manufacturer CAD. The simplified profiles and surface details are
independent geometric design choices.

## Regeneration and validation

For the OS0, run `python3 generate_os0.py` in this directory. The script uses
only the Python standard library and replaces `ouster_os0.stl` beside it.
When changing the visual, check for residual points and over-filtering with
the visual ray mask enabled.

The Hokuyo and Phidgets generator requires Python 3, NumPy and Trimesh. Regeneration is a development
task; these dependencies are not needed just to load the checked-in STL assets.
Install the dependencies in a dedicated Python environment, for example:

```bash
python3 -m venv /tmp/hsky-sensor-mesh-venv
source /tmp/hsky-sensor-mesh-venv/bin/activate
python -m pip install numpy trimesh
```

The current generator writes `hokuyo-ust-10lx.stl`,
`phidget_spatial_precision_mot0110.stl` and `validation.json` directly beside
itself, not in a nested `meshes/` directory. From this sensor asset directory,
regenerate in place (this overwrites the two visual meshes):

```bash
python generate_sensor_proxies.py
cat validation.json
```

To inspect the results before replacing the tracked assets, run a copy of the
script in a temporary directory instead:

```bash
tmp_dir=$(mktemp -d)
cp generate_sensor_proxies.py "$tmp_dir/"
python "$tmp_dir/generate_sensor_proxies.py"
cat "$tmp_dir/validation.json"
# After reviewing the output, replace the two tracked visual meshes:
cp "$tmp_dir/hokuyo-ust-10lx.stl" .
cp "$tmp_dir/phidget_spatial_precision_mot0110.stl" .
```

The generator reloads the exported STL files and checks watertightness,
consistent face winding, positive volume, a single connected component, finite
coordinates, nondegenerate faces and dimensional bounds. Native rendering and
simulator integration must be validated separately; the geometric checks alone
do not establish equivalent sensor behavior.

## Licensing and other assets

These three generated housing models and their generators are project-generated
assets. Refer to the repository-level [LICENSE](../../../../../../../LICENSE)
and [THIRD_PARTY_NOTICES.md](../../../../../../../THIRD_PARTY_NOTICES.md).
Any license grant for project contributions is subject to confirmation of the
applicable contributor and institutional rights. No rights to original
manufacturer CAD are granted or implied.

The project team designed the [Hokuyo pedestal](hokuyo_ped.stl) separately
from the sensor housings. Regenerating the housings leaves the pedestal unchanged.

Manufacturer and product names are used solely for hardware identification and
do not imply endorsement. The original replaced meshes may remain in private Git
history; a public release must not inadvertently redistribute uncleared assets
through that history.

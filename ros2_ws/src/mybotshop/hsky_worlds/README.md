# hsky_worlds — paired navigation environments

The 12 world aliases below select matching layouts in Gazebo Fortress (SDF 1.8) and MuJoCo 4 (MJCF fragments). Five come from a shared YAML file. Seven are maintained as separate XML pairs, including four with movable objects. All use local primitive shapes. Café, tabletop, pick/place, flat and ground worlds stay in their respective simulator packages.

## Run

Both simulator packages depend on `hsky_worlds`. After building the selected simulator, run these commands from the repository root in a fresh shell.

```bash
source documentation/scripts/source_repos.sh --backend gazebo
ros2 launch hsky_gazebo fortress_united.launch.py world:=narrow_corridor
```

For MuJoCo, stop Gazebo and open a fresh shell.

```bash
source documentation/scripts/source_repos.sh --backend mujoco
ros2 launch hsky_mujoco mujoco_united.launch.py world:=narrow_corridor
```

Change the alias to any world in either table below. `use_rviz:=false` and the existing spawn overrides remain supported. Explicit `package://hsky_worlds/gazebo/worlds/narrow_corridor.sdf` or `package://hsky_worlds/mujoco/scenes/narrow_corridor.xml` and ordinary paths also work. Aliases do not auto-set spawn height or publish goals. The default x/y/yaw is `(0,0,0)` and each backend retains its own spawn z and settling behavior.

## Generated navigation layouts

| Alias | Clear inside dimensions | Layout | Example goal (world x, y, yaw rad) |
|---|---|---|---|
| `obstacle_field` | 10 × 10 m | Three boxes, two cylinders | 6.8, 3.5, 0 |
| `narrow_corridor` | 10 × 10 m | L corridor, 1.8 m inside width | 5, 5.3, 1.57 |
| `slalom` | 12 × 10 m | Alternating partition walls | 8.8, 0, 0 |
| `pillar_field` | 12 × 12 m | Nine 0.4 m diameter pillars | 9, 4.5, 0 |
| `mini_rooms` | 15 × 12 m | Three rooms, two 2 m doorways | 11, 3, 0 |

The five generated layouts have reference routes and example goals in [config/worlds.yaml](config/worlds.yaml). Goals use world coordinates. Transform them to the navigation frame if necessary. Walls are 1.5 m high and 0.15 m thick. The route test samples clearance for an illustrative disk of radius 0.75 m. Check the actual footprint, inflation and planner feasibility separately.

## Additional world pairs

| Alias | Clear inside dimensions | Layout | Movable objects |
|---|---|---|---:|
| `large_clutter_open` | 30 × 30 m | 32 blocks | 0 |
| `large_clutter_dense` | 40 × 32 m | 60 blocks | 0 |
| `warehouse_open` | 32 × 24 m | Eight racks and four crates | 0 |
| `open_manipulation_rooms` | 24 × 18 m | Six tables in partitioned rooms | 12 |
| `manipulation_open_lab_50` | 50 × 50 m | Six source and destination stations | 18 |
| `manipulation_three_zones_50` | 50 × 50 m | Eight stations across three zones | 24 |
| `manipulation_logistics_100` | 100 × 100 m | Sixteen source and destination stations | 48 |

These pairs have no reference routes or goals in the YAML file. Movable boxes use dynamic SDF models and MJCF bodies with free joints. The scene files provide the objects only. Running a manipulation task requires a suitable controller and task setup.

## Contacts and robot configuration

| Parameter | Gazebo Fortress | MuJoCo 4 |
|---|---|---|
| Ground contact | Same declared friction as `hsky_gazebo/worlds/flat.sdf`: ODE `mu=mu2=1.0`, zero slip1/slip2, torsional coefficient 1.5 with existing patch settings | Same as `hsky_mujoco/worlds/ground.xml`: `friction="0.6 0.03 0.001"`, `priority="1"`, `condim="3"` |
| Timestep | 0.002 s | 0.002 s from existing robot generator |
| Tires | Existing URDF and native contacts; WheelSlip off by default | Existing `config/tire_contact.xml`: priority 0, condim 3 |

Gazebo loads the Fortress IMU system for navigation sensor support. The table lists the declared flat-ground parameters. The two simulators use different contact models. The observed small flat-ground ICR displacement was measured in the prior calibration scenes, not in these new worlds. Effective contact behavior and online tracking still require runtime checks. See [calibration notes](../../../../documentation/wheels_calibration/husky_calibration_icr_notes.md). The floor is planar. Lighting and rendering can differ.

## Extend and validate

Edit `config/worlds.yaml` to change a generated layout. For an additional pair, edit both `gazebo/worlds/<alias>.sdf` and `mujoco/scenes/<alias>.xml` and register its movable object count in `ADDITIONAL` in [the test](test/test_paired_worlds.py). All XML files are committed. The generator updates only the five YAML layouts. Run these commands from the package directory with Python 3, PyYAML and pytest installed.

```bash
python3 scripts/generate_worlds.py
python3 scripts/generate_worlds.py --check
python3 -m pytest -q test/test_paired_worlds.py
```

Tests verify the inventory, geometry, initial positions, declared contact parameters and movable object masses for all 12 pairs. Only the five generated layouts have reproducibility and reference route clearance checks. Native simulator startup, LiDAR/TF and navigation tests remain separate. The optional `gazebo/models`, `mujoco/models` and `assets` directories are reserved for later imported worlds. Keep external assets licensed, pin upstream revisions, and validate both simulator formats. Do not move the existing built-in demos.

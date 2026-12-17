# Saved center of mass (COM)

Generate an estimate for the actual simulated pose, accessory and mass profile
before visualizing it. The bundled marker configurations have
`estimate_valid: false` and publish nothing. The historical `basket_lid` reports
predate the current inertials.

Each accessory directory (`none`, `basket`, `basket_lid`) uses these filenames.

| File | Purpose |
| --- | --- |
| `center_of_mass_nominal.yaml` | Lightweight URDF estimate |
| `center_of_mass_physical.yaml` | Physical-reference URDF estimate or offline comparison |
| `report_nominal.yaml`, `report_physical.yaml` | Link masses, pose, COM and provenance |

## Inertial profiles

Both simulators use the selected URDF inertials when generating the robot.
`inertial_profile:=physical` selects physical-reference estimates.
`inertial_profile:=lightweight` (default) scales modeled accessory masses and
inertias by `1e-4`, retaining their local COMs. Chassis and wheel inertials,
geometry and controller parameters are unchanged.

The physical profile uses these assumptions.

- The basket shell and divider together weigh 2 kg, and the lid weighs 0.5 kg.
  Their COMs and inertia tensors use CAD geometry. Disabled parts contribute
  no mass.
- The gripper assembly weighs 1.025 kg, including the 0.20 kg adapter.
- The Ouster weighs 0.50 kg with a mount allowance, the Hokuyo 0.13 kg and
  each D455 0.116 kg. Each D455 uses a uniform-box approximation.
- Frame, stand, brace and pedestal masses are 3, 1, 0.5 and 0.2 kg respectively.
  The chassis IMU, wiring and additional payload are omitted.

The resulting model is uncalibrated. The visualizer publishes a static
estimate and has no effect on simulation dynamics. Regenerate the estimate
after arm motion or model changes.

## Generate a physical-profile estimate

Start Gazebo with the lidded basket and visualization of saved estimates off.

```bash
ros2 launch hsky_gazebo fortress_united.launch.py \
    inertial_profile:=physical top_accessory:=basket_lid use_center_of_mass:=false
```

With the robot stationary, open a second terminal and source the workspace.
For the default namespace, capture the active URDF and one joint state
message. The following commands write the result to a new temporary directory.

```bash
COM_DIR="$(mktemp -d)"
ros2 param dump /husky/robot_state_publisher > "$COM_DIR/description.yaml"
ros2 topic echo --once /husky/platform/joint_states > "$COM_DIR/joints.yaml"
ros2 run hsky_description compute_center_of_mass.py "$COM_DIR/description.yaml" \
    --accessory basket_lid --joint-state-yaml "$COM_DIR/joints.yaml" \
    --output-dir "$COM_DIR"
```

The calculator uses `base_footprint` by default. Supply missing joint positions
with `--joint NAME=POSITION` or `--joints-yaml`. Use `--assume-zero` only if the
zero positions are justified. For an intentional mixed profile, use
[`--report-only`](../../README.md#independent-manipulator-inertials-simulation)
to generate a custom report.

To compare profiles, repeat the capture with `inertial_profile:=lightweight`
at the same joint pose. The lightweight profile produces the nominal files.
The optional `--mass-model` flag applies
[offline mass overrides](physical_mass_estimate.yaml) only to a uniform
lightweight URDF. Use a separate output directory because those overrides
also write the physical filenames. Never apply them to the physical profile.

## Visualize

In the second terminal, start a single visualizer for the running simulation.

```bash
ros2 launch hsky_description center_of_mass.launch.py \
    inertial_profile:=physical top_accessory:=basket_lid use_sim_time:=true \
    center_of_mass_config:="$COM_DIR/center_of_mass_physical.yaml"
```

Alternatively, pass `use_center_of_mass:=true` and the same
`center_of_mass_config` to the Gazebo launcher at startup. The explicit config
must match the accessory and estimate kind. A physical-profile launch rejects
physical estimates generated from offline overrides. For an arm-free robot,
pass an explicit estimate computed from its own model.

`center_of_mass_mode:=auto` selects nominal for lightweight and physical for
physical. Choose `nominal` (yellow) or `physical` (green) for a specific estimate.
Mode `both` requires `center_of_mass_config:=auto` and reads the two installed
YAMLs for the selected accessory. If replacing templates, rebuild and source
the description package so it resolves the updated files.

In RViz, enable **Center of Mass** or add a MarkerArray display on
`mass_properties/markers` in the robot namespace with Reliable and Transient
Local QoS. Single mode publishes a PointStamped on
`mass_properties/center_of_mass`. Mode `both` uses
`mass_properties/center_of_mass_nominal` and
`mass_properties/center_of_mass_physical`. Optional `publish_tf: true`
(default false) publishes a COM frame. Reset the RViz display after switching
modes to clear old markers.

The estimate represents the URDF at the saved pose. Validate inertials in the
simulator's converted model, joint tracking and wheel contact loads separately
before using these values in experiments.

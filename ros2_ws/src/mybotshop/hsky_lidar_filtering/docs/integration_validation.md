# Historical integration validation

These measurements describe earlier development builds. The public simulation
release does not include the raw logs. The recorded test counts and timing
measurements have not been reproduced on the release configuration.

## Ouster motion regression, 2026-11-30

The installed Gazebo Launch on `feature/hsky-moveit-setup` published
`points_self_filtered` before Voxel I. In an isolated world, every finite
return within 2 m came from the robot. Four distant walls provided independent
environment returns as the base moved. The comparison processed the same raw
scans with the previous configuration and its original RSP pose stream.

| Motion | Matched scans | Robot returns in Raw | Remaining in previous Full | Remaining in updated Full |
|---|---:|---:|---:|---:|
| Parked and after stopping | 80 | 18,320 | 0 | 0 |
| Arm only | 180 | 80,115 | 2,733 | 1 |
| Base straight and turning | 161 | 36,869 | 0 | 0 |
| Base and arm, including reversals | 380 | 136,418 | 2,639 | 0 |
| Extended six-axis sweeps with moving base | 1,227 | 564,793 | 15,674 | 0 |

All 33,136,367 wall records were preserved in order. Separate physical plate
models 26 and 46 mm from the wrist retained 880/880 and 165/165 raw returns.
The single remaining return is consistent with Gazebo clipping the front of a
nearer mesh and rendering a farther surface. The visual check retains a return
when its range disagrees with the nearer surface. With four OpenMP threads,
the updated filter reported 4.20 ms median and 5.53 ms p95 processing time.
These measurements cover Gazebo only.

### Repeating the simulation comparison

Record raw and full self-filtered clouds before Voxel I, together with the
joint states, transforms and simulation clock. Use the same robot namespace
for both clouds. Downsampling can hide a surviving arm return.

Record stationary, arm-only, base-only, and simultaneous motion over separate
intervals. Keep an identifiable external target near the arm. Compare Raw and
Full at matching header stamps, count surviving robot returns and retained
target returns, and report unmatched or missing frames separately. Identify
robot returns independently of the SelfFilter mask, for example with a
measured clear background and an independently observed arm pose. A missing
Full frame cannot count as a successful removal.

## Native YAML update, 2026-11-09

At the time, the six node parameter files used `/**/<node_name>` / `ros__parameters`.
The two affected packages rebuilt; their final results report 220 checks,
zero errors/failures and three existing skips using the configured CycloneDDS.
Native file loading, installed simulator startup, namespaced Monitor loading,
custom Converter names and synthetic Fusion/Converter output passed.
Production C++/Headers and effective algorithm settings match the saved input.

A subsequent FastDDS Gazebo regression reached the same straight/turn Goals:
XY errors were 0.108594 / 0.081210 m, with zero control overruns and all 18
post-Goal graph checks passing. This run also logged 13 MOLA ICP recovery
warnings and the existing Navigation shutdown error; their cause is not
attributed to this YAML migration. All owned processes stopped.

The frozen before/after record below belongs to the earlier configuration
refactor; it is not a new comparison against Main or this YAML update.

Validated on `feature/hsky-mobile-manipulation`. This record covers Voxel naming,
Fusion timing names, startup parameter guards and Launch file resolution.
The comparison baseline is the frozen pre-change Feature, not a new Main run.

## Automated and installed-node checks

All four packages rebuilt successfully. Final package results:

| Package | Reported checks | Errors / failures | Skipped |
|---|---:|---:|---:|
| `hsky_self_filtering_core` | 88 | 0 / 0 | 0 |
| `hsky_self_filtering_ros` | 135 | 0 / 0 | 0 |
| `hsky_obstacle_filtering` | 50 | 0 / 0 | 0 |
| `hsky_lidar_fusion` | 67 | 0 / 0 | 3 existing |
| **Total** | **340** | **0 / 0** | **3** |

Coverage includes typed startup values, normalization/writeback, equal/changed
assignments, type/unset refusal, atomic batches, and independent clock policies.
Fusion rejects the former timing names in custom YAML and direct overrides.
Launch tests cover absolute, relative, home and package-URI files, invalid
inputs, disabled consumers and actual Xacro execution with spaces in file paths.
Navigation inheritance/mock suites also passed.

The renamed `FirstPointVoxelDownsampler` and `CentroidVoxelDownsampler`
implementations match their pre-change algorithms after normalizing names.
Frozen fixtures produce identical output for negative coordinates, grid/TF
boundaries, invalid points, Masks, original fields/order and centroid metadata.

Installed simulation startup probes confirmed Ouster URDF-only selection and
Hokuyo's shared Envelope. The Ouster probe used `point_type=xyz`, a 0.5 s age
limit and simulation time. Fusion read back 0.06 s sync
slop, 0.10 s TF timeout and 0.5 s maximum age. Voxel defaults remained 5 cm /
Min 2 before Fusion and 5 cm / Min 1 after it. No sensor data or Goals were
sent by these startup probes.

A separate installed synthetic PointCloud2 probe passed all 11 Voxel checks:
default-on representative selection, startup-only parameter behavior, complete
Record/Header preservation, and identical Full/Downsampled messages when
Voxel I is disabled. SelfFilter remained active in both modes. Browser QA
passed 61 checks, including source links and diagram geometry. All probe-owned
processes stopped.

## Matched Gazebo Feature regression

A dereferenced four-package install froze the baseline. Before/after runs used
the same scene, absolute straight/turn Goals, Controller settings,
`rmw_fastrtps_cpp` and in-Goal observer payload. Loaded-library and package-prefix
checks confirmed the intended builds. Compilation and extra payload probes
remained outside Goal tracking; no Camera/PointCloud payload subscriptions were
added during Goals.

| Goal | Before / after XY error (m) | Before / after Yaw error (rad) |
|---|---:|---:|
| Straight | 0.108788 / 0.105737 | 0.041637 / 0.039231 |
| Turn | 0.070804 / 0.073503 | 0.101106 / 0.100287 |

| Goal | Before / after duration (SIM s) | Before / after peak tracking error (m) |
|---|---:|---:|
| Straight | 7.638 / 7.593 | 0.032879 / 0.032285 |
| Turn | 18.069 / 18.432 | 0.134004 / 0.144535 |

All four completions met the existing 0.12 m / 0.10472 rad thresholds. The
Controller stayed at 30 Hz with a 0.20 s maximum gap. Both runs recorded zero
control overruns, zero sustained ICP failures, zero NaN Bounding Box warnings
and two exact-stamp TF fallbacks. Grid/Odometry continued updating. All 18
post-Goal graph/provenance checks passed in each run, including one final
Obstacle publisher, nonempty XYZ output and unchanged sensor Models/Topics.
All owned processes stopped after the runs.

## Scope, retained issues and evidence

Main remained clean. Hashes for 64 protected URDF/configuration files were
unchanged, including the protected Controller, EKF and Sensor Range settings.
The runs support this Feature configuration regression. They do not establish
Main pointwise equivalence, statistical performance parity or general
superiority; the turn tracking error increased slightly in this sample.
These runs do not establish calibration or performance on long routes or in dense scenes.

Both Navigation records retain the existing shutdown `publisher's context is
invalid` error. An initial invalid-startup test timed out before reaching its
exception handler; Fusion TF Listener creation was moved after successful
validation, and the unchanged-timeout tests then passed. That log does not
prove the timeout's root cause. The first Stage 1 executable-test attempt also
retains its corrected scalar environment-wiring failure.

See the [runtime architecture](architecture_and_pipeline.md) and
[interactive implementation map](class_function_map.html) for the current design.

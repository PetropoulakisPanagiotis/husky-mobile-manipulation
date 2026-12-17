# Optional occupied-voxel expiration (ROS 2)

This patch adds **opt-in** time-to-live expiration to the existing `octomap_server`.
It does not change OctoMap probability updates or sensor ray clearing. It is intended
for a **temporary mapping layer** rather than the sole collision-safety map.

## Parameters

| Parameter | Default | Meaning | Runtime change |
|---|---:|---|---|
| `decay.enabled` | `false` | Track scan-observed occupied endpoints and expire them | Yes |
| `decay.timeout_sec` | `10.0` | Age since last occupied hit before expiration | Yes |
| `decay.check_period_sec` | `1.0` | Wall-timer polling interval | No; restart node |

All times must be strictly positive, finite seconds. Expiration is approximate:
`timeout_sec` to `timeout_sec + check_period_sec`, subject to callback scheduling.

Example **provided XML launch file** (adjust point-cloud topic, frame, and range to
match your own robot):

```bash
ros2 launch octomap_server octomap_mapping.launch.xml \
  decay_enabled:=true decay_timeout_sec:=10.0 decay_check_period_sec:=1.0
```

Or pass parameters when running the node independently:

```bash
ros2 run octomap_server octomap_server_node --ros-args \
  -p decay.enabled:=true -p decay.timeout_sec:=10.0 \
  -p decay.check_period_sec:=1.0
```

The supplied `params/default.yaml` is an optional template, **not automatically
loaded** by the XML launch. Your robot's own launch/config must pass the settings.

Change the timeout live:

```bash
ros2 param set /octomap_server decay.timeout_sec 15.0
ros2 param set /octomap_server decay.enabled false
ros2 param set /octomap_server decay.enabled true
```

Enabling decay at runtime only tracks **subsequent** occupied observations. Cells
from before it was enabled have no timestamps. Disabling clears tracking records,
not the octree. On reenable, only subsequent occupied hits are tracked.

## Mechanism

- Each accepted scan endpoint that updates a node as *occupied* refreshes a
  timestamp keyed by its finest-resolution OcTree key.
- Standard free-ray clearing still operates. Tracking is removed when a ray
  makes the corresponding voxel unoccupied.
- The timer expires occupied keys that have not received an occupied hit
  for the configured duration, using `deleteNode(key)` to return those keys
  to **UNKNOWN**. It does **not** mark them FREE: there was no direct clear-ray
  observation.
- A change republishes the occupancy octree, 3D visualizations and 2D
  projection. The 2D map is completely reprojected following a deletion,
  even when incremental projection is configured.
- The age uses the node's **ROS clock** (`use_sim_time` aware), sampled at scan
  *processing* time. The check callback is a wall timer. If `/clock` pauses,
  age does not advance. On a backward ROS clock jump, tracked timestamps
  from the previous clock epoch are reset when checked.
- Loading an OctoMap does not synthesize timestamps for its preloaded cells.
  However, future observations of preloaded cells **will** cause those keys to
  be tracked and potentially expired, so use static/dynamic map separation
  if you need a persistent background.

## Limitations and safety

**Voxel TTL cannot classify static vs. dynamic objects.** A wall, pillar, pallet,
stationary person, or still-present obstacle can expire if it stops producing
occupied hits. Sensor faults, occlusion, failed transforms, or a stopped input
stream can cause expired occupancies to become UNKNOWN with no evidence of
free space. Do not interpret UNKNOWN as clear; configure Nav2/local collision
monitoring conservatively and maintain independent obstacle sensing and stops.

The in-memory timestamp hash table grows with the number of recently observed
occupied voxel keys. Many expirations in the same check can cause a CPU spike
from per-voxel octree operations and complete map republishing. This is a minimal
implementation, not a production large-map temporal occupancy framework.

## Hardware testing checklist

1. Start in a simulator or at low speed with motion inhibited. Enable decay.
2. Show an obstacle to the sensor; verify occupied voxels appear.
3. Stop observing the cell; confirm it becomes **UNKNOWN** after the timeout,
   including when no point clouds arrive.
4. Observe the same cell frequently; confirm hits refresh its expiration.
5. Test standard ray clearing and map reset; neither should leave stale TTL
   records or markers.
6. Test `incremental_2D_projection:=true`, paused/backward `/clock`, no-scan
   periods, and a fully empty map with subscriptions to binary/full/2D/markers.
7. Repeat at realistic voxel counts and measure map-publish latency and CPU.

Build and validation of the patch must be performed on an actual ROS 2
Humble/OctoMap workspace. This editing environment does not have ROS 2 or
OctoMap development headers, so no compiled or real-robot tests were run here.

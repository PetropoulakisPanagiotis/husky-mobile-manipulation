# hsky_vlm_rqt — ROS 2 Humble inspection panel

An **rqt Python plugin** for the existing `hsky_vlm_interfaces/srv/DescribeImage`
service. Enter a service name and text prompt, press **Run inspection**, and view:

- **Answer**: the VLM's text output;
- **Image**: the exact image carried in the ROS 2 service response;
- **Status/message**: whether generation completed, failed, was unavailable or timed out.

The plugin **does not subscribe to the camera** or run SmolVLM. The existing
`hsky_vlm_engine.camera_node` handles one-shot capture, inference, and the service
response. There is **no extra result topic** and no change to `DescribeImage.srv`.

## Dependencies

Ubuntu 22.04 / ROS 2 Humble (GUI machine):

```bash
sudo apt update
sudo apt install -y \
  ros-humble-rqt-gui ros-humble-rqt-gui-py \
  ros-humble-python-qt-binding python3-pyqt5
```

Also requires ROS packages `rclpy` and **`hsky_vlm_interfaces`**, which must be
built and sourced in the workspace. You do **not** need PyTorch, Transformers,
OpenCV, or `cv_bridge` to run the panel. Inference remains in the camera node.

## Build in an existing workspace

From the repository root in a fresh terminal, use the system Python to build
only the panel and its dependencies in the optional VLM overlay.

```bash
source /opt/ros/humble/setup.bash
(cd ros2_ws && colcon --log-base log/vlm build \
  --base-paths src/mybotshop/hsky_vlm_engine --packages-up-to hsky_vlm_rqt \
  --build-base build/vlm --install-base install/vlm --symlink-install)
source ros2_ws/install/vlm/local_setup.bash
ros2 pkg prefix hsky_vlm_rqt
```

For a workspace with the following existing directory structure, the packages
may be installed inside `src/mybotshop/hsky_vlm_engine/`:

```text
ros2_ws/src/mybotshop/hsky_vlm_engine/
├── hsky_vlm_interfaces/    # existing
├── hsky_vlm_engine/        # existing
└── hsky_vlm_rqt/           # new
```

Do not leave a second copy of these packages elsewhere in `src/`.

## Run

[Build the engine](../hsky_vlm_engine/README.md#2-build-the-interface-and-engine)
on the camera host first. Start both terminals at the repository root.
Use the engine's virtual environment for the camera node.

```bash
# Terminal 1
source /opt/ros/humble/setup.bash
source ~/venvs/hsky_vlm/bin/activate
source ros2_ws/install/vlm/local_setup.bash
python3 -m hsky_vlm_engine.camera_node
```

Run the panel with ROS 2's **system Python / rqt Qt environment**; the GUI has
no torch imports:

```bash
# Terminal 2 (with a graphical display; no virtual environment needed)
source /opt/ros/humble/setup.bash
source ros2_ws/install/vlm/local_setup.bash
ros2 run hsky_vlm_rqt vlm_panel
```

Alternatively run `rqt` and choose **Plugins → HSKY Robotics → VLM Inspection**.
Or start with `rqt --standalone hsky_vlm_rqt/HskyVLMRqtPlugin`.

Defaults:

- **Service name:** `/hsky_vlm_camera/describe_image`
- **Prompt:** `Describe all visible objects inside the basket. Mention uncertainty.`

Press **Run inspection**. The server subscribes temporarily to
`/husky/basket_camera/color/image`, captures a fresh frame, unsubscribes,
performs inference, and replies with the answer and the original ROS image.
The panel displays the returned image, answer, and server `message`.

## Behavior and failure handling

- The panel calls `DescribeImage` **asynchronously** using the `rqt` managed
  ROS node; it polls the future with a Qt timer instead of calling `spin` or
  waiting synchronously on the GUI thread.
- The Run button is disabled for one outstanding request.
- An unavailable service produces a visible message and can be retried.
- There is a 300-second client-side timeout. Timing out does **not** cancel
  capture or inference at the server. A repeated request might return `BUSY`.
- On `success=false`, the panel displays the failure `message` and, if one was
  returned, the captured image.
- The panel supports `rgb8`, `bgr8`, `rgba8`, `bgra8`, and `mono8` previews,
  including padded image rows. Unsupported image encodings produce a preview
  warning but **do not erase the text answer**.
- It does not add camera topic selection or alter the service contract.
- `success=true` means **VLM inference succeeded**, not that material identity,
  handling safety, loading, or delivery has been verified.

If `rqt` cannot find the plugin, try `rqt --force-discover` after sourcing the
workspace. If running the panel on another computer, the matching interface
package must also be installed there and ROS 2 DDS discovery must work across
the network.

## Tests

```bash
cd ros2_ws/src/mybotshop/hsky_vlm_engine/hsky_vlm_rqt
python3 -m pytest -q tests
```

Tests verify input validation, image buffer checks, and plugin registration.
They do not replace a live Humble/rqt GUI test on the robot or workstation.

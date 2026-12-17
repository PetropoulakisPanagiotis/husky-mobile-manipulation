# hsky_vlm_engine v0.5.0 — ROS 2 Humble

A reusable CPU-first SmolVLM vision-language model (`HskyVLMEngine`) and an
**on-demand ROS 2 service** that accepts a prompt, captures a new Husky basket
camera image, and returns the answer and **original `sensor_msgs/Image` message**.
The VLM output is a *proposed visual description*, not proof that a payload is
correct, retained, safe, or delivered.

## Where to start

All three packages live in `ros2_ws/src/mybotshop/hsky_vlm_engine/`.

| Task | Entry point |
| --- | --- |
| Ask about a file | [image_demo](hsky_vlm_engine/main.py) and the [shared inference engine](hsky_vlm_engine/engine.py) |
| Capture a new frame | [Camera service](hsky_vlm_engine/camera_node.py) and [timestamp checks](hsky_vlm_engine/capture_policy.py) |
| Send a question | [CLI](hsky_vlm_engine/describe_client.py), [rqt](../hsky_vlm_rqt/) or [ROS topic question handler](hsky_vlm_engine/question_handler.py) |
| Check a message format | [Service](../hsky_vlm_interfaces/srv/DescribeImage.srv) and [result](../hsky_vlm_interfaces/msg/VlmResult.msg) |

## Service definition

`hsky_vlm_interfaces/srv/DescribeImage.srv`:

```srv
string prompt
---
bool success
string message
string prompt
string answer
sensor_msgs/Image image
```

The response has **no extra image-specific fields**. Standard `Image` fields
(`header`, `encoding`, `data`, `width`, `height`, etc.) remain part of the ROS
message. The returned `image` is the **original camera message captured for
that request**, rather than a re-encoded image. On capture failure it is an
empty default image; on inference failure it contains the captured image if
one was acquired. `success=true` means an answer was generated, **not** that
an object or transport requirement has been verified.

## 1. Install dependencies on Ubuntu 22.04 with ROS 2 Humble and Python 3.10

Run the commands below from the repository root.

```bash
sudo apt update
sudo apt install -y \
  python3-venv python3-colcon-common-extensions python3-opencv \
  ros-humble-rosidl-default-generators ros-humble-cv-bridge \
  ros-humble-sensor-msgs ros-humble-ros2interface

source /opt/ros/humble/setup.bash
python3 -m venv --system-site-packages ~/venvs/hsky_vlm
source ~/venvs/hsky_vlm/bin/activate
python3 -m pip install --upgrade pip
python3 -m pip install torch --index-url https://download.pytorch.org/whl/cpu
python3 -m pip install -r ros2_ws/src/mybotshop/hsky_vlm_engine/hsky_vlm_engine/requirements-cpu.txt
```

The `--system-site-packages` option exposes ROS 2's APT-installed Python
bindings in the venv; `numpy<2` is used for compatibility with the usual
Humble `cv_bridge` Python bindings. Check interpreter and dependency versions
if ROS/PyTorch imports conflict.

The first model inference may download weights from Hugging Face. Later calls
use the local cache. Do not use a live mission to benchmark first download or
cold start latency.

## 2. Build the interface and engine

Build this optional overlay in a fresh terminal from the repository root.
It only needs Humble. The `vlm` directory is separate from the platform builds.
Run colcon with the virtual environment's Python so the engine can import its dependencies.

```bash
source /opt/ros/humble/setup.bash
source ~/venvs/hsky_vlm/bin/activate
(cd ros2_ws && python3 "$(command -v colcon)" --log-base log/vlm build \
  --base-paths src/mybotshop/hsky_vlm_engine --packages-up-to hsky_vlm_engine \
  --build-base build/vlm --install-base install/vlm --symlink-install)
source ros2_ws/install/vlm/local_setup.bash
ros2 interface show hsky_vlm_interfaces/srv/DescribeImage
```

## 3. Inspect a saved image

The offline demo needs no camera node. Run once with the default prompt or
ask several questions about the same image. Interactive mode loads the model
and image once. Enter an empty line or `q` to finish.

```bash
ros2 run hsky_vlm_engine image_demo --image /absolute/path/to/test_image.jpg
ros2 run hsky_vlm_engine image_demo --image basket.png --interactive \
  --prompt "What can you see in the basket? Which objects are uncertain?"
```

For a Python application, use the same engine directly.

```python
from hsky_vlm_engine import HskyVLMEngine

vlm = HskyVLMEngine()       # Load once and reuse.
answer = vlm.generate(
    image="/absolute/path/to/test_image.jpg",
    prompt="What construction materials are visible?",
)
print(answer)
```

You can also pass a `PIL.Image.Image` into `generate()`.

## 4. On-demand camera: request prompt, receive answer + raw ROS image

The default camera topic is `/husky/basket_camera/color/image`.

1. When idle, **the VLM node has no camera subscription**.
2. On a valid `DescribeImage` request, it creates a temporary subscriber with
   sensor-data QoS.
3. It waits up to 5 seconds (configurable) for the first image whose ROS
   `header.stamp` is **after the request started**, matches the node's ROS time
   domain, is recent, and is not unacceptably future-dated.
4. It destroys the camera subscription **before** running inference.
5. SmolVLM receives the newly captured image and the **request's prompt**.
6. The **same service call** returns `success`, `message`, echoed `prompt`,
   generated `answer` and the original captured `sensor_msgs/Image`.

The request remains active during capture **and** CPU inference. The service
callback is on a `MultiThreadedExecutor` with a reentrant callback group, so
camera callbacks can execute while it waits. Concurrent requests are rejected
as `BUSY`; they do not overlap. On failure, `success=false` and `message`
explains why. ROS clock or camera stamp mismatches cause capture failure, not
blind acceptance.

Start the robot's camera driver separately. For the camera node and each client,
source Humble, the virtual environment and the VLM overlay as shown here.

```bash
source /opt/ros/humble/setup.bash
source ~/venvs/hsky_vlm/bin/activate
source ros2_ws/install/vlm/local_setup.bash
ros2 launch hsky_vlm_engine hsky_vlm_camera.launch.py
```

### Recommended way to call it (avoids printing megabytes of raw pixels)

```bash
ros2 run hsky_vlm_engine describe_client \
  --prompt "Describe the objects visible in the basket." \
  --save-image /tmp/hsky_vlm_capture.png \
  --timeout 300
```

This prints the prompt, text answer and success/error, and saves the response
image as PNG. The original service field is still `sensor_msgs/Image` (not a
`CompressedImage`). The PNG is an optional lossless file produced by the client.

You can also call the native ROS 2 service directly:

```bash
ros2 service call /hsky_vlm_camera/describe_image \
  hsky_vlm_interfaces/srv/DescribeImage \
  "{prompt: 'Describe the visible contents of the basket.'}"
```

**Warning:** `ros2 service call` prints the entire raw image data in its
response, which can make a huge terminal dump. Prefer `describe_client`.

### Parameters

```bash
ros2 launch hsky_vlm_engine hsky_vlm_camera.launch.py \
  capture_timeout_seconds:=8.0 cpu_threads:=4 max_new_tokens:=128
```

Other node parameters (pass using `--ros-args -p` if running `camera_node`):

- `image_topic` — topic for `sensor_msgs/msg/Image`
- `max_image_age_seconds` — default 2.0 s
- `max_future_skew_seconds` — default 0.2 s
- `max_prompt_chars` — default 4096 characters

The node clock must use the same time domain as the camera's `header.stamp`,
including when using `use_sim_time`. The image's *standard* header is
preserved in the service response even though no extra metadata fields are
included in `DescribeImage.srv`.

## 5. Errors and limitations

- `INVALID_PROMPT` — empty or too-long prompt. No camera subscription started.
- `BUSY` — another request is capturing or inferencing.
- `CLOCK_UNAVAILABLE` — ROS time is uninitialized (e.g., sim time not started).
- `CAPTURE_TIMEOUT` — no valid post-request frame received before timeout.
- `CAPTURE_FAILED` — failure to create/use the temporary subscription.
- `UNSUBSCRIBE_FAILED` — subscriber cleanup failed. Node must be restarted.
- `INFERENCE_FAILED` — model load, image conversion, or generation failure.
- `SHUTTING_DOWN` — node is closing.

**Synchronous service limitations:** no feedback/cancellation; first model
load can take longer than subsequent requests. The CLI timeout does **not**
cancel a running server-side inference. An indefinitely hung model may prevent
clean shutdown; recover at the node/process level. For mission-level long,
cancellable work, consider a ROS 2 action later.

**Safety:** there is no base or manipulator control. VLM observations cannot
certify mass, hidden contents, retention, payload identity or delivery on their
own. Deterministic local robot motion and safety remain independent.

## 6. Local tests (no model download)

From the repository root, run the tests with the same Python environment.

```bash
cd ros2_ws/src/mybotshop/hsky_vlm_engine/hsky_vlm_engine
python3 -m unittest discover -s tests -v
```

The fake-ROS tests cover the service request/response flow, timestamps,
on-demand subscription lifecycle, retry and busy behavior, timeout,
unsubscribe failure and inference errors, plus the engine configuration and
fake-backend generation. They do **not** establish a real ROS 2 build, DDS
service behavior or inference performance on your actual NUC.

## 7. Changes from v0.2.0

- **BREAKING:** `std_srvs/Trigger` replaced with custom
  `hsky_vlm_interfaces/srv/DescribeImage`.
- **BREAKING:** `/hsky_vlm_camera/describe_latest` replaced with
  `/hsky_vlm_camera/describe_image`.
- **BREAKING:** no separate `/hsky_vlm_camera/description` topic: the service
  returns the complete result, including `sensor_msgs/Image`.
- The per-request prompt replaces the node-level fixed prompt for inspections.
- The offline demo and the camera node share `HskyVLMEngine.generate(image, prompt)`.

## 8. Optional rqt GUI (added alongside this version)

The accompanying `hsky_vlm_rqt` ROS 2 package provides a GUI to send a prompt
to the existing `/hsky_vlm_camera/describe_image` service and display the
returned image, text answer and success/error message. No VLM engine APIs,
service fields, or camera subscription behavior are modified for the GUI.
See the [rqt package](../hsky_vlm_rqt/).


## v0.4.0: successful inference result stream

Successful `DescribeImage` service requests also publish `hsky_vlm_interfaces/msg/VlmResult` on `/hsky_vlm_camera/result`, including original sensor_msgs/Image, prompt, answer, and unique result_id. Failure responses are not published on the topic. Requests from the rqt panel trigger the same publisher. Local ROS 2 subscribers can consume this result stream.

## 9. ROS topic question handler (v0.5.0)

The `question_handler` is an **additional ROS 2 node inside `hsky_vlm_engine`**.
No changes to the `DescribeImage` service or `VlmResult` interface are required.
It accepts a question from a ROS 2 publisher and calls the existing camera
service asynchronously:

```text
ROS publisher -> /husky/vlm_question (std_msgs/String)
  -> hsky_vlm_engine question_handler (async FIFO service client)
  -> /hsky_vlm_camera/describe_image (DescribeImage)
  -> camera_node publishes /hsky_vlm_camera/result (VlmResult)
```

Run the existing camera server (one terminal):

```bash
source /opt/ros/humble/setup.bash
source ~/venvs/hsky_vlm/bin/activate
source ros2_ws/install/vlm/local_setup.bash
# Keep the same ROS domain and middleware as the simulator.
python3 -m hsky_vlm_engine.camera_node
```

Run the question handler (second terminal with the **same** sourced environment):

```bash
python3 -m hsky_vlm_engine.question_handler
# Or: ros2 run hsky_vlm_engine question_handler
```

The existing VLM camera launch file can start both nodes together if desired:

```bash
ros2 launch hsky_vlm_engine hsky_vlm_camera.launch.py \
  start_question_handler:=true
```

For a robot under `/robot1`, pass `image_topic:=/robot1/basket_camera/color/image`
and `question_topic:=/robot1/vlm_question` to the launch command. Publish questions
on that same question topic.

The launch option defaults to `false`, so existing camera-only launch behavior
is unchanged. Use **one** question handler per question topic: ROS topics
broadcast to all subscribers, so two handlers could perform inference twice.

A direct ROS 2 topic check:

```bash
ros2 topic pub --once /husky/vlm_question std_msgs/msg/String \
  "{data: 'What objects are inside the basket?'}"
```

The handler logs `[QUESTION] service request sent` and `[ANSWER]` when the
service replies. A successful `DescribeImage` request already publishes
`/hsky_vlm_camera/result` in the **camera node**. The handler intentionally
**does not** publish the result a second time. Local subscribers can consume
the result topic; the direct service call remains available.

The handler queues at most 20 pending questions by default, processes requests
one at a time, waits without blocking the executor when the service is absent,
and retries `BUSY` responses (e.g. when rqt is already using the service).
It logs application errors (for example `CAPTURE_TIMEOUT` or
`INFERENCE_FAILED`) rather than fabricating a description. Configure via ROS
parameters: `question_topic`, `service_name`, `max_pending_questions`,
`max_prompt_chars`, `retry_busy_seconds`, and `max_service_error_retries`.

**Current protocol limitation:** `std_msgs/String` contains *only* the question.
It has no caller-supplied request ID. The generated `result_id` identifies a
successful result, not the originating topic message. Use the direct service
for request/response correlation, or define a separate correlated interface
if exact topic-based correlation is required.

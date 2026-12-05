# pl_detection

Python ArUco detector. Install binary-only requirements with `scripts/setup.sh`;
source `scripts/env.sh` to select the workspace-local wheel runtime.

Inputs: `/pl/camera/image_raw` (`sensor_msgs/Image`, default `input_transport=raw`)
or `/pl/camera/image_raw/compressed` (`sensor_msgs/CompressedImage`, `input_transport=compressed`), and `/pl/camera/camera_info`
(`sensor_msgs/CameraInfo`), best-effort, volatile, depth 1. Launch may remap them.
Outputs: `/pl/target_observation` (`pl_msgs/TargetObservation`) and `/pl/image_proc` (BGR8),
with the same QoS and original image timestamp. Optical axes are x right, y down,
z forward; `optical_frame` defaults to `camera_frame`, or input frame if empty.

Supported encodings: `rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8`. Row padding is
respected using `Image.step`; data length must equal height * step. All supported
channels are 8-bit, so byte order is irrelevant. Unsupported encodings and invalid
buffers are rejected without publishing a pose. Output owns its BGR buffer.

Parameters: `input_transport` (`raw` / `compressed`), `aruco_id`, `dictionary`, `marker_size` (meters), `optical_frame`.
The real/sim bringup profiles use `DICT_7X7_250` (14), outer ID 35 (0.90 m)
and inner ID 228 (0.10 m), concentric with the same printed orientation.
Sizes include the black border and exclude the external white margin. Gazebo
textures include 0.10 m white margin on each side, hence their plane is 1.10 m.
Regenerate both textures with `python3 scripts/generate_nested_marker.py`.

`small_marker_id` (default -1, disabled) enables two ID-specific detection passes
on the same unannotated image. This avoids OpenCV 4.10's nested-candidate parent
suppression. Each pass uses the selected marker's physical size for solvePnP.
The small marker must have a valid pose continuously for `small_marker_confirm_s`
(default 0.3 s) before it can contribute. A missing/invalid inner pose, a gap over
0.2 s, or duplicate/backward camera timestamps revoke approval and restart the
confirmation window. Frame rate does not change the confirmation duration.
With both poses available after approval, the small-marker weight ramps from 0 to
1 over `blend_duration_s` (default 0.5 s). Before approval, only the large pose is
published; if it is also absent, TargetObservation.detected is false and the
existing controller KF predicts without a new measurement. After approval, an
inner-only frame can be used immediately. Once fully switched, prefer the small
marker while it stays continuously visible. No old marker pose is held for mixing.
Time comes from camera headers, including simulation time.
Positions are blended in the common optical frame; orientations use normalized
shortest-hemisphere interpolation. This assumes the physical centers and printed
orientations coincide. It is not a general arbitrary marker-board transform.
One TargetObservation per frame goes to the existing single controller KF; neither
the flight FSM nor the filter state is changed by marker handover.

`/pl/detection/status` includes `marker_ids`, `marker_source` (large/blend/small/pending/none),
`small_marker_weight`, and `small_marker_approved`. Debug images show both outlines;
the HUD shows `Marker: LARGE`, `Marker: BLEND(0.45)`, or `Marker: SMALL` at bottom left.
The status topic is already part of flight logging, so the actual transition is
available in recorded JSON alongside the final blended position.
The first CameraInfo with nonzero fx is latched, matching the C++ baseline.
Restart after changing calibration or image resolution. Empty distortion arrays
retain the baseline's no-pose behavior; publish explicit zero distortion values
for a calibrated distortion-free camera.

Detection uses an ID-specific dictionary and subpixel corner refinement (other
ArucoDetector parameters retain their defaults), float32 marker corners,
undistortPoints followed by iterative solvePnP, and the original OpenCV quaternion
sign convention. Only the first matching target is published. Annotated images
are drawn/published only when raw or compressed debug subscribers exist, capped by
`debug_fps` (default 15). JPEG encoding runs only for `/pl/image_proc/compressed`
subscribers, with `jpeg_quality` (default 80). Detection and `/pl/target_observation` are
independent of debug subscriptions. `/pl/detection/status` publishes frame-level
JSON detection/pose metadata only when subscribed.

```bash
source scripts/env.sh
ros2 run pl_detection aruco_tracker --ros-args -r __node:=aruco_tracker -p marker_size:=0.5
python3 -m pytest -q src/pl_detection/test
```

TargetObservation is published for every decoded frame. Its header comes from the
camera image. detected is true only when a valid selected-marker pose is available.
Consumers must ignore pose when detected is false.

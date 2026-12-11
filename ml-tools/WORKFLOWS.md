# Tools workflow runbook

For the repository overview, active application paths, and canonical feed
ports/payloads, see the [project README](../README.md) and
[dashboard data-interface reference](../docs/data-interfaces.md).

> **Scope:** These workflows are for CARLA simulation, dashboard integration,
> and stationary test-bench work only. Do not use the lane-assist or
> emergency-braking outputs to test actuators on a moving kart.

Run commands from the `ml-tools/` directory unless a section says otherwise.

## Real-sensor observation

[`process/sensor_fusion/fusion-ml.py`](process/sensor_fusion/fusion-ml.py)
opens one USB camera and runs the existing TwinLiteNet and YOLO
models on the same 640x360 frame, then uses the lane estimator and `eb_core`
to associate YOLO boxes with STL-27L tracks. It does not launch the separate
nodes or send actuator commands. This is experimental observation software,
not a collision-avoidance system. Do not rely on its output for vehicle safety.

On the sensor Pi, with the existing ML environment active and the specified
model files under `~/gokart-tools/models`, plus `pyserial` and (for CAN) `python-can`:

```bash
cd ~/gokart-tools
# Stationary bench only; sends LiDAR and detections to the Mac or dashboard Pi.
python process/sensor_fusion/fusion-ml.py --dashboard-host RECEIVER_IP --snapshot-every 30

# Stationary dashboard demo: planner, on-demand ML debug, and latency together.
python process/sensor_fusion/fusion-ml.py --dashboard-host RECEIVER_IP --dashboard-demo

# Optional CAN telemetry observation:
python process/sensor_fusion/fusion-ml.py --can can0 --dashboard-host RECEIVER_IP
```

Omit `--dashboard-host` to record locally without transmitting; use `--max-frames 60`
for a bounded test. The default serial device is `/dev/ttyUSB0` at 921600 baud;
override with `--lidar-device` or `--lidar-baud`. Run `--help` for model paths
and geometry options. The default model files are under `models/yolo_opt/` and
`models/twinlite_opt/out/`; the ncnn `.param` and `.bin` files must be
provided separately if absent. Runs are written to `fusion-runs/<timestamp>/fusion.jsonl`;
`--snapshot-every` saves annotated JPEGs there. JSON lines include receipt
timestamps, lane estimates, YOLO boxes, LiDAR scans, tracked objects and
experimental planner output. They are not a synchronized raw-sensor replay.

The default stationary mode assumes zero motion; **do not use it while moving**.
`--can` reads VESC extended STATUS frames for IDs 1 and 2, using seven pole
pairs, a 30:9 gear ratio, 9.5-inch wheels and a 0.8 m track. Both RPM signs are
assumed positive forwards; verify these settings and configure `--left-sign`
or `--right-sign` if needed. Missing/stale CAN makes motion and planning
unavailable; yaw from wheel speeds is approximate and affected by slip.
Camera FOV defaults to 70.4 degrees, height to 3.5 feet, and camera and lidar
are assumed aligned on the centerline at the same forward position. The
planner's kart dimensions remain experimental defaults, not measured values.
The lidar reader includes only the front 180 degrees.

The sender uses the dashboard's existing UDP LiDAR port 5601 and detection
port 5602; on the receiving dashboard set `DASH_SENSOR_BIND_ADDRESS` to its
Ethernet IP (or `0.0.0.0` on a trusted network). This requires the updated
dashboard build; the old default binds only to localhost. Do not run competing
feed producers or `DASH_BEV_DEMO`. UDP has no authentication. The dashboard's
detection feed does not automatically clear objects if the sender crashes or
the network drops.

With `--dashboard-demo`, this same process also publishes the planner overlay
to UDP 5609 and answers ML Debug requests on UDP 5620 and 5622. Open ML Debug
with the sensor Pi's address to see the segmentation image and YOLO boxes.
The planner's speed and yaw are assumed zero; its target speed and control
indicators are illustrative only and no actuator commands are sent. The demo
requires `--dashboard-host` and cannot be combined with `--can`. It does not
run the separate bench service, which would compete for the same sensors.
Without a valid lane estimate it reports steering unavailable and a zero
target speed instead of drawing an invented lane. The service log includes
scan-point, planner-point, cluster, track and fused-track counts for diagnosis.

With `--dashboard-host`, the fusion process also sends optional timing
telemetry to UDP 5630 (`--latency-port` changes the port; `--no-latency`
disables it). Open the dashboard latency view to see camera wait,
segmentation, YOLO, fusion, LiDAR sample age, and planner time when available.
Segmentation and YOLO are sequential in this script; LiDAR sample age overlaps
them. Timing publication is separate from sensor output and does not control
the vehicle.

To preview the latency view without sensors, start the dashboard on the same
machine, then run:

```bash
python visualization/latency/latency_demo.py
```

Open **Settings > Latency**. The script sends synthetic timings and
empty detections to the default local ports 5630 and 5602, cycling through
green, yellow, and red producer values. Stop it with Ctrl+C. Do not rucd /path/to/CARLA_0.9.16/Dist/CARLA_Release
./CarlaUE4.sh -quality-level=Low -windowed -ResX=1280 -ResY=720n another
detection producer at the same time; with the CARLA bridge, use
`--no-detections`. Leave `DASH_BEV_DEMO` unset. These values are not real
measurements.

The measurements start when software receives the camera frame or completes
the latest LiDAR scan, not at camera exposure or at every LiDAR point. Tracker
history may include older scans. The dashboard shows the sensor's producer
total and p95 without requiring synchronized clocks. These exclude network
transfer, dashboard receive time and display rendering. This is diagnostic
instrumentation, not a safety assessment or a physical screen-display timing.
The dashboard's illustrative yellow and red thresholds default to 100 and
200 ms and can be changed with `DASH_LATENCY_YELLOW_MS` and
`DASH_LATENCY_RED_MS`; red must be greater than yellow. These values do not
define safe operating limits.

Capture and serial reading run in background threads; the two models and
tracker run sequentially on the newest frame. Slow inference can miss scans
or prevent the tracker from maintaining objects. Boxes are not associated
when the frame and latest scan receipt times differ by more than `--max-skew`
(0.25 s by default), or the frame is too old. These timestamps are not
camera-exposure or synchronized per-point timestamps, and passing the check
does not guarantee synchronized sensor data. Check the console's ages and
`box_match` status; a quiet or stale feed is not proof of a clear path.

CARLA drives the dashboard through a virtual CAN bus (`vcan0`). The bridge
([carla_vesc_bridge.py](ingest/simulated/carla/carla_vesc_bridge.py)) sends VESC-style status frames
for the left (ID 1) and right (ID 2) motors, and the dashboard reads them as if
they came from real VESC controllers.

### One-terminal desktop planner demo

Start CARLA and set up `vcan0` as described below, but do not start manual
control, another bridge, or another dashboard. The launcher requires a CARLA
world with no existing `hero`, the built `build/dashboard/appQMLCDash`, and
`.venv-carla` and `.venv-ml` environments. The latter needs `ncnn`, `numpy`,
and `opencv-python`; `.venv-carla` needs the matching CARLA Python package,
`python-can`, `numpy`, and `pillow`. From `ml-tools/`:

```bash
.venv-carla/bin/python process/simulated/desktop_setup.py
```

It launches the lane and YOLO models, simulated planner/driver, CAN bridge,
and dashboard. It checks that its local UDP ports are available, waits for a
CARLA hero through the bridge, and stops the other processes if a child fails,
the dashboard closes, or the planner finishes. Ctrl+C stops the pipeline.
Choose a different scenario, duration, spawn, or speed with `--help`. In
**Settings > ML Sensor Debug**, connect to `127.0.0.1`.
Each run writes to a new `process/emergency_braking_following/runs/desktop-*`
directory, printed at startup.

The launcher sets the dashboard to `vcan0`, loopback sensor feeds, and camera
port 5610 to avoid the lane model's port 5600. It also unlocks Settings at
simulated speeds; the override requires the Linux virtual `vcan0` interface
and is not for use on a moving kart. Detection icons come from the
planner's simulated LiDAR tracks, classified by YOLO when matched; the bridge's
CARLA ground-truth detections are disabled. The latency screen does not receive
fusion timings from this workflow. Do not run competing
feed producers: port checks cannot detect a UDP sender. This is simulation
only, not a moving-kart actuator test. CARLA and `vcan0` are not started or
stopped by the launcher. Detection output clears when LiDAR is stale or the
planner exits normally; the dashboard cannot automatically clear detections
if the planner crashes or is forcibly killed.

## One-time setup

```bash
# Python env (CARLA wheel is cp312 for 0.9.16)
cd ml-tools
uv venv --python 3.12 .venv-carla
source .venv-carla/bin/activate
# Point this to the CARLA 0.9.16 Python 3.12 wheel for your installation.
export CARLA_WHEEL=/path/to/carla-0.9.16-cp312-cp312-linux_x86_64.whl
uv pip install python-can pygame numpy \
  "$CARLA_WHEEL"

# Optional: CAN debugging tools
sudo apt install can-utils
```

## Every boot: virtual CAN bus

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
```

## Run (one terminal each)

**Terminal 1: CARLA server.** Wait for the map to finish loading.

```bash
export CARLA_ROOT=/path/to/CARLA_0.9.16
cd "$CARLA_ROOT/Dist/CARLA_Release"
./CarlaUE4.sh -quality-level=Low -windowed -ResX=1280 -ResY=720
```

**Terminal 2: drive the car** (spawns the `hero` vehicle; drive with W/A/S/D).

```bash
export CARLA_ROOT=/path/to/CARLA_0.9.16
cd /path/to/The-Better-Dashboard-/ml-tools
source .venv-carla/bin/activate
python "$CARLA_ROOT/PythonAPI/examples/manual_control.py"
```

**Terminal 3: CARLA to CAN bridge.**

```bash
cd /path/to/The-Better-Dashboard-/ml-tools
source .venv-carla/bin/activate
python ingest/simulated/carla/carla_vesc_bridge.py --iface vcan0
```

**Dashboard:** run `appQMLCDash` from Qt Creator (Projects > Run > Environment):

```
DASH_CAN_INTERFACE=vcan0
```

The bridge attaches a front camera to the `hero` vehicle. It defaults to
320x180 at 15 fps; the UDP port and JPEG contract are documented in the
[data-interface reference](../docs/data-interfaces.md). Install `pillow` and
`numpy` in the venv. Change the port with `--cam-port` and
`DASH_CAMERA_PORT`; disable with `--no-camera`.

It also attaches a single-plane LiDAR modelled on the STL-27L (1 channel,
21600 points/s, 25 m). Its UDP port and scan encoding are in the
[data-interface reference](../docs/data-interfaces.md); use `--lidar-port` or
`DASH_LIDAR_PORT` to change the port, or `--no-lidar` to skip it.

Detected objects are ground truth from CARLA: actors in the camera fan keep
their class, while the rest are `unknown`. See the data-interface reference
for the packet contract and [What The Kart Sees spec](../docs/what-the-kart-sees-spec.md)
for rendering behavior.
`DASH_BEV_DEMO=1` shows fake objects on the dash without the bridge.

For a second sensor Pi, set `DASH_SENSOR_BIND_ADDRESS=0.0.0.0` in the dashboard
app's run environment and pass the dashboard Pi's mDNS name or IP to the bridge,
for example `--cam-host dashboard.local`. That option sets the destination for
camera, LiDAR, and detection packets. The dashboard-side listeners remain
localhost-only by default; see [docs/boot2qt-can-deployment.md](../docs/boot2qt-can-deployment.md)
for the network exposure warning and mDNS setup requirement.

Leave `DASH_CAN_TEST_MODE` and `DASH_UI_SWEEP_TEST` unset. Both replace the live data.

## Checks

- `candump vcan0` should show frames `00000901` and `00000902`.
- Run only one bridge at a time. A leftover `--mock` bridge sends a synthetic sweep
  on the same IDs and mixes with the real values. Check with
  `ps aux | grep carla_vesc_bridge | grep -v grep`.
- `--mock` runs the bridge without CARLA, which is useful for testing the dashboard alone.

## Bridge options

`python ingest/simulated/carla/carla_vesc_bridge.py --help` lists them all. The main ones:

| Option | Default | Meaning |
|---|---|---|
| `--iface` | `vcan0` | CAN interface (`can0` on the Pi) |
| `--left-id`, `--right-id` | 1, 2 | Must match `DASH_LEFT_CONTROLLER_ID` / `DASH_RIGHT_CONTROLLER_ID` |
| `--wheel-radius` | 0.1207 m | Matches the speedometer's 9.5 in wheel |
| `--gear-ratio` | 30/9 | Matches the speedometer's gear teeth |
| `--max-current` | 60 A | Current at full throttle |
| `--cells`, `--capacity-ah` | 16, 20 | Battery model |
| `--role` | `hero` | CARLA vehicle `role_name` to follow |
| `--cam-width`, `--cam-height`, `--cam-fps`, `--cam-quality` | 320, 180, 15, 50 | Camera stream size and rate |
| `--cam-x`, `--cam-z` | 0.8, 1.5 m | Camera position on the vehicle |
| `--lidar-range`, `--lidar-pps`, `--lidar-hz` | 25 m, 21600, 10 | Lidar density and range |
| `--lidar-x`, `--lidar-z` | 0.3, 0.4 m | Lidar position on the vehicle |
| `--det-port`, `--det-hz`, `--det-range`, `--det-fov` | 5602, 25, 20 m, 160 | Ground-truth object stream to the BEV page |
| `--no-detections` | off | Skip the object stream |
| `--no-lidar` | off | Skip the lidar stream |
| `--no-camera` | off | Skip the camera stream |
| `--mock` | off | Synthetic drive cycle, no CARLA needed |

## ML camera harness (YOLO-FastestV2 + TwinLiteNet on CARLA frames)

[ml_camera_harness.py](visualization/camera/ml_camera_harness.py) is a standalone desktop check of YOLO-FastestV2 and
TwinLiteNet before they go into the dash (see [docs/ml-integration-spec.md](../docs/ml-integration-spec.md)).
It uses shared [camera frame readers](ingest/camera/frame_sources.py) and
[model inference](process/camera_models.py), like the lane and vision nodes.
It reads the bridge's camera JPEG stream (or a folder of images), runs either or both models, and shows boxes
(person, vehicle, bike, pole/barrier), the drivable area (green) and lane lines (red). It does not touch the dash.

Two backends:
- `--backend torch` (default): runs the `.pth` weights straight from the model repos. Use this first.
- `--backend ncnn`: runs converted `.param/.bin` files (the deployment format). Run it later on the same frames to compare against torch.

Upstream model repos (separate from this repository's `ml-tools/models/` utilities)
are looked up in `~/Desktop/gokart/models` (override with `ML_MODELS_DIR` or `--yolo-repo` / `--seg-repo`):
`yolo/Yolo-FastestV2` (weights `modelzoo/coco2017-0.241078ap-model.pth`, config `data/coco.data`) and
`twinlitenet/TwinLiteNet` (weights `pretrained/best.pth`). Override with `--yolo-pth`, `--yolo-data`, `--seg-pth`.

Use its own venv, separate from `.venv-carla` (Python 3.12 may not suit your ML packages):

```bash
python3 -m venv .venv-ml && source .venv-ml/bin/activate
pip install numpy opencv-python torch torchvision torchsummary   # torch backend (torchsummary is imported by the YOLO repo)
pip install ncnn                                                  # ncnn backend
```

Run (CARLA + bridge as above). The bridge default of 320x180 is too small for the networks. Use a larger frame
that still fits one UDP datagram (JPEG under 65000 bytes):

```bash
python ingest/simulated/carla/carla_vesc_bridge.py --iface vcan0 --cam-width 640 --cam-height 360 --cam-fov 70.4 --cam-quality 70 --cam-fps 10
python visualization/camera/ml_camera_harness.py --backend torch
# later, converted models:
python visualization/camera/ml_camera_harness.py --backend ncnn \
    --yolo-param yolo-fastestv2.param --yolo-bin yolo-fastestv2.bin \
    --seg-param twinlitenet_nano_int8.param --seg-bin twinlitenet_nano_int8.bin
```

- Port 5600 is shared with the dash. Close the dash, or start the bridge with `--cam-port 5610` and the harness with `--port 5610`.
- `--no-yolo` / `--no-seg` skip a model. For `ncnn`, a model is skipped when its files are not given.
- `--folder DIR [--loop]` replays saved images (repeatable runs, torch vs NCNN comparison). `--save-dir DIR` writes annotated frames. `--no-display` is headless and only prints per-frame timings.
- `--camera 0` reads directly from a USB webcam with OpenCV instead of UDP. It is also available in
  `process/lane_assist/seg_lane_node.py` and `process/emergency_braking_following/eb_vision_node.py`.
  Run one process per camera for now; multiple processes may not be able to open the same webcam.
  For example, from `ml-tools/`, with the exported Nano model:

  ```bash
  python visualization/camera/ml_camera_harness.py --backend ncnn --camera 0 --no-yolo --no-display \
    --seg-param models/twinlite_opt/out/nano_384x640.ncnn.param \
    --seg-bin models/twinlite_opt/out/nano_384x640.ncnn.bin --seg-width 640 --seg-height 384
  ```

  This tests inference, not model accuracy: the current segmentation preprocessing stretches frames
  rather than using the letterboxing used for the TwinLiteNetPlus parity check.
- Add `--profile-seg --max-frames 150` to report median and p95 timings for input wait,
  segmentation preprocessing, both ncnn output extractions, mask postprocessing, rendering/output,
  and the full frame loop. The first five frames are excluded by default (`--profile-warmup` changes this);
  reports use up to the latest 1000 frames. Input wait includes camera/UDP wait and decoding,
  not sensor exposure or the age of an already-buffered frame. ncnn evaluates lazily during extraction;
  the two output extractions share intermediate computation and are timed together.
- Use `--profile-yolo` for the same breakdown for ncnn YOLO; it can also be combined with
  `--profile-seg`. The YOLO-FastestV2 repository's bundled `sample/ncnn/model/` files use
  `--yolo-in input.1 --yolo-out 794,796` and the repository's `data/coco.data`; other
  exports may use different blob names.
- Other options: `--device cuda` (torch), `--yolo-conf`, `--seg-width/--seg-height` (default 640x360), `--all-classes` (show every COCO class).
- NCNN blob names: `--yolo-in`, `--yolo-out` (comma separated, stride 16 then 32), `--seg-in`, `--seg-out-da`, `--seg-out-ll`. Defaults are guesses, so set them to match your converted model.
- Timings are desktop-relative only. Measure real speed on the Pi 5.

### TwinLiteNetPlus BDD validation

The [parity and validation script](models/twinlite_opt/parity_check.py) can use separate directories
for images and the authors' drivable-area and lane-line PNG annotations. For example:

```bash
.venv-ml/bin/python -m models.twinlite_opt.parity_check --config nano \
  --param models/twinlite_opt/out/nano_384x640.ncnn.param \
  --bin models/twinlite_opt/out/nano_384x640.ncnn.bin \
  --images /path/to/bdd100k_images_100k/100k/val \
  --da-labels /path/to/da_seg_annotations/bdd_seg_gt/val \
  --ll-labels /path/to/ll_seg_annotations/bdd_lane_gt/val \
  --limit 50
```

Omit `--limit` for the whole validation set. The limit selects files in sorted order, not a random
sample. The script compares the original and converted models on up to eight images, then evaluates
each selected labelled image for both models. It matches the upstream preprocessing and metric
formulas but averages per image (equivalent to upstream validation with batch size 1); the upstream
default batch size is 16. The reported subset results aren't directly comparable to the full paper
results. The script errors on missing labels rather than silently skipping images.
For another fixed-size export, pass matching `--height` and `--width` to the evaluator.
It removes the letterbox padding from the predicted class masks, then uses nearest-neighbor
resize to score them against the same 640x360 labels. This differs from upstream's native
384x640 evaluation; use the same images and settings when comparing resolutions.

Notes and caveats:
- The torch YOLO path was checked against the repo's own `img/000139_result.png`: same boxes and scores. YOLO takes the BGR image as is (no colour swap), TwinLiteNet takes RGB, both scaled 0..1.
- The NCNN YOLO path expects a model exported with the repo's `pytorch2onnx.py` (sigmoid/softmax baked in, two outputs). The included optimized model has been smoke-tested on a synthetic frame, not validated for accuracy.
- The NCNN TwinLiteNet path assumes two outputs of 2-channel logits (class 1 = drivable / lane). **Untested.** The torch TwinLiteNet path runs but its masks have not been checked on road images.
- The torch run assumes the plain FP32 TwinLiteNet. A Nano or QAT checkpoint needs its own model class.
- CARLA's rendering is a poor stand-in for a real camera. Use it to catch plumbing errors (colour order, scaling, class mapping, mask orientation, INT8 vs FP32 drift), not to judge accuracy.

## Physical STL-27L serial test

On the Pi, stop any other program using the lidar port, then run
`python3 ingest/lidar/test_lidar_sensor.py /dev/ttyUSB0` from the tools
directory (replace the device with the actual serial port). The standalone
Linux test uses the dashboard reader's 921600 baud,
8N1 settings and reports valid packets, CRC errors and nonzero distance returns
for 10 seconds. Use `--seconds 20` to change the duration. A passing test
confirms serial data and nonzero distances, not calibration or safety behavior.

## Lidar harness (real STL-27L parser + lidar pipeline on CARLA scans)

[lidar_harness.py](visualization/lidar/lidar_harness.py) drives the production lidar code from the CARLA bridge and shows what it detects.
It does not touch the dash. Data path:

```
CARLA scan (UDP 5601)  or  --synthetic scene
   -> accumulate to full 2160-ray revolution, add range noise, apply 0.03-25 m limits
   -> encode as real 47-byte STL-27L packets (CRC8)
   -> lidarHarnessCli (C++): Backend/stl27lreader.cpp (framing, CRC, angles, mount yaw/mirror, masks)
                             Backend/lidarpipeline.cpp (20 m mask, body mask, clustering, 3-of-5 persistence, Kalman tracker)
   -> JSON per revolution -> OpenCV top-down view + score against bridge ground truth (UDP 5602)
```

Build the C++ driver once (needs Qt Core + SerialPort only, not the whole dash):

```bash
cmake -S visualization/lidar -B ../build/ml-tools/lidar_harness -G Ninja -DCMAKE_PREFIX_PATH=$HOME/Qt/6.x.y/gcc_64
cmake --build ../build/ml-tools/lidar_harness      # if the compiler fails with missing std headers, add -j1
```

Run (python env needs numpy and opencv-python, e.g. `.venv-ml`):

```bash
python visualization/lidar/lidar_harness.py --synthetic                          # no CARLA: moving person, cars, pole, cone, wall
python visualization/lidar/lidar_harness.py                                      # live: bridge running with its lidar + detection streams
python visualization/lidar/lidar_harness.py --synthetic --no-display --score     # headless, exit code 1 if thresholds fail
```

- Live mode binds UDP 5601 (scans) and 5602 (ground truth), shared with the dash. Close the dash or move the bridge
  to other ports (`--lidar-port`, `--det-port` on both sides).
- Kart body rectangle comes from `UI/Dashboard/dashboard/KartGeometry.js`. Sensor-angle self-hit wedges: `--mask FROM,TO` (repeatable).
- `--mount-yaw DEG` and `--mirrored` are applied in both the encoder and the C++ reader, so non-default values must give identical results.
- Sensor model: `--noise` (m, default 0.015), `--min-m`, `--max-m`, `--dropout`; `--corrupt P` drops/bit-flips a fraction of packets to exercise the CRC and resync path.
- Pipeline tuning without rebuilding: `--set gateM=2 --set persistHits=2` (see `LidarPipeline::Params`).
- Colours: green T = confirmed track (arrow = velocity above 0.3 m/s), red T = false positive, circle/box = ground truth (red = missed), blue box = cluster. Keys: `q` quit, space pause, `s` save PNG.
- Score: precision, recall, position error, velocity error, ID switches, detection latency. A track matches a ground-truth object within `--gate` plus the object's half-size. Objects are only "missed" after `--grace` scans.

Camera fusion (spec §4.5 steps 3-4):
- `--boxes gt|yolo|none`. `gt` projects ground truth into the cameras (test this first), `yolo` runs the shared camera model on UDP 5600 frames (single camera only, so use `--cam-layout single`), `none` is lidar only.
- `--cam-layout dual` (default) is two cameras at yaw ∓FOV/2 (left is negative, clockwise-positive) with edges meeting at 0°. Set `--cam-fov` (70.4) and `--cam-width` (640) to match the bridge.
- Each box becomes a bearing wedge (same-class boxes cut at the seam are merged). Match = angular IoU × sqrt(cluster-extent prior × box-width prior); greedy one-to-one, thresholds `minOverlap`, `minMatch` via `--set`.
- Track class is sticky: votes change only when a box matches, so the class survives leaving camera view. Classes: person, bike, vehicle, pole/barrier; cones map to pole/barrier (YOLO has no cone class).
- Size priors are first guesses (`kPriors` in `lidarpipeline.cpp`).
- Extra metrics: class_coverage, class_accuracy, fused_rate. `--min-class-acc` / `--min-class-cov` set thresholds for `--score` with `--boxes gt`.
- Box error injection for stress tests: `--box-miss`, `--box-confuse`, `--box-jitter`.
- The CLI reads framed stdin (1 type byte + u32 LE length + payload): type 0 = raw STL-27L bytes, type 1 = JSON boxes `{"scan":N,"boxes":[{cam,u0,u1,cls,conf}]}`.
- Not built: homography range fallback for boxes with no cluster, §4.6 smoothing, ego-motion compensation.

Caveats:
- `Backend/lidarpipeline.*` is new and not yet wired into the dash or `CMakeLists.txt`. Thresholds in it are first guesses (see the header).
- Track position is the centroid of the visible points, so for large objects it sits on the near face, not the centre. Position error against CARLA's actor centre includes that bias.
- Velocities are relative to the kart (no ego-motion compensation) while the bridge's ground-truth velocities are world-frame, so compare them only with the kart stationary.
- CARLA ground truth has no occlusion information, so objects hidden behind others count as misses in live mode. The synthetic scene counts only objects with at least 3 ray hits.
- CARLA delivers partial rotations per tick; the harness merges the last 0.25 s of returns into one revolution, which a real STL-27L does not need.

## Lane assist

The TwinLiteNet lane node and CARLA-only driver live in
[process/lane_assist/](process/lane_assist/README.md).

## Emergency braking and following

LiDAR-first braking/following with YOLO classes and the lane node's geometry:
[process/emergency_braking_following/](process/emergency_braking_following/README.md).

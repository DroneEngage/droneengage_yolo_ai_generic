# droneengage_yolo_ai_generic — overview, contract & layout

DroneEngage generic YOLO AI tracker plugin (`de_yolo_ai_generic`).
AI tracking/recognition provider for the DroneEngage system — receives
AI control commands from DroneEngage, runs YOLO inference (ONNX Runtime
on GPU/CPU, RKNN on Rockchip NPU, HailoRT on Pi5+Hailo8L), or takes
detections over UDP (IMX500 / rpicam-apps DE postprocessor), and reports
them back. `droneengage_yolo_ai` was renamed `droneengage_yolo_ai_obs`;
its hailo and imx500_udp sources also live here as `de_perceive`
backends.

## Observation contract

The module publishes `TYPE_AndruavMessage_AI_OBSERVATIONS` (6546,
`de_common/helpers/obs.hpp`): one message per processed frame carrying
detection of a **confirmed track** (`trk`, `cls`, `conf`, `box` top-left
`[0..1]`). Backends report everything they see every frame; the track stage
(`src/perceive/tracking_sink.hpp` over `de_common/helpers/track_manager.hpp`,
config group `"track"`) is the module's only temporal filter and confirms
tracks, so nothing is published before `confirm_hits` matched frames. No
best-box pick anywhere. Backends
implement `de::perceive::IPerceiveBackend` (`src/perceive/perceive_backend.hpp`,
*observations out*, no image types); the module selects one with the
required config key `"backend"`: `"onnx"`, `"imx500_udp"` (detections over
UDP on `external_ai_feed_port`, no video/model), `"litert"` (LiteRT/TFLite,
GPU accelerator with logged CPU fallback; `.tflite` `model_path`,
`"use_gpu"` config key — see `wiki/litert-backend.md`), `"hailo"`, or
`"rknn"` (when compiled in).

Frame input is V4L2 by default; `camera.source: "framebus"` +
`frame_bus_socket` (or `frame_bus_channel` + `frame_bus_socket_dir`)
makes the video backends consume a **de_capture channel socket**
(CA-0066, `src/perceive/framebus_channel.hpp` — a port of the group-B
consumer protocol; the vendored `CFrameBusClient` speaks the producer
handshake so it cannot be reused). Detections can also reach de_camera's
overlay via `CAMERA_OVERLAY_ACTION` (6539) when `de_camera_draw` is on.

Integration test:
`BUILD_TESTS=ON` then `make run_perceive_tests` (needs the `models/yolo11n/` model package — `manifest.json` inside);
`test/test_perceive_hailo_obs` (NMS->obs builder) and
`test/test_perceive_imx500_udp` (recorded UDP packet -> obs) run on x86.
On hosts whose `/usr/local` OpenCV needs a CUDA cmake config, pass
`OpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4` to `./build.sh`.

## Config

- `de_perceive.config.module.json` — module config (ONNX backend,
  WebClient UI).
- `de_yolo_ai_generic_rknn.config.module.json` — RKNN variant config
  (`"backend": "rknn"`; same `de_perceive` binary).
- `de_perceive.config.local` — instance identity.

Settings that must match other modules (full list:
`../.agents/wiki/agents_config.md` → *Unit consistency checklist*):

- **`cam_id`** — must equal the `cam_id` of a `de_camera` `camera_list`
  entry. The overlay (6539) goes to target `t` = this `cam_id`; de_camera
  drops a target that matches no camera, with no log line. Symptom: the
  WebClient AI eye turns red but no box shows on the video. The start
  log prints it: `backend:… cam_id:… de_camera_draw:…`.
- **Bus socket folder** — `main.cpp` does not pass `unix_socket_dir` to
  `cModule.init`, so that key has no effect here. The folder comes only
  from `DE_UNIX_SOCKET_DIR`, else `/run/de_comm` / `/tmp/de_comm`. On a
  unit with its own folder, start it as
  `DE_UNIX_SOCKET_DIR=/tmp/de_comm_<unit> ./de_perceive -c …`. Symptom
  when wrong: `sendto failed: No such file or directory` and
  AI-Generic-Detection shows OFFLINE. Check the `CModule::init - Using
  Unix socket. broker:…` log line.
- **After a restart** detection starts with `Loaded 0 allowed class
  indices`; turn detection on again from the WebClient.

## Source layout & docs

`src/` — `main.cpp` (single entry; backend picked by config),
`perceive/` (module + backend contract; `perceive/backends/onnx/`,
`perceive/backends/imx500_udp/`, `perceive/backends/litert/` — the
LiteRT backend plus its vendored C API headers under `include/` —
`perceive/backends/hailo/` — `hailo_nms_obs.hpp` is the Hailo-free obs
builder used by x86 tests —
and `perceive/backends/rknn/` for Rockchip NPU), plus
`perceive/framebus_channel.hpp` (de_capture channel client, CA-0066),
`perceive/tracking_sink.hpp` + `model_package.hpp`,
`perceive/perceive_capabilities.hpp` (capability advert),
`perceive/thermal_governor.*`, `video.*`, `helpers/`, `de_common/`
(vendored), `defines.hpp`, `version.hpp`. `test/` — tests (built when
`BUILD_TESTS=ON`); `test_module.sh` runs the module standalone. `wiki/`
— `messages-documentation.md`, `litert-backend.md` (AN-0203 deps,
conversion and phone numbers), `model-package-format.md` (the
`models/<name>/manifest.json` package schema). `resources/`, `models/`
— models/assets.
`GPU_ACCELERATION_SETUP.md`, `ONNX_INTEGRATION_README.md`,
`PERFORMANCE_OPTIMIZATION.md`, `IMPLEMENTATION_SUMMARY.md` — setup &
design docs.

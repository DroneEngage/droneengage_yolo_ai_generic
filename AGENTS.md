# AGENTS.md — droneengage_yolo_ai_generic

DroneEngage generic YOLO AI tracker plugin (`de_yolo_ai_generic`).
AI tracking/recognition provider for the DroneEngage system — receives
AI control commands from DroneEngage, runs YOLO inference (ONNX Runtime
on GPU/CPU, RKNN on Rockchip NPU, HailoRT on Pi5+Hailo8L), or takes
detections over UDP (IMX500 / rpicam-apps DE postprocessor), and reports
them back. `droneengage_yolo_ai` was renamed `droneengage_yolo_ai_obs`;
its hailo and imx500_udp sources also live here as `de_perceive`
backends.
See parent `../AGENTS.md` for the **virtual video device pipeline**
contract and `de_common` vendoring.

## Build

    ./build.sh                 # DEBUG (default; ONNX Runtime path)
    ./build_release.sh         # RELEASE
    ./build_ddebug.sh          # DEBUG + DDEBUG=ON
    ./build_rknn.sh            # Build de_perceive with the 'rknn' backend
                               # (PERCEIVE_BACKEND_ONNX=OFF, TEST_MODE=OFF)
    ./build_with_tests.sh      # DEBUG + BUILD_TESTS=ON

Out-of-source in `build/`. One binary: `bin/de_perceive` — the config key
`"backend"` selects onnx / imx500_udp / hailo / rknn.

### CMake options

- `USE_ONNX_GPU` (default ON) — enable ONNX Runtime CUDA support.
- `DDEBUG` (default OFF) — detailed debug.
- `BUILD_TESTS` (default OFF) — build test binaries under `test/`.
- `REQUIRE_RKNN_SDK` (default OFF) — fail the build when the RKNN SDK
  (`rknn_api.h` + `librknnrt`) is missing. Leave OFF to gracefully skip the
  `rknn` backend on non-Rockchip hosts.
- `TEST_MODE` (default ON on non-ARM hosts, OFF on aarch64/arm) — compile
  out the `hailo`, `imx500_udp` and `rknn` backends so the module builds on
  x86 dev machines without the hardware pieces.
- `PERCEIVE_BACKEND_IMX500_UDP` (default ON) — UDP-detection backend;
  portable (plain sockets), forced OFF by `TEST_MODE`.
- `PERCEIVE_BACKEND_HAILO` / `REQUIRE_HAILO_RT` — the `hailo` backend is
  compiled when HailoRT (`hailo/hailort.hpp` + `libhailort`) is found and
  `TEST_MODE` is OFF; `REQUIRE_HAILO_RT=ON` makes a missing HailoRT a
  configure error.
- `PERCEIVE_BACKEND_RKNN` (default ON) — the `rknn` backend is compiled
  when the RKNN SDK is found and `TEST_MODE` is OFF;
  `REQUIRE_RKNN_SDK=ON` makes a missing SDK a configure error.
- Auto-increment build number from `.version` on RELEASE
  (MAJOR.MINOR.BUGFIX.BUILD). Bump via `MAJOR_VERSION`/`MINOR_VERSION`/
  `BUGFIX_VERSION` in `CMakeLists.txt`.
- When ONNX Runtime is found, defines `ONNX_RUNTIME_AVAILABLE` and
  `USE_ONNX_GPU`.

### Dependencies

OpenCV 4+, Threads, ONNX Runtime (install via
`./install_onnx_runtime.sh`), RKNN SDK for the `rknn` backend (optional,
gated by `REQUIRE_RKNN_SDK`), HailoRT for the `hailo` backend
(`sudo apt install hailort`, Raspberry Pi OS repo; optional, auto-detected).
Models: `best.onnx`, `yolo11n.onnx`, `models/`; `yolov8s.hef` for Hailo
(copy from `droneengage_yolo_ai_obs`).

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
UDP on `external_ai_feed_port`, no video/model), `"hailo"`, or `"rknn"`
(when compiled in). Integration test:
`BUILD_TESTS=ON` then `make run_perceive_tests` (needs `models/yolo11n.onnx`);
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

## Source layout & docs

`src/` — `main.cpp` (single entry; backend picked by config),
`perceive/` (module + backend contract; `perceive/backends/onnx/`,
`perceive/backends/imx500_udp/`, `perceive/backends/hailo/` —
`hailo_nms_obs.hpp` is the Hailo-free obs builder used by x86 tests —
and `perceive/backends/rknn/` for Rockchip NPU), `helpers/`, `de_common/`
(vendored), `defines.hpp`, `version.hpp`. `test/` — tests (built when
`BUILD_TESTS=ON`); `test_module.sh` runs the module standalone. `wiki/`
— `messages-documentation.md`. `resources/`, `models/` — models/assets.
`GPU_ACCELERATION_SETUP.md`, `ONNX_INTEGRATION_README.md`,
`PERFORMANCE_OPTIMIZATION.md`, `IMPLEMENTATION_SUMMARY.md` — setup &
design docs.

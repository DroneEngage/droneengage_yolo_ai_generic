# AGENTS.md — droneengage_yolo_ai_generic

DroneEngage generic YOLO AI tracker plugin (`de_yolo_ai_generic`).
AI tracking/recognition provider for the DroneEngage system — receives
AI control commands from DroneEngage, runs YOLO inference (ONNX Runtime
on GPU/CPU, or RKNN on Rockchip NPU), and reports detections back.
Portable counterpart to `droneengage_yolo_ai` (which is Hailo-specific).
See parent `../AGENTS.md` for the **virtual video device pipeline**
contract and `de_common` vendoring.

## Build

    ./build.sh                 # DEBUG (default; ONNX Runtime path)
    ./build_release.sh         # RELEASE
    ./build_ddebug.sh          # DEBUG + DDEBUG=ON
    ./build_rknn.sh            # Build the RKNN (Rockchip NPU) app target
    ./build_with_tests.sh      # DEBUG + BUILD_TESTS=ON

Out-of-source in `build/`. Binaries: `bin/de_perceive` (ONNX backend),
`bin/de_yolo_generic_rknn` (RKNN).

### CMake options

- `USE_ONNX_GPU` (default ON) — enable ONNX Runtime CUDA support.
- `DDEBUG` (default OFF) — detailed debug.
- `BUILD_TESTS` (default OFF) — build test binaries under `test/`.
- `BUILD_RKNN_APP` (default ON) — build the separate RKNN app target
  (`de_yolo_generic_rknn` from `src/main_rknn.cpp`).
- `REQUIRE_RKNN_SDK` (default OFF) — fail the build when the RKNN SDK is
  missing. Leave OFF to gracefully skip the RKNN target on non-Rockchip
  hosts.
- Auto-increment build number from `.version` on RELEASE
  (MAJOR.MINOR.BUGFIX.BUILD). Bump via `MAJOR_VERSION`/`MINOR_VERSION`/
  `BUGFIX_VERSION` in `CMakeLists.txt`.
- When ONNX Runtime is found, defines `ONNX_RUNTIME_AVAILABLE` and
  `USE_ONNX_GPU`.

### Dependencies

OpenCV 4+, Threads, ONNX Runtime (install via
`./install_onnx_runtime.sh`), RKNN SDK for the RKNN target (optional,
gated by `REQUIRE_RKNN_SDK`). Models: `best.onnx`, `yolo11n.onnx`,
`models/`.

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
required config key `"backend"` (`"onnx"`). Integration test:
`BUILD_TESTS=ON` then `make run_perceive_tests` (needs `models/yolo11n.onnx`).
On hosts whose `/usr/local` OpenCV needs a CUDA cmake config, pass
`OpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4` to `./build.sh`.

## Config

- `de_perceive.config.module.json` — module config (ONNX backend,
  WebClient UI).
- `de_yolo_ai_generic_rknn.config.module.json` — RKNN variant config.
- `de_perceive.config.local` — instance identity.

## Source layout & docs

`src/` — `main.cpp` (ONNX entry), `main_rknn.cpp` (RKNN entry),
`perceive/` (module + backend contract; `perceive/backends/onnx/`), `yolo_generic_rknn/`, `helpers/`, `de_common/`
(vendored), `defines.hpp`, `version.hpp`. `test/` — tests (built when
`BUILD_TESTS=ON`); `test_module.sh` runs the module standalone. `wiki/`
— `messages-documentation.md`. `resources/`, `models/` — models/assets.
`GPU_ACCELERATION_SETUP.md`, `ONNX_INTEGRATION_README.md`,
`PERFORMANCE_OPTIMIZATION.md`, `IMPLEMENTATION_SUMMARY.md` — setup &
design docs.

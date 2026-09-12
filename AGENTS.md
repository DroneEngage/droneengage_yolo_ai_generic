# AGENTS.md — drone_engage_yolo_ai_generic

DroneEngage generic YOLO AI tracker plugin (`de_yolo_ai_generic`).
AI tracking/recognition provider for the DroneEngage system — receives
AI control commands from DroneEngage, runs YOLO inference (ONNX Runtime
on GPU/CPU, or RKNN on Rockchip NPU), and reports detections back.
Portable counterpart to `drone_engage_yolo_ai` (which is Hailo-specific).
See parent `../AGENTS.md` for the **virtual video device pipeline**
contract and `de_common` vendoring.

## Build

    ./build.sh                 # DEBUG (default; ONNX Runtime path)
    ./build_release.sh         # RELEASE
    ./build_ddebug.sh          # DEBUG + DDEBUG=ON
    ./build_rknn.sh            # Build the RKNN (Rockchip NPU) app target
    ./build_with_tests.sh      # DEBUG + BUILD_TESTS=ON

Out-of-source in `build/`. Binaries: `bin/de_yolo_generic` (ONNX),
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

## Config

- `de_yolo_ai_generic.config.module.json` — module config (ONNX variant,
  WebClient UI).
- `de_yolo_ai_generic_rknn.config.module.json` — RKNN variant config.
- `de_yolo_ai_generic.config.local` — instance identity.

## Source layout & docs

`src/` — `main.cpp` (ONNX entry), `main_rknn.cpp` (RKNN entry),
`yolo_generic/`, `yolo_generic_rknn/`, `helpers/`, `de_common/`
(vendored), `defines.hpp`, `version.hpp`. `test/` — tests (built when
`BUILD_TESTS=ON`); `test_module.sh` runs the module standalone. `wiki/`
— `messages-documentation.md`. `resources/`, `models/` — models/assets.
`GPU_ACCELERATION_SETUP.md`, `ONNX_INTEGRATION_README.md`,
`PERFORMANCE_OPTIMIZATION.md`, `IMPLEMENTATION_SUMMARY.md` — setup &
design docs.

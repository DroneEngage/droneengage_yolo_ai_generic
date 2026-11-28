# droneengage_yolo_ai_generic — build

    ./build.sh                 # DEBUG (default; ONNX Runtime path)
    ./build_release.sh         # RELEASE
    ./build_ddebug.sh          # DEBUG + DDEBUG=ON
    ./build_rknn.sh            # Build de_perceive with the 'rknn' backend
                               # (PERCEIVE_BACKEND_ONNX=OFF, TEST_MODE=OFF)
    ./build_with_tests.sh      # DEBUG + BUILD_TESTS=ON

Out-of-source in `build/`. One binary: `bin/de_perceive` — the config key
`"backend"` selects onnx / imx500_udp / litert / hailo / rknn.
`DE_SIM_BUILD=ON` also builds `bin/de_perceive_sim`; `DE_ANDROID=ON`
builds an Android shared library instead.

## CMake options

- `USE_ONNX_GPU` (default ON) — enable ONNX Runtime CUDA support.
- `DE_ANDROID` (default OFF) — Android shared-library build.
- `DE_SIM_BUILD` (default OFF) — also build `de_perceive_sim`.
- `DDEBUG` (default OFF) — detailed debug.
- `BUILD_TESTS` (default OFF) — build test binaries under `test/`.
- `REQUIRE_RKNN_SDK` (default OFF) — fail the build when the RKNN SDK
  (`rknn_api.h` + `librknnrt`) is missing. Leave OFF to gracefully skip the
  `rknn` backend on non-Rockchip hosts.
- `TEST_MODE` (default ON on non-ARM hosts, OFF on aarch64/arm) — compile
  out the `hailo`, `imx500_udp` and `rknn` backends so the module builds on
  x86 dev machines without the hardware pieces.
- `PERCEIVE_BACKEND_ONNX` (default ON) — ONNX Runtime backend; needs the
  ONNX Runtime install.
- `PERCEIVE_BACKEND_LITERT` (default ON) — LiteRT/TFLite backend (C API
  dlopen'd; see `wiki/litert-backend.md`).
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

## Dependencies

OpenCV 4+, Threads, ONNX Runtime (install via
`./install_onnx_runtime.sh`), RKNN SDK for the `rknn` backend (optional,
gated by `REQUIRE_RKNN_SDK`), HailoRT for the `hailo` backend
(`sudo apt install hailort`, Raspberry Pi OS repo; optional, auto-detected).
Models: `best.onnx`, `yolo11n.onnx`, `models/`; `yolov8s.hef` for Hailo
(copy from `droneengage_yolo_ai_obs`).

# AGENTS.md — droneengage_yolo_ai_generic

DroneEngage generic YOLO AI tracker plugin (`de_yolo_ai_generic`, binary
`bin/de_perceive`). AI tracking/recognition provider — runs YOLO inference
(ONNX Runtime on GPU/CPU, RKNN on Rockchip NPU, HailoRT on Pi5+Hailo8L) or
takes detections over UDP (IMX500 / rpicam-apps DE postprocessor).
C++17. See `../AGENTS.md` for the virtual video device pipeline contract
and `de_common` vendoring.

## Quickstart

    ./build.sh                 # DEBUG (default; ONNX Runtime path)
    ./build_rknn.sh            # rknn backend variant
    ./build_with_tests.sh      # DEBUG + BUILD_TESTS=ON

## Index — `.agents/wiki/`

Read only the file(s) the task needs — each file covers one topic.

| File | What it covers |
|---|---|
| [`agents_overview.md`](.agents/wiki/agents_overview.md) | module role, observation contract, config files, source layout |
| [`agents_build.md`](.agents/wiki/agents_build.md) | build scripts, CMake options, dependencies, models |

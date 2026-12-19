Status: DEMO — not supported for operations until DE-Pilot is finished.

[![Ardupilot Cloud EcoSystem](https://cloud.ardupilot.org/_static/ardupilot_logo.png "Ardupilot Cloud EcoSystem")](https://cloud.ardupilot.org "Ardupilot Cloud EcoSystem") **Drone Engage** is part of Ardupilot Cloud Eco System

------------

![Drone Engage Mavlink Module](resources/de_logo_title.png) 


# DroneEngage YOLO AI Generic Tracker Plugin

## Purpose

`de_yolo_ai_generic` is an AI tracking plugin module for the DroneEngage system.

Its role is to act as a **Tracker/Recognition provider** that:
- receives AI control commands from DroneEngage,
- runs YOLO-based object detection/tracking,
- publishes target location and tracker status messages back to the DroneEngage message bus.

This module is designed to be protocol-compatible with the existing DroneEngage AI recognition flow: it accepts and answers the GCS-facing message types (`1076`, `1077`), and publishes per-frame observations (`6546`) intermodule only (perceiver -> de_comm); `6546` never reaches the GCS.

## Where It Fits in DroneEngage

Inside the DroneEngage architecture, this module is registered as:
- module class: `MODULE_CLASS_A_RECOGNITION`
- module feature: `MODULE_FEATURE_AI_RECOGNITION`

It communicates through DroneEngage databus UDP channels and behaves as a pluggable tracking engine that can be enabled, disabled, queried for class list, or directed to track selected classes.

## Plugin Responsibilities

- Parse incoming control actions (`TYPE_AndruavMessage_AI_Recognition_ACTION`).
- Handle remote execute requests (`TYPE_AndruavMessage_RemoteExecute`).
- Send one observation frame per processed camera frame with every detection (`TYPE_AndruavMessage_AI_OBSERVATIONS`, 6546; see `de_common/helpers/obs.hpp`).
- Send tracking statuses and class list (`TYPE_AndruavMessage_AI_Recognition_STATUS`).

Main implementation files:
- `src/perceive/perceive_parser.cpp`
- `src/perceive/perceive_facade.cpp`
- `src/perceive/perceive_main.cpp`
- `src/perceive/perceive_backend.hpp` — the backend contract: *observations out*
- `src/perceive/backends/onnx/` — the ONNX backend (YOLO11/YOLO26)
- `src/perceive/backends/rknn/` — the RKNN backend (Rockchip NPU, .rknn models)
- `src/perceive/backends/imx500_udp/` — detections over UDP (IMX500/rpicam-apps)
- `src/perceive/backends/hailo/` — the HailoRT backend (Pi5+Hailo8L)

## Runtime Variants

One binary, `de_perceive` (entry `src/main.cpp`), hosts every backend; the
config key `"backend"` selects which one runs:

- `"onnx"` — ONNX/OpenCV path (YOLO11/YOLO26 .onnx models)
- `"rknn"` — RKNN/OpenCV path on Rockchip NPU (.rknn models; built only when
  the RKNN SDK is installed)
- `"imx500_udp"` — detections over UDP, no video/model
- `"hailo"` — HailoRT on Pi5+Hailo8L (.hef models)

## Build

From project root:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

Produced binaries are placed in `bin/`.

## Run

ONNX variant:

```bash
./bin/de_perceive -c ./de_perceive.config.module.json -b ./de_perceive.config.local
```

RKNN variant (same binary, different config):

```bash
./bin/de_perceive -c ./de_yolo_ai_generic_rknn.config.module.json -b ./de_perceive.config.local
```

Useful options:
- `-s` show hardware serial
- `-v` show version
- `-h` show help

## Configuration Notes

Key configuration fields include:
- UDP databus endpoints (`s2s_udp_*`)
- model path (`model_path`)
- supported class list (`class_names`)
- tracking pacing under `advanced_tracking`
- startup behavior (`auto_enable_detection`, and `auto_enable_classes`: the class
  labels detection starts on; empty = every class). These are the first-start
  and `perceive.restore` defaults. A `perceive.configure` that changes the
  class list or the detecting state saves them in `de_perceive.config.local`,
  and that saved state wins over the config defaults after a restart. The
  configure field `detecting:false` pauses detection without dropping
  `active_classes`; `detecting:true` resumes the same classes.
  `perceive.restore` clears the saved state.
- thermal governor under `thermal`: on Android it reads the device thermal
  status and raises `frame_stride` as heat increases. `pause_from` is the
  first status that pauses detection (`4` critical by default, `5` emergency,
  `6` shutdown, or `7` = never pause). Critical-or-hotter statuses below that
  threshold keep detection running at `frame_stride` x4. The runtime
  `perceive.configure` field `thermal_pause_from` changes the same threshold;
  values outside `4..7` are clamped.

JSON config files in this project intentionally use C-style comments.

## Exporting RKNN models

`tools/rknn_export/` rebuilds the `.rknn` models from the ONNX files in
`models/` in one step. Run it on an x86 host (RKNN Toolkit 2 is a Python
package and does not run on the board); only the resulting `.rknn` files
go to the RK3588.

```bash
python3 -m venv /tmp/rknn-venv && /tmp/rknn-venv/bin/pip install -r tools/rknn_export/requirements.txt
/tmp/rknn-venv/bin/python tools/rknn_export/export_rknn.py
```

This regenerates `models/yolo11n.rknn` and `models/yolo26n.rknn` (full
detection head, fp16 — verified output `[1,84,8400]` on RK3588).

Notes:
- `yolo11n.onnx` already ends in the `[1,84,8400]` fused head and converts
  directly.
- `yolo26n.onnx` ends in a post-NMS `[1,300,6]` decoder; the export script
  cuts the graph at `/model.23/Concat_3_output_0` and appends an
  `xyxy -> cxcywh` transform so the `.rknn` output matches the backend's
  expected `cx,cy,w,h + 80 classes` layout.
- `--int8` (with a calibration image dir) is supported by the script, but
  int8 quantizing the *fused* `[1,84,8400]` head is known to collapse the
  class-probability channels to zero (box channels span 0..640, class
  channels 0..1 — one shared scale cannot cover both). A working int8
  export must quantize the box and class branches separately; until that
  is implemented the committed models are fp16.
- A `.rknn` whose output has fewer than 5 channels (e.g. `[1,4,8400]`
  boxes-only, or `[1,8400]` ReduceMax) is a truncated export: the backend
  logs "Truncated RKNN export" and produces no detections. Re-export
  rather than trying to use it.

## Message Compatibility

Message structures and behavior are aligned with DroneEngage AI recognition protocol expectations and are maintained for compatibility with the RPI HAILO implementation path.

For message-level details, see:
- `wiki/messages-documentation.md`

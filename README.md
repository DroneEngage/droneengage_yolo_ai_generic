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

This module is designed to be protocol-compatible with the existing DroneEngage AI recognition flow and message types (`1076`, `1077`, `1078`).

## Where It Fits in DroneEngage

Inside the DroneEngage architecture, this module is registered as:
- module class: `MODULE_CLASS_A_RECOGNITION`
- module feature: `MODULE_FEATURE_AI_RECOGNITION`

It communicates through DroneEngage databus UDP channels and behaves as a pluggable tracking engine that can be enabled, disabled, queried for class list, or directed to track selected classes.

## Plugin Responsibilities

- Parse incoming control actions (`TYPE_AndruavMessage_AI_Recognition_ACTION`).
- Handle remote execute requests (`TYPE_AndruavMessage_RemoteExecute`).
- Send tracking target locations (`TYPE_AndruavMessage_AI_Recognition_TargetLocation`).
- Send tracking statuses and class list (`TYPE_AndruavMessage_AI_Recognition_STATUS`).

Main implementation files:
- `src/yolo_generic/yolo_generic_parser.cpp`
- `src/yolo_generic/yolo_generic_facade.cpp`
- `src/yolo_generic/yolo_generic_main.cpp`

## Runtime Variants

This repository supports two plugin runtime paths:

1. `de_yolo_generic` (ONNX/OpenCV path)
- Entry: `src/main.cpp`
- Default config: `de_yolo_ai_generic.config.module.json`

2. `de_yolo_generic_rknn` (RKNN/OpenCV path)
- Entry: `src/main_rknn.cpp`
- Default config: `de_yolo_ai_generic_rknn.config.module.json`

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
./bin/de_yolo_generic -c ./de_yolo_ai_generic.config.module.json -b ./de_yolo_ai_generic.config.local
```

RKNN variant:

```bash
./bin/de_yolo_generic_rknn -c ./de_yolo_ai_generic_rknn.config.module.json -b ./de_yolo_ai_generic.config.local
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
- startup behavior (`auto_enable_detection`)

JSON config files in this project intentionally use C-style comments.

## Message Compatibility

Message structures and behavior are aligned with DroneEngage AI recognition protocol expectations and are maintained for compatibility with the RPI HAILO implementation path.

For message-level details, see:
- `wiki/messages-documentation.md`

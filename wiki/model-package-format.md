# Model Package Format

A model package is one folder per model. The same format is used on
Linux and Android (design decision AN-0194/D4).

## Layout

    models/yolo11n/
    ├── manifest.json     required
    ├── yolo11n.onnx      the model file, named by manifest "model"
    └── labels.txt        optional, one class name per line (humans/tools)

## manifest.json

```json
{
  "name": "yolo11n",
  "version": "1.0.0",
  "format": "onnx",
  "model": "yolo11n.onnx",
  "input_w": 640,
  "input_h": 640,
  "classes": ["person", "bicycle", "car", "..."],
  "sha256": "e0b8b555141eef00ea318d03d9a43c42f038f58fa9da9125f59ef2fad3d2c3c1"
}
```

| Field | Required | Meaning |
|---|---|---|
| `name` | yes | package name |
| `version` | yes | package version |
| `format` | yes | `onnx`, `tflite`, `hef` or `rknn` (case-insensitive) |
| `model` | yes | model file name inside the package dir (no path) |
| `input_w`, `input_h` | no | model input size in pixels |
| `classes` | yes | index → label list, same order the model outputs |
| `sha256` | yes | sha256 of the model file, lowercase hex |

## Loading rules in de_perceive

- `model_path` that names a **directory containing manifest.json** is a
  package. The manifest's `model`, `classes` and `sha256` are used.
- `model_path` that names a **file** keeps the legacy behaviour: the
  file is loaded and `class_names` from the config supplies the labels.
- With a package, `class_names` in the config is not needed and is
  ignored when present.
- The package is refused (module exits with a clear log line) when:
  - `manifest.json` is missing, not valid JSON, or misses a required
    field;
  - the model file is missing;
  - the file's sha256 does not match `sha256`;
  - `format` cannot be loaded by the configured backend:
    onnx→`onnx`, hailo→`hef`, rknn→`rknn`, litert→`tflite`.
- Backends with no model file (`imx500_udp`) never read `model_path`.

## The shipped package

`models/yolo11n/` is the reference package: YOLO11n ONNX, the COCO-80
class list, 640x640 input.

## Making a new package

1. Make a folder under `models/` (or anywhere `model_path` can point).
2. Copy the model file in.
3. Write `manifest.json`; get the hash with
   `sha256sum <model-file>`.
4. Optional: write `labels.txt` with one class name per line.
5. Point `model_path` at the folder.

## Code

- Loader: `src/perceive/model_package.hpp` (header-only, no build
  changes needed — also for the Android NDK build of the same sources).
- Wiring: `src/perceive/perceive_main.cpp` config init.
- Unit test: `test/test_model_package.cpp`
  (`make -C test run-model-package`). `test_perceive_obs` also verifies
  the shipped package under `make run_perceive_tests`.

# Raspberry Pi hardware tests

## `imx500_udp_live_test.sh` — real IMX500 → `imx500_udp` backend

Verifies the `imx500_udp` backend end to end on a Pi with a physical
IMX500 AI camera. Verified on `droneengage.local` (Pi 4, aarch64):

```
IMX500 sensor (on-sensor inference, MobileNet SSD 320x320)
  -> rpicam-vid --post-process-file imx500_mobilenet_ssd.json
       (imx500_object_detection -> object_detect_de_udp :12347, DE wire format)
  -> de_perceive (backend: imx500_udp, UDP :12347)
  -> CTrackingSink -> de_comm -> bus tap (bus.jsonl)
```

### Requirements on the Pi

- IMX500 camera enumerated (`rpicam-hello --list-cameras`).
- The DroneEngage `rpicam-apps` build at `~/rpicam-apps/build/apps/rpicam-vid`
  (contains the custom `ObjectDetect_DE_UDPStage` in `opencv-postproc.so`).
- A post-proc JSON wiring `imx500_object_detection` -> `object_detect_de_udp`
  (e.g. `/usr/local/share/rpi-camera-assets/imx500_mobilenet_ssd.json`,
  `port: 12347`).
- A `de_perceive` binary built with `PERCEIVE_BACKEND_IMX500_UDP=ON`.
  For a 1 GB Pi, an imx500-only build is enough:
  `cmake -DPERCEIVE_BACKEND_ONNX=OFF -DPERCEIVE_BACKEND_HAILO=OFF
  -DBUILD_RKNN_APP=OFF` (903 KB, no ONNX/Hailo deps).
- A `de_comm` binary, the `de_databus` python client, and
  `bus_agent.py` (from `droneengage_tracking/scripts/perceive_lock_demo/`).

### Run

```bash
RPICAM_VID=~/rpicam-apps/build/apps/rpicam-vid \
DE_COMM_BIN=~/de_sim/droneengage_communication/bin/de_comm \
PERCEIVE_BIN=./de_perceive_imx \
./imx500_udp_live_test.sh
```

Prints `PASS` when 6546 observation frames carrying detections arrive.
Keep the `BUS_PORT` clear of the production de_comm (`:60000`).

### Verified evidence (droneengage.local, 2026-10-15)

`imx500_obs_evidence.jsonl` — real captured frames: 699 obs frames at
~17 fps, classes `cat` (cls_id 16) and `person` (cls_id 0), conf
0.62-0.78, stable `trk` ids (`trk:1` across 350 consecutive frames),
empty frames `obs:[]` between detections for track aging.

### Notes

- The camera-connector `CAM_GPIO` on Pi 4 is claimed as
  `regulator-cam1` (sensor power), and the `imx500` overlay leaves the
  node's `led-gpios` empty — the module's yellow LED does NOT light on
  Pi 4 (it does on Pi 5's `imx500-pi5` overlay). Hardware/DT limit,
  not a fault.
- The post-proc json's `classes` array must be copied into the
  perceive config's `class_names` so `cls` labels are correct (the
  script does this automatically).

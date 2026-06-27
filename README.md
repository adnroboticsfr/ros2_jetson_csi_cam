# jetson_csi_cam

> **Language / Langue :** [English](README.md) · [Français](README.fr.md)

ROS2 driver for CSI stereo cameras on **Jetson Orin Nano** (JetPack 5+).  
IMX219 (Raspberry Pi Camera v2 compatible) — sensor-id 0 and 1.  
Uses `gi.repository.Gst` — **no OpenCV GStreamer build required**.

## Features

| # | Feature | Details |
|---|---|---|
| 1 | **Auto sensor detection** | Set `left_id=-1 right_id=-1` — node probes IDs 0-3 at startup |
| 2 | **Raw + Compressed** | Publishes both `Image` and `CompressedImage` (JPEG) per camera |
| 3 | **CameraInfo** | IMX219 defaults built-in, or load your calibration YAML |
| 4 | **Live ISP control** | Saturation, white balance, AE/AWB lock via `ros2 param set` |
| 5 | **Diagnostics** | Real FPS, pipeline status on `/diagnostics` every 5s |
| 6 | **Hot resolution change** | Change `width`/`height`/`fps` at runtime — pipelines restart automatically |

## Topics

| Topic | Type | Description |
|---|---|---|
| `/csi/left/image_raw` | `sensor_msgs/Image` | Left camera (BGR) |
| `/csi/left/image_raw/compressed` | `sensor_msgs/CompressedImage` | Left JPEG |
| `/csi/left/camera_info` | `sensor_msgs/CameraInfo` | Left intrinsics |
| `/csi/right/image_raw` | `sensor_msgs/Image` | Right camera |
| `/csi/right/image_raw/compressed` | `sensor_msgs/CompressedImage` | Right JPEG |
| `/csi/right/camera_info` | `sensor_msgs/CameraInfo` | Right intrinsics |
| `/csi/stereo/image_raw` | `sensor_msgs/Image` | Side-by-side stereo |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | FPS + health |

## Requirements

- ROS2 Humble
- JetPack 5+ (Jetson Orin Nano / Orin NX / AGX Orin)
- `python3-gi` + `gir1.2-gstreamer-1.0` *(pre-installed on JetPack)*
- `python3-cv-bridge`
- `nvargus-daemon` enabled: `sudo systemctl enable --now nvargus-daemon`

## Install

```bash
cd ~/ros2_ws/src
git clone https://github.com/adnroboticsfr/ros2_jetson_csi_cam jetson_csi_cam
cd ~/ros2_ws
colcon build --packages-select jetson_csi_cam
source install/setup.bash
```

## Usage

```bash
# Auto-detect both cameras (recommended)
ros2 launch jetson_csi_cam stereo.launch.py

# Explicit IDs
ros2 launch jetson_csi_cam stereo.launch.py left_id:=0 right_id:=1 fps:=15

# Mono only
ros2 run jetson_csi_cam stereo_node --ros-args -p left_id:=0 -p right_id:=-1

# High resolution
ros2 launch jetson_csi_cam stereo.launch.py width:=1280 height:=720 fps:=30
```

## Parameters

### Camera
| Parameter | Default | Description |
|---|---|---|
| `left_id` | `-1` | sensor-id left (`-1` = auto-detect) |
| `right_id` | `-1` | sensor-id right (`-1` = auto-detect, mono if none found) |
| `width` | `640` | Output width |
| `height` | `480` | Output height |
| `fps` | `15` | Publish rate (Hz) |
| `jpeg_quality` | `85` | JPEG compression quality (0-100) |
| `calibration_left` | `''` | Path to left calibration YAML |
| `calibration_right` | `''` | Path to right calibration YAML |

### ISP (live via ros2 param set)
| Parameter | Default | Description |
|---|---|---|
| `saturation` | `1.0` | Color saturation (0.0-2.0) |
| `wbmode` | `1` | White balance: 0=off 1=auto 2=incandescent 5=daylight |
| `aelock` | `false` | Lock auto-exposure |
| `awblock` | `false` | Lock auto white balance |

### Live ISP examples

```bash
# Reduce saturation (night-like)
ros2 param set /jetson_csi_cam saturation 0.5

# Lock exposure for fast motion
ros2 param set /jetson_csi_cam aelock true

# Switch to daylight white balance
ros2 param set /jetson_csi_cam wbmode 5

# Change resolution at runtime (restarts pipelines)
ros2 param set /jetson_csi_cam width 1280
ros2 param set /jetson_csi_cam height 720
```

## Calibration

Use `camera_calibration` (ROS2) to generate YAML files, then pass them as parameters:

```bash
ros2 launch jetson_csi_cam stereo.launch.py \
  calibration_left:=/path/to/left.yaml \
  calibration_right:=/path/to/right.yaml
```

## Sensor modes (IMX219)

| Mode | Resolution | Max FPS | Used |
|---|---|---|---|
| 0 | 3280×2464 | 21 | |
| 1 | 3280×1848 | 28 | |
| 2 | 1920×1080 | 30 | |
| 3 | 1640×1232 | 30 | |
| **4** | **1280×720** | **60** | ✓ |

## Why not OpenCV VideoCapture?

`pip install opencv-python` does **not** include GStreamer support.  
This package uses `gi.repository.Gst` (system GStreamer Python bindings, always available on JetPack) — no OpenCV rebuild needed.

## License

Apache 2.0 © 2026 [adnroboticsfr](https://github.com/adnroboticsfr)

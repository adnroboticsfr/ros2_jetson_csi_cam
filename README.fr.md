# jetson_csi_cam

> **Language / Langue :** [English](README.md) · [Français](README.fr.md)

Driver ROS2 pour caméras stéréo CSI sur **Jetson Orin Nano** (JetPack 5+).  
IMX219 (compatible Raspberry Pi Camera v2) — sensor-id 0 et 1.  
Utilise `gi.repository.Gst` — **aucune recompilation d'OpenCV nécessaire**.

## Fonctionnalités

| # | Fonctionnalité | Détails |
|---|---|---|
| 1 | **Détection automatique** | Mettre `left_id=-1 right_id=-1` — le nœud sonde les IDs 0-3 au démarrage |
| 2 | **Raw + Compressé** | Publie `Image` et `CompressedImage` (JPEG) par caméra |
| 3 | **CameraInfo** | Intrinsèques IMX219 intégrés, ou chargement de votre YAML de calibration |
| 4 | **Contrôle ISP live** | Saturation, balance des blancs, verrouillage AE/AWB via `ros2 param set` |
| 5 | **Diagnostics** | FPS réel, statut pipeline sur `/diagnostics` toutes les 5s |
| 6 | **Changement résolution à chaud** | Modifier `width`/`height`/`fps` en live — les pipelines redémarrent automatiquement |

## Topics publiés

| Topic | Type | Description |
|---|---|---|
| `/csi/left/image_raw` | `sensor_msgs/Image` | Caméra gauche (BGR) |
| `/csi/left/image_raw/compressed` | `sensor_msgs/CompressedImage` | Gauche JPEG |
| `/csi/left/camera_info` | `sensor_msgs/CameraInfo` | Intrinsèques gauche |
| `/csi/right/image_raw` | `sensor_msgs/Image` | Caméra droite |
| `/csi/right/image_raw/compressed` | `sensor_msgs/CompressedImage` | Droite JPEG |
| `/csi/right/camera_info` | `sensor_msgs/CameraInfo` | Intrinsèques droite |
| `/csi/stereo/image_raw` | `sensor_msgs/Image` | Stéréo côte-à-côte |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | FPS + état de santé |

## Prérequis

- ROS2 Humble
- JetPack 5+ (Jetson Orin Nano / Orin NX / AGX Orin)
- `python3-gi` + `gir1.2-gstreamer-1.0` *(pré-installés sur JetPack)*
- `python3-cv-bridge`
- `nvargus-daemon` activé : `sudo systemctl enable --now nvargus-daemon`

## Installation

```bash
cd ~/ros2_ws/src
git clone https://github.com/adnroboticsfr/ros2_jetson_csi_cam jetson_csi_cam
cd ~/ros2_ws
colcon build --packages-select jetson_csi_cam
source install/setup.bash
```

## Utilisation

```bash
# Détection automatique des deux caméras (recommandé)
ros2 launch jetson_csi_cam stereo.launch.py

# IDs explicites
ros2 launch jetson_csi_cam stereo.launch.py left_id:=0 right_id:=1 fps:=15

# Mono seulement
ros2 run jetson_csi_cam stereo_node --ros-args -p left_id:=0 -p right_id:=-1

# Haute résolution
ros2 launch jetson_csi_cam stereo.launch.py width:=1280 height:=720 fps:=30
```

## Paramètres

### Caméra
| Paramètre | Défaut | Description |
|---|---|---|
| `left_id` | `-1` | sensor-id gauche (`-1` = auto-détection) |
| `right_id` | `-1` | sensor-id droit (`-1` = auto ou mono) |
| `width` | `640` | Largeur de sortie |
| `height` | `480` | Hauteur de sortie |
| `fps` | `15` | Fréquence de publication (Hz) |
| `jpeg_quality` | `85` | Qualité JPEG (0-100) |
| `calibration_left` | `''` | Chemin vers le YAML de calibration gauche |
| `calibration_right` | `''` | Chemin vers le YAML de calibration droite |

### ISP (modifiable en live via ros2 param set)
| Paramètre | Défaut | Description |
|---|---|---|
| `saturation` | `1.0` | Saturation couleur (0.0-2.0) |
| `wbmode` | `1` | Balance blancs : 0=off 1=auto 2=incandescent 5=lumière du jour |
| `aelock` | `false` | Verrouiller l'exposition automatique |
| `awblock` | `false` | Verrouiller la balance des blancs auto |

### Exemples ISP live

```bash
# Réduire la saturation
ros2 param set /jetson_csi_cam saturation 0.5

# Verrouiller l'exposition (mouvements rapides)
ros2 param set /jetson_csi_cam aelock true

# Balance blancs lumière du jour
ros2 param set /jetson_csi_cam wbmode 5

# Changer la résolution en live (redémarre les pipelines)
ros2 param set /jetson_csi_cam width 1280
ros2 param set /jetson_csi_cam height 720
```

## Calibration

Utiliser `camera_calibration` (ROS2) pour générer les fichiers YAML, puis les passer en paramètres :

```bash
ros2 launch jetson_csi_cam stereo.launch.py \
  calibration_left:=/chemin/vers/left.yaml \
  calibration_right:=/chemin/vers/right.yaml
```

## Modes capteur IMX219

| Mode | Résolution | FPS max | Utilisé |
|---|---|---|---|
| 0 | 3280×2464 | 21 | |
| 1 | 3280×1848 | 28 | |
| 2 | 1920×1080 | 30 | |
| 3 | 1640×1232 | 30 | |
| **4** | **1280×720** | **60** | ✓ |

## Pourquoi pas OpenCV VideoCapture ?

`pip install opencv-python` **n'inclut pas** le support GStreamer.  
Ce package utilise `gi.repository.Gst` (bindings Python GStreamer système, toujours disponibles sur JetPack) — aucune recompilation d'OpenCV nécessaire.

## Licence

Apache 2.0 © 2026 [adnroboticsfr](https://github.com/adnroboticsfr)

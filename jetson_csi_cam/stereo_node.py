#!/usr/bin/env python3
"""
jetson_csi_cam — stereo_node
Driver ROS2 complet pour paire stéréo CSI IMX219 sur Jetson Orin Nano.

Fonctionnalités
---------------
1. Auto-détection des sensor-id (left_id=-1 / right_id=-1)
2. Publication Raw + CompressedImage (JPEG) en parallèle
3. CameraInfo avec intrinsèques IMX219 par défaut ou calibration YAML
4. Contrôle ISP live via ros2 param set (saturation, wbmode, aelock, awblock)
5. Diagnostics /diagnostics (FPS réel, statut pipeline)
6. Changement résolution/fps à chaud via ros2 param set (redémarre les pipelines)

Topics publiés
--------------
/csi/left/image_raw              sensor_msgs/Image
/csi/left/image_raw/compressed   sensor_msgs/CompressedImage
/csi/left/camera_info            sensor_msgs/CameraInfo
/csi/right/image_raw             sensor_msgs/Image          (si right_id >= 0)
/csi/right/image_raw/compressed  sensor_msgs/CompressedImage
/csi/right/camera_info           sensor_msgs/CameraInfo
/csi/stereo/image_raw            sensor_msgs/Image          (côte-à-côte)
/diagnostics                     diagnostic_msgs/DiagnosticArray

Paramètres
----------
left_id          int    -1      sensor-id gauche  (-1 = auto)
right_id         int    -1      sensor-id droit   (-1 = auto ou mono)
width            int    640     largeur sortie
height           int    480     hauteur sortie
fps              int    15      fréquence publication
jpeg_quality     int    85      qualité JPEG (0-100)
calibration_left  str   ''     chemin YAML calibration caméra gauche
calibration_right str   ''     chemin YAML calibration caméra droite
saturation       float  1.0    ISP saturation (0.0-2.0)
wbmode           int    1      ISP balance blancs (0=off 1=auto 2=incandescent …)
aelock           bool   False  verrouiller exposition auto
awblock          bool   False  verrouiller balance blancs auto
"""

import threading
import time

import cv2
import numpy as np

import gi
gi.require_version('Gst', '1.0')
from gi.repository import Gst

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image, CameraInfo, CompressedImage
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import SetParametersResult
from cv_bridge import CvBridge

Gst.init(None)

_QOS      = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                        history=QoSHistoryPolicy.KEEP_LAST, depth=1)
_QOS_DIAG = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                        history=QoSHistoryPolicy.KEEP_LAST, depth=10)

_SENSOR_MODE = 4         # IMX219 mode 4 → 1280×720 @ 60 fps
_CAP_W, _CAP_H = 1280, 720
_CAP_FPS = 60

# Intrinsèques IMX219 approx. à 640×480 (downscalé de 1280×720)
_IMX219_FX, _IMX219_FY = 500.0, 500.0
_IMX219_CX, _IMX219_CY = 320.0, 240.0

# ── GStreamer ──────────────────────────────────────────────────────────────────

def _pipeline_str(sensor_id: int, w: int, h: int) -> str:
    return (
        f'nvarguscamerasrc name=src sensor-id={sensor_id} sensor-mode={_SENSOR_MODE} ! '
        f'video/x-raw(memory:NVMM),width={_CAP_W},height={_CAP_H},'
        f'framerate={_CAP_FPS}/1,format=NV12 ! '
        f'nvvidconv ! '
        f'video/x-raw,format=BGRx,width={w},height={h} ! '
        f'videoconvert ! '
        f'video/x-raw,format=BGR ! '
        f'appsink name=sink drop=true max-buffers=1 sync=false emit-signals=true'
    )


# ── 1. Auto-détection ─────────────────────────────────────────────────────────

def _probe_sensor(sensor_id: int, timeout: float = 3.0) -> bool:
    """Retourne True si sensor_id produit au moins une frame."""
    found = threading.Event()
    try:
        pipe = Gst.parse_launch(
            f'nvarguscamerasrc sensor-id={sensor_id} sensor-mode={_SENSOR_MODE} '
            f'num-buffers=3 ! '
            f'video/x-raw(memory:NVMM),format=NV12 ! nvvidconv ! '
            f'video/x-raw,format=BGRx,width=32,height=32 ! videoconvert ! '
            f'video/x-raw,format=BGR ! '
            f'appsink name=probe emit-signals=true max-buffers=1 drop=true'
        )
        sink = pipe.get_by_name('probe')
        sink.connect('new-sample',
                     lambda s: (found.set(), Gst.FlowReturn.OK)[1])
        pipe.set_state(Gst.State.PLAYING)
        ok = found.wait(timeout)
        pipe.set_state(Gst.State.NULL)
        time.sleep(1.5)   # laisser nvargus libérer la session
        return ok
    except Exception:
        return False


def _detect_cameras(logger) -> list:
    detected = []
    logger.info('[csi] Auto-détection des caméras CSI...')
    for sid in range(4):
        logger.info('[csi]   probe sensor-id=%d...' % sid)
        if _probe_sensor(sid):
            detected.append(sid)
            logger.info('[csi]   sensor-id=%d ✓' % sid)
        else:
            logger.info('[csi]   sensor-id=%d absent' % sid)
    return detected


# ── 3. CameraInfo ─────────────────────────────────────────────────────────────

def _camera_info_from_yaml(path: str, w: int, h: int):
    try:
        import yaml
        with open(path) as f:
            d = yaml.safe_load(f)
        ci = CameraInfo()
        ci.width              = d.get('image_width', w)
        ci.height             = d.get('image_height', h)
        ci.distortion_model   = d.get('distortion_model', 'plumb_bob')
        ci.d                  = list(d['distortion_coefficients']['data'])
        ci.k                  = list(d['camera_matrix']['data'])
        ci.r                  = list(d['rectification_matrix']['data'])
        ci.p                  = list(d['projection_matrix']['data'])
        return ci
    except Exception:
        return None


def _camera_info_default(w: int, h: int) -> CameraInfo:
    """Intrinsèques IMX219 approx. scalés à (w, h)."""
    sx = w / 640.0
    sy = h / 480.0
    fx = _IMX219_FX * sx
    fy = _IMX219_FY * sy
    cx = _IMX219_CX * sx
    cy = _IMX219_CY * sy
    ci = CameraInfo()
    ci.width  = w
    ci.height = h
    ci.distortion_model = 'plumb_bob'
    ci.d = [0.0, 0.0, 0.0, 0.0, 0.0]
    ci.k = [fx,  0.0, cx,  0.0, fy,  cy,  0.0, 0.0, 1.0]
    ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    ci.p = [fx,  0.0, cx,  0.0, 0.0, fy,  cy,  0.0, 0.0, 0.0, 1.0, 0.0]
    return ci


# ── Caméra ────────────────────────────────────────────────────────────────────

class _Camera:
    """Une caméra CSI — appsink GStreamer + contrôle ISP."""

    def __init__(self, sensor_id: int, w: int, h: int, logger):
        self._w, self._h = w, h
        self._log        = logger
        self._frame      = None
        self._lock       = threading.Lock()
        self._frames     = 0   # compteur pour FPS réel
        self.ready       = False

        self._pipeline = Gst.parse_launch(_pipeline_str(sensor_id, w, h))
        self._src  = self._pipeline.get_by_name('src')
        self._sink = self._pipeline.get_by_name('sink')
        self._sink.connect('new-sample', self._on_frame)

        ret = self._pipeline.set_state(Gst.State.PLAYING)
        if ret == Gst.StateChangeReturn.FAILURE:
            self._log.error('[csi] Pipeline FAILURE sensor-id=%d' % sensor_id)
        else:
            self.ready = True
            self._log.info('[csi] sensor-id=%d démarré (%dx%d)' % (sensor_id, w, h))

    def _on_frame(self, sink):
        sample = sink.emit('pull-sample')
        if sample is None:
            return Gst.FlowReturn.ERROR
        buf  = sample.get_buffer()
        ok, mi = buf.map(Gst.MapFlags.READ)
        if ok:
            frame = np.frombuffer(mi.data, dtype=np.uint8).reshape(
                (self._h, self._w, 3)).copy()
            buf.unmap(mi)
            with self._lock:
                self._frame  = frame
                self._frames += 1
        return Gst.FlowReturn.OK

    def read(self):
        with self._lock:
            return self._frame.copy() if self._frame is not None else None

    def pop_fps(self, dt: float) -> float:
        with self._lock:
            n = self._frames
            self._frames = 0
        return n / dt if dt > 0 else 0.0

    # ── 4. Contrôle ISP ───────────────────────────────────────────────────────

    def _set(self, prop: str, val):
        if self._src:
            try:
                self._src.set_property(prop, val)
            except Exception as e:
                self._log.warn('[csi] ISP %s=%s : %s' % (prop, val, e))

    def set_saturation(self, v: float): self._set('saturation', max(0.0, min(2.0, v)))
    def set_wbmode(self,     v: int):   self._set('wbmode',     int(v))
    def set_aelock(self,     v: bool):  self._set('aelock',     bool(v))
    def set_awblock(self,    v: bool):  self._set('awblock',    bool(v))

    def stop(self):
        if self._pipeline:
            self._pipeline.set_state(Gst.State.NULL)


# ── Node principal ────────────────────────────────────────────────────────────

class StereoNode(Node):

    def __init__(self):
        super().__init__('jetson_csi_cam')
        self._cam_l = None
        self._cam_r = None
        self._restart_lock = threading.Lock()
        self._capture_timer = None

        # ── Paramètres ────────────────────────────────────────────────────────
        self.declare_parameter('left_id',           -1)
        self.declare_parameter('right_id',          -1)
        self.declare_parameter('width',            640)
        self.declare_parameter('height',           480)
        self.declare_parameter('fps',               15)
        self.declare_parameter('jpeg_quality',      85)
        self.declare_parameter('calibration_left',  '')
        self.declare_parameter('calibration_right', '')
        self.declare_parameter('saturation',       1.0)
        self.declare_parameter('wbmode',             1)
        self.declare_parameter('aelock',         False)
        self.declare_parameter('awblock',        False)

        self._bridge   = CvBridge()
        self._diag_ts  = time.monotonic()
        self._stereo   = False

        # ── 1. Auto-détection ─────────────────────────────────────────────────
        left_id  = self.get_parameter('left_id').value
        right_id = self.get_parameter('right_id').value

        if left_id < 0 or right_id < 0:
            detected = _detect_cameras(self.get_logger())
            if left_id  < 0: left_id  = detected[0] if len(detected) > 0 else 0
            if right_id < 0: right_id = detected[1] if len(detected) > 1 else -1
            self.get_logger().info(
                '[csi] Résultat auto-détection: left=%d right=%d' % (left_id, right_id))

        self._left_id  = left_id
        self._right_id = right_id
        self._stereo   = right_id >= 0

        # ── Publishers ────────────────────────────────────────────────────────
        self._pub_l     = self.create_publisher(Image,           '/csi/left/image_raw',            _QOS)
        self._pub_l_cmp = self.create_publisher(CompressedImage, '/csi/left/image_raw/compressed',  _QOS)
        self._pub_l_ci  = self.create_publisher(CameraInfo,      '/csi/left/camera_info',           _QOS)

        if self._stereo:
            self._pub_r     = self.create_publisher(Image,           '/csi/right/image_raw',            _QOS)
            self._pub_r_cmp = self.create_publisher(CompressedImage, '/csi/right/image_raw/compressed',  _QOS)
            self._pub_r_ci  = self.create_publisher(CameraInfo,      '/csi/right/camera_info',           _QOS)
            self._pub_s     = self.create_publisher(Image,           '/csi/stereo/image_raw',            _QOS)

        self._pub_diag = self.create_publisher(DiagnosticArray, '/diagnostics', _QOS_DIAG)

        # ── Démarrage caméras + timers natifs ROS2 ────────────────────────────
        self._start_cameras()
        self.create_timer(5.0, self._publish_diag)
        self.add_on_set_parameters_callback(self._on_params)

    # ── Démarrage / redémarrage ───────────────────────────────────────────────

    def _start_cameras(self):
        w   = self.get_parameter('width').value
        h   = self.get_parameter('height').value
        self._w      = w
        self._h      = h
        self._fps    = self.get_parameter('fps').value
        self._jpeg_q = self.get_parameter('jpeg_quality').value

        # ── 3. CameraInfo ─────────────────────────────────────────────────────
        cal_l = self.get_parameter('calibration_left').value
        cal_r = self.get_parameter('calibration_right').value
        self._ci_l = (_camera_info_from_yaml(cal_l, w, h) or _camera_info_default(w, h))
        self._ci_r = (_camera_info_from_yaml(cal_r, w, h) or _camera_info_default(w, h))

        if not cal_l:
            self.get_logger().warn(
                '[csi] CameraInfo gauche: IMX219 approx. (fournir calibration_left)')
        if self._stereo and not cal_r:
            self.get_logger().warn(
                '[csi] CameraInfo droite: IMX219 approx. (fournir calibration_right)')

        self._cam_l = _Camera(self._left_id,  w, h, self.get_logger())
        self._apply_isp(self._cam_l)

        if self._stereo:
            time.sleep(3.0)
            self._cam_r = _Camera(self._right_id, w, h, self.get_logger())
            self._apply_isp(self._cam_r)

        # Timer de capture — natif ROS2, géré par l'executor
        if self._capture_timer is not None:
            self._capture_timer.cancel()
            self.destroy_timer(self._capture_timer)
        self._capture_timer = self.create_timer(1.0 / self._fps, self._capture_tick)

        self.get_logger().info(
            '[csi] StereoNode prêt: left=%d right=%d %dx%d@%dfps'
            % (self._left_id, self._right_id if self._stereo else -1,
               w, h, self._fps))

    def _stop_cameras(self):
        if self._capture_timer is not None:
            self._capture_timer.cancel()
            self.destroy_timer(self._capture_timer)
            self._capture_timer = None
        if self._cam_l: self._cam_l.stop(); self._cam_l = None
        if self._cam_r: self._cam_r.stop(); self._cam_r = None

    # ── 4. ISP live ───────────────────────────────────────────────────────────

    def _apply_isp(self, cam: _Camera):
        cam.set_saturation(self.get_parameter('saturation').value)
        cam.set_wbmode(self.get_parameter('wbmode').value)
        cam.set_aelock(self.get_parameter('aelock').value)
        cam.set_awblock(self.get_parameter('awblock').value)

    def _on_params(self, params):
        _ISP  = {'saturation', 'wbmode', 'aelock', 'awblock'}
        _MODE = {'width', 'height', 'fps', 'jpeg_quality'}

        isp_changed  = any(p.name in _ISP  for p in params)
        mode_changed = any(p.name in _MODE for p in params)

        if isp_changed:
            for p in params:
                for cam in [self._cam_l, self._cam_r]:
                    if cam is None:
                        continue
                    if   p.name == 'saturation': cam.set_saturation(float(p.value))
                    elif p.name == 'wbmode':     cam.set_wbmode(int(p.value))
                    elif p.name == 'aelock':     cam.set_aelock(bool(p.value))
                    elif p.name == 'awblock':    cam.set_awblock(bool(p.value))

        # ── 6. Changement résolution/fps à chaud ──────────────────────────────
        if mode_changed:
            self.get_logger().info('[csi] Changement de mode — redémarrage des pipelines...')
            threading.Thread(target=self._hot_restart, daemon=True).start()

        return SetParametersResult(successful=True)

    def _hot_restart(self):
        with self._restart_lock:
            self._stop_cameras()
            time.sleep(2.0)
            self._start_cameras()

    # ── 2. Publication image + compressed + camera_info ───────────────────────

    def _publish_frame(self, frame, pub_raw, pub_cmp, pub_ci, ci, frame_id, stamp):
        # Toujours publier raw (évite le délai de découverte ROS2)
        msg = self._bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp    = stamp
        msg.header.frame_id = frame_id
        pub_raw.publish(msg)

        if pub_cmp.get_subscription_count() > 0:
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_q])
            if ok:
                cmp = CompressedImage()
                cmp.header.stamp    = stamp
                cmp.header.frame_id = frame_id
                cmp.format = 'jpeg'
                cmp.data   = buf.tobytes()
                pub_cmp.publish(cmp)

        ci.header.stamp    = stamp
        ci.header.frame_id = frame_id
        pub_ci.publish(ci)

    # ── Tick de capture (timer ROS2 natif) ───────────────────────────────────

    def _capture_tick(self):
        stamp = self.get_clock().now().to_msg()

        cam_l = self._cam_l
        cam_r = self._cam_r

        fl = cam_l.read() if cam_l else None
        fr = cam_r.read() if cam_r else None

        if fl is not None:
            self._publish_frame(
                fl, self._pub_l, self._pub_l_cmp, self._pub_l_ci,
                self._ci_l, 'csi_left', stamp)

        if fr is not None:
            self._publish_frame(
                fr, self._pub_r, self._pub_r_cmp, self._pub_r_ci,
                self._ci_r, 'csi_right', stamp)

        if fl is not None and fr is not None and self._stereo:
            if self._pub_s.get_subscription_count() > 0:
                msg = self._bridge.cv2_to_imgmsg(
                    np.hstack([fl, fr]), encoding='bgr8')
                msg.header.stamp    = stamp
                msg.header.frame_id = 'csi_stereo'
                self._pub_s.publish(msg)

    # ── 5. Diagnostics ────────────────────────────────────────────────────────

    def _publish_diag(self):
        now = time.monotonic()
        dt  = now - self._diag_ts
        self._diag_ts = now

        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()

        for label, cam in [('csi_left', self._cam_l), ('csi_right', self._cam_r)]:
            if cam is None:
                continue
            fps_real = cam.pop_fps(dt)
            status = DiagnosticStatus()
            status.name        = 'jetson_csi_cam/' + label
            status.hardware_id = label
            status.level       = DiagnosticStatus.OK if cam.ready else DiagnosticStatus.ERROR
            status.message     = 'OK' if cam.ready else 'Pipeline arrêté'
            status.values = [
                KeyValue(key='fps_reel',   value='%.1f' % fps_real),
                KeyValue(key='fps_cible',  value=str(self._fps)),
                KeyValue(key='resolution', value='%dx%d' % (self._w, self._h)),
                KeyValue(key='pret',       value=str(cam.ready)),
            ]
            arr.status.append(status)

        self._pub_diag.publish(arr)

    def destroy_node(self):
        self._stop_cameras()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = StereoNode()
    try:
        rclpy.spin(node)          # executor principal — timers + params natifs
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

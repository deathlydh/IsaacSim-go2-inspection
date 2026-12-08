"""Safe Isaac Sim FrontCamera -> ROS 2 (/camera/front/image_raw, camera_info) + HTTP bridge.

CLAUDE.md SAFETY INVARIANTS (strictly enforced):
- NEVER pauses or disables the sensor render product (`HydraTexture.set_updates_enabled(False)`
  is NEVER called) and NEVER destroys a render product while annotators are attached.
- Clean, idempotent teardown on `StageEventType.CLOSING` (and before stage replacement).
- Never touches the simulation timeline (`timeline.stop()` / `play()` are never called).
- Background HTTP frame pushing uses a single-slot non-blocking worker thread so network I/O
  cannot stall Isaac Sim's main thread.

Pure-Python helpers (`build_camera_info_dict`, `build_image_payload`, `encode_jpeg`,
`decode_image_bytes`, `BackendFrameClient`) work outside Isaac Sim for unit testing
and adapter reuse.
"""
from __future__ import annotations

import io
import json
import math
import threading
import time
from typing import Any, Callable
import urllib.error
import urllib.request

import numpy as np

NS = 1_000_000_000
DEFAULT_FRAME_ID = "front_camera_optical_frame"
DEFAULT_IMAGE_TOPIC = "/camera/front/image_raw"
DEFAULT_INFO_TOPIC = "/camera/front/camera_info"


def default_go2_intrinsics(width: int = 1280, height: int = 720) -> dict[str, float]:
    """Match Go2 FrontCamera pinhole calibration (fx=864.4 px at 1280x720)."""
    fx = 864.4 * (width / 1280.0)
    fy = fx
    return {
        "fx": round(fx, 4),
        "fy": round(fy, 4),
        "cx": width / 2.0,
        "cy": height / 2.0,
        "width": int(width),
        "height": int(height),
        "hfov_deg": math.degrees(2.0 * math.atan(width / (2.0 * fx))),
        "vfov_deg": math.degrees(2.0 * math.atan(height / (2.0 * fy))),
    }


def build_camera_info_dict(
    intrinsics: dict[str, Any],
    *,
    frame_id: str = DEFAULT_FRAME_ID,
    stamp_ns: int = 0,
) -> dict[str, Any]:
    """Build a standard ROS 2 sensor_msgs/CameraInfo dictionary from pinhole intrinsics."""
    width = int(intrinsics["width"])
    height = int(intrinsics["height"])
    fx = float(intrinsics["fx"])
    fy = float(intrinsics["fy"])
    cx = float(intrinsics["cx"])
    cy = float(intrinsics["cy"])
    sec, nanosec = divmod(max(0, int(stamp_ns)), NS)
    return {
        "header": {
            "stamp": {"sec": sec, "nanosec": nanosec},
            "frame_id": frame_id,
        },
        "width": width,
        "height": height,
        "distortion_model": "plumb_bob",
        "d": [0.0, 0.0, 0.0, 0.0, 0.0],
        "k": [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
        "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "p": [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
        "binning_x": 0,
        "binning_y": 0,
    }


def build_image_payload(
    rgb: np.ndarray,
    *,
    frame_id: str = DEFAULT_FRAME_ID,
    stamp_ns: int = 0,
) -> dict[str, Any]:
    """Validate an HxWx3 uint8 RGB array and build a sensor_msgs/Image-compatible dict."""
    arr = np.ascontiguousarray(rgb)
    if arr.ndim != 3 or arr.shape[2] != 3 or arr.dtype != np.uint8:
        raise ValueError(f"Expected HxWx3 uint8 RGB array, got shape={arr.shape}, dtype={arr.dtype}")
    height, width, _channels = arr.shape
    sec, nanosec = divmod(max(0, int(stamp_ns)), NS)
    return {
        "header": {
            "stamp": {"sec": sec, "nanosec": nanosec},
            "frame_id": frame_id,
        },
        "height": int(height),
        "width": int(width),
        "encoding": "rgb8",
        "is_bigendian": 0,
        "step": int(width * 3),
        "data": arr.tobytes(),
    }


def encode_jpeg(rgb: np.ndarray, *, quality: int = 85) -> bytes:
    """Encode an HxWx3 uint8 RGB image to JPEG bytes (Pillow or OpenCV)."""
    arr = np.ascontiguousarray(rgb)
    if arr.ndim != 3 or arr.shape[2] != 3 or arr.dtype != np.uint8:
        raise ValueError("encode_jpeg requires HxWx3 uint8 RGB array")
    try:
        from PIL import Image

        buf = io.BytesIO()
        Image.fromarray(arr, mode="RGB").save(buf, format="JPEG", quality=int(quality))
        return buf.getvalue()
    except ImportError:
        pass
    try:
        import cv2

        bgr = arr[:, :, ::-1]
        ok, enc = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        if ok:
            return enc.tobytes()
    except ImportError:
        pass
    raise RuntimeError("Neither Pillow nor OpenCV is available to encode JPEG frames")


def decode_image_bytes(raw_bytes: bytes) -> np.ndarray:
    """Decode JPEG or PNG bytes into an HxWx3 uint8 RGB numpy array."""
    try:
        from PIL import Image

        img = Image.open(io.BytesIO(raw_bytes)).convert("RGB")
        return np.ascontiguousarray(np.asarray(img, dtype=np.uint8))
    except ImportError:
        pass
    try:
        import cv2

        buf = np.frombuffer(raw_bytes, dtype=np.uint8)
        bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if bgr is None:
            raise ValueError("Failed to decode image bytes")
        return np.ascontiguousarray(bgr[:, :, ::-1])
    except ImportError as exc:
        raise RuntimeError("Neither Pillow nor OpenCV is available to decode image bytes") from exc


class BackendFrameClient:
    """HTTP helper to push or fetch the latest camera frame to/from Backend stream."""

    def __init__(
        self,
        backend_url: str,
        *,
        push_path: str = "/api/v1/camera/ingest",
        fetch_path: str = "/api/v1/camera/latest.jpg",
        timeout_s: float = 1.5,
        jpeg_quality: int = 85,
    ) -> None:
        self.base_url = backend_url.rstrip("/")
        self.push_path = push_path
        self.fetch_path = fetch_path
        self.timeout_s = float(timeout_s)
        self.jpeg_quality = int(jpeg_quality)
        self.pushed_count = 0
        self.failed_count = 0
        self.last_error: str | None = None

    def push_rgb(
        self,
        rgb: np.ndarray,
        *,
        stamp_ns: int = 0,
        frame_id: str = DEFAULT_FRAME_ID,
    ) -> bool:
        """Encode RGB frame as JPEG and POST to backend ingest endpoint."""
        jpeg = encode_jpeg(rgb, quality=self.jpeg_quality)
        return self.push_jpeg(jpeg, stamp_ns=stamp_ns, frame_id=frame_id)

    def push_jpeg(
        self,
        jpeg_bytes: bytes,
        *,
        stamp_ns: int = 0,
        frame_id: str = DEFAULT_FRAME_ID,
    ) -> bool:
        url = f"{self.base_url}{self.push_path}"
        req = urllib.request.Request(
            url,
            data=jpeg_bytes,
            headers={
                "Content-Type": "image/jpeg",
                "X-Camera-Frame-Id": frame_id,
                "X-Camera-Stamp-Ns": str(int(stamp_ns)),
            },
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                ok = 200 <= resp.status < 300
                if ok:
                    self.pushed_count += 1
                else:
                    self.failed_count += 1
                return ok
        except (urllib.error.URLError, OSError, TimeoutError) as exc:
            self.failed_count += 1
            self.last_error = str(exc)
            return False

    def fetch_latest_jpeg(self, *, overlay: bool = False) -> bytes | None:
        """Fetch raw JPEG bytes from Backend ``/api/v1/camera/latest.jpg``."""
        suffix = "?overlay=1" if overlay else "?overlay=0"
        url = f"{self.base_url}{self.fetch_path}{suffix}"
        req = urllib.request.Request(url, method="GET")
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                if 200 <= resp.status < 300:
                    return resp.read()
                return None
        except (urllib.error.URLError, OSError, TimeoutError) as exc:
            self.last_error = str(exc)
            return None

    def fetch_latest_rgb(self, *, overlay: bool = False) -> np.ndarray | None:
        """Fetch latest frame from Backend and decode to HxWx3 uint8 RGB array."""
        raw = self.fetch_latest_jpeg(overlay=overlay)
        if not raw:
            return None
        return decode_image_bytes(raw)


class _AsyncFrameUploader:
    """Single-slot background uploader so HTTP I/O never stalls the camera loop."""

    def __init__(self, client: BackendFrameClient) -> None:
        self._client = client
        self._lock = threading.Lock()
        self._event = threading.Event()
        self._stop = threading.Event()
        self._latest: tuple[np.ndarray, int, str] | None = None
        self._thread = threading.Thread(
            target=self._run, name="camera-http-uploader", daemon=True
        )
        self._thread.start()

    def submit(self, rgb: np.ndarray, stamp_ns: int, frame_id: str) -> None:
        with self._lock:
            self._latest = (rgb, stamp_ns, frame_id)
        self._event.set()

    def _run(self) -> None:
        while not self._stop.is_set():
            self._event.wait(timeout=0.25)
            self._event.clear()
            if self._stop.is_set():
                break
            with self._lock:
                item = self._latest
                self._latest = None
            if item is not None:
                rgb, stamp_ns, frame_id = item
                self._client.push_rgb(rgb, stamp_ns=stamp_ns, frame_id=frame_id)

    def close(self) -> None:
        self._stop.set()
        self._event.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)


class IsaacCameraRosBridge:
    """Publishes FrontCamera RGB frames to ROS 2 and/or Backend HTTP safely.

    Works both inside Isaac Sim 6.1 (attaching to Kit's update stream and
    StageEventType.CLOSING) and in unit tests with injected camera/publisher mocks.
    """

    def __init__(
        self,
        camera: Any,
        *,
        ros_node: Any = None,
        owns_camera: bool = False,
        publish_hz: float = 10.0,
        frame_id: str = DEFAULT_FRAME_ID,
        image_topic: str = DEFAULT_IMAGE_TOPIC,
        info_topic: str = DEFAULT_INFO_TOPIC,
        backend_url: str | None = None,
        stamp_provider: Callable[[], int] | None = None,
        enable_ros: bool = True,
        attach_kit_hooks: bool = True,
    ) -> None:
        self.camera = camera
        self.owns_camera = bool(owns_camera)
        self.publish_period_s = 1.0 / max(0.5, float(publish_hz))
        self.frame_id = frame_id
        self.image_topic = image_topic
        self.info_topic = info_topic
        self._stamp_provider = stamp_provider or (lambda: int(time.time_ns()))

        self._closed = False
        self._last_render_count = -1
        self._last_publish_wall = 0.0
        self.published_frames = 0
        self.last_rgb: np.ndarray | None = None
        self.last_camera_info: dict[str, Any] | None = None

        self._ros_context = None
        self._ros_node = ros_node
        self._owns_ros_node = False
        self._pub_image = None
        self._pub_info = None
        self._ros_msg_types: tuple[Any, Any] | None = None

        self._update_sub = None
        self._stage_sub = None

        self.http_client = BackendFrameClient(backend_url) if backend_url else None
        self._uploader = _AsyncFrameUploader(self.http_client) if self.http_client else None

        try:
            if enable_ros:
                self._init_ros(ros_node)
            if attach_kit_hooks:
                self._attach_kit_hooks()
        except Exception:
            self.close()
            raise

    def _init_ros(self, ros_node: Any) -> None:
        import rclpy
        from rclpy.context import Context
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo, Image

        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        if ros_node is None:
            self._ros_context = Context()
            rclpy.init(args=[], context=self._ros_context)
            self._ros_node = rclpy.create_node(
                "go2_camera_ros_bridge", context=self._ros_context, enable_rosout=False
            )
            self._owns_ros_node = True
        self._pub_image = self._ros_node.create_publisher(Image, self.image_topic, qos)
        self._pub_info = self._ros_node.create_publisher(CameraInfo, self.info_topic, qos)
        self._ros_msg_types = (Image, CameraInfo)

    def _attach_kit_hooks(self) -> None:
        import carb.eventdispatcher
        import omni.kit.app
        import omni.usd

        ctx = omni.usd.get_context()
        self._update_sub = (
            omni.kit.app.get_app()
            .get_update_event_stream()
            .create_subscription_to_pop(self._on_update, name="go2 camera ros bridge update")
        )
        # Strict CLAUDE.md rule: close bridge cleanly on stage CLOSING before teardown.
        self._stage_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=ctx.stage_event_name(omni.usd.StageEventType.CLOSING),
            on_event=lambda *_: self.close(),
            observer_name="go2 camera ros bridge stage closing",
        )

    def _on_update(self, *_args: Any) -> None:
        if self._closed:
            return
        self.poll_and_publish()

    def poll_and_publish(self, *, now_wall_s: float | None = None, force: bool = False) -> bool:
        """Read latest rendered RGB from FrontCamera (without touching render lifecycle) and publish."""
        if self._closed or self.camera is None:
            return False
        now = time.monotonic() if now_wall_s is None else float(now_wall_s)
        if not force and (now - self._last_publish_wall) < self.publish_period_s:
            return False

        render_count = getattr(self.camera, "render_count", None)
        if not force and render_count is not None and render_count == self._last_render_count:
            return False

        rgb = self.camera.get_rgb()
        if rgb is None:
            return False
        rgb_copy = np.ascontiguousarray(rgb, dtype=np.uint8).copy()
        stamp_ns = int(self._stamp_provider())

        try:
            intr = self.camera.intrinsics()
        except Exception:
            intr = default_go2_intrinsics(rgb_copy.shape[1], rgb_copy.shape[0])

        info_dict = build_camera_info_dict(intr, frame_id=self.frame_id, stamp_ns=stamp_ns)
        img_dict = build_image_payload(rgb_copy, frame_id=self.frame_id, stamp_ns=stamp_ns)

        self.last_rgb = rgb_copy
        self.last_camera_info = info_dict
        if render_count is not None:
            self._last_render_count = render_count
        self._last_publish_wall = now

        if self._pub_image is not None and self._pub_info is not None:
            self._publish_ros(img_dict, info_dict)
        if self._uploader is not None:
            self._uploader.submit(rgb_copy, stamp_ns, self.frame_id)

        self.published_frames += 1
        return True

    def _publish_ros(self, img_dict: dict[str, Any], info_dict: dict[str, Any]) -> None:
        if self._ros_msg_types is not None:
            Image, CameraInfo = self._ros_msg_types
            img_msg = Image()
            img_msg.header.frame_id = img_dict["header"]["frame_id"]
            img_msg.header.stamp.sec = img_dict["header"]["stamp"]["sec"]
            img_msg.header.stamp.nanosec = img_dict["header"]["stamp"]["nanosec"]
            img_msg.height = img_dict["height"]
            img_msg.width = img_dict["width"]
            img_msg.encoding = img_dict["encoding"]
            img_msg.is_bigendian = img_dict["is_bigendian"]
            img_msg.step = img_dict["step"]
            img_msg.data = img_dict["data"]

            info_msg = CameraInfo()
            info_msg.header = img_msg.header
            info_msg.width = info_dict["width"]
            info_msg.height = info_dict["height"]
            info_msg.distortion_model = info_dict["distortion_model"]
            info_msg.d = info_dict["d"]
            info_msg.k = info_dict["k"]
            info_msg.r = info_dict["r"]
            info_msg.p = info_dict["p"]

            self._pub_image.publish(img_msg)
            self._pub_info.publish(info_msg)
        else:
            # Support duck-typed mock publishers in offline tests
            self._pub_image.publish(img_dict)
            self._pub_info.publish(info_dict)

    @property
    def closed(self) -> bool:
        return self._closed

    def close(self) -> None:
        """Idempotent safe teardown: detach callbacks first, never pause render product."""
        if self._closed:
            return
        self._closed = True
        self._update_sub = None
        self._stage_sub = None

        if self._uploader is not None:
            self._uploader.close()
            self._uploader = None

        if self._ros_node is not None:
            try:
                if self._pub_image is not None and hasattr(self._ros_node, "destroy_publisher"):
                    self._ros_node.destroy_publisher(self._pub_image)
                if self._pub_info is not None and hasattr(self._ros_node, "destroy_publisher"):
                    self._ros_node.destroy_publisher(self._pub_info)
            except Exception:
                pass
            if self._owns_ros_node:
                try:
                    self._ros_node.destroy_node()
                except Exception:
                    pass
                if self._ros_context is not None:
                    self._ros_context.try_shutdown()
        self._pub_image = None
        self._pub_info = None
        self._ros_node = None
        self._ros_context = None

        # Only close the camera if we created/own it; FrontCamera.close() safely
        # releases window -> sensor annotators -> render product -> USD prims.
        if self.owns_camera and self.camera is not None:
            try:
                self.camera.close()
            except Exception:
                pass
        self.camera = None

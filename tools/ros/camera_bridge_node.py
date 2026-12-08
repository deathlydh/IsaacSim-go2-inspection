"""ROS 2 Humble camera bridge node forwarding /camera/front/image_raw to HTTP/Backend.

Provides:
- Pure-Python thread-safe :class:`CameraFrameBuffer` (testable without ROS 2).
- Lightweight HTTP server serving ``/latest.jpg``, ``/stream.mjpg``, ``/camera_info``, ``/health``.
- ROS 2 subscriber node subscribing to ``/camera/front/image_raw`` and
  ``/camera/front/camera_info`` (QoS BestEffort, KeepLast(2)) and optionally
  pushing frames to Backend HTTP stream via ``BackendFrameClient``.
"""
from __future__ import annotations

import argparse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import threading
import time
from typing import Any, Sequence

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
ISAAC_DIR = str(ROOT / "tools/isaac")
if ISAAC_DIR not in sys.path:
    sys.path.insert(0, ISAAC_DIR)

from camera_ros_bridge import (  # noqa: E402
    BackendFrameClient,
    DEFAULT_IMAGE_TOPIC,
    DEFAULT_INFO_TOPIC,
    encode_jpeg,
)


def ros_image_to_rgb(
    data: bytes | bytearray | Sequence[int],
    width: int,
    height: int,
    encoding: str,
) -> np.ndarray:
    """Convert raw ROS 2 sensor_msgs/Image bytes into an HxWx3 uint8 RGB array."""
    enc = encoding.lower().strip()
    buf = np.frombuffer(bytes(data), dtype=np.uint8)
    if enc == "rgb8":
        return np.ascontiguousarray(buf.reshape((height, width, 3)))
    if enc == "bgr8":
        return np.ascontiguousarray(buf.reshape((height, width, 3))[:, :, ::-1])
    if enc == "rgba8":
        return np.ascontiguousarray(buf.reshape((height, width, 4))[:, :, :3])
    if enc == "bgra8":
        return np.ascontiguousarray(buf.reshape((height, width, 4))[:, :, 2::-1])
    if enc == "mono8":
        gray = buf.reshape((height, width, 1))
        return np.ascontiguousarray(np.repeat(gray, 3, axis=2))
    raise ValueError(f"Unsupported ROS Image encoding: {encoding!r}")


class CameraFrameBuffer:
    """Thread-safe latest RGB frame, JPEG snapshot, and CameraInfo cache."""

    def __init__(self, *, jpeg_quality: int = 85) -> None:
        self.jpeg_quality = int(jpeg_quality)
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._rgb: np.ndarray | None = None
        self._jpeg: bytes | None = None
        self._camera_info: dict[str, Any] | None = None
        self._stamp_ns: int = 0
        self._frame_id: str = "front_camera_optical_frame"
        self._seq: int = 0
        self._updated_wall_s: float = 0.0

    def update_frame(
        self,
        rgb: np.ndarray,
        *,
        stamp_ns: int = 0,
        frame_id: str = "front_camera_optical_frame",
    ) -> int:
        arr = np.ascontiguousarray(rgb, dtype=np.uint8).copy()
        jpeg = encode_jpeg(arr, quality=self.jpeg_quality)
        with self._cond:
            self._rgb = arr
            self._jpeg = jpeg
            self._stamp_ns = int(stamp_ns)
            self._frame_id = frame_id
            self._seq += 1
            self._updated_wall_s = time.monotonic()
            self._cond.notify_all()
            return self._seq

    def update_camera_info(self, info: dict[str, Any]) -> None:
        with self._lock:
            self._camera_info = dict(info)

    def get_latest_rgb(self) -> tuple[np.ndarray | None, int, int]:
        with self._lock:
            rgb = self._rgb.copy() if self._rgb is not None else None
            return rgb, self._seq, self._stamp_ns

    def get_latest_jpeg(self) -> tuple[bytes | None, int, int]:
        with self._lock:
            return self._jpeg, self._seq, self._stamp_ns

    def wait_next_jpeg(self, last_seq: int, timeout_s: float = 1.0) -> tuple[bytes | None, int]:
        with self._cond:
            self._cond.wait_for(lambda: self._seq > last_seq, timeout=timeout_s)
            return self._jpeg, self._seq

    def get_camera_info(self) -> dict[str, Any] | None:
        with self._lock:
            return dict(self._camera_info) if self._camera_info is not None else None

    def health(self) -> dict[str, Any]:
        with self._lock:
            age_s = (time.monotonic() - self._updated_wall_s) if self._seq > 0 else None
            shape = list(self._rgb.shape) if self._rgb is not None else None
            return {
                "ok": True,
                "frames_received": self._seq,
                "shape_hwc": shape,
                "stamp_ns": self._stamp_ns,
                "frame_id": self._frame_id,
                "age_s": round(age_s, 3) if age_s is not None else None,
                "has_camera_info": self._camera_info is not None,
            }


def create_camera_http_server(
    buffer: CameraFrameBuffer,
    host: str = "127.0.0.1",
    port: int = 8765,
) -> ThreadingHTTPServer:
    """Create a lightweight HTTP server exposing latest.jpg, stream.mjpg, camera_info, health."""

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, _format: str, *_args: Any) -> None:
            return

        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path == "/health":
                body = json.dumps(buffer.health()).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if path == "/camera_info":
                info = buffer.get_camera_info()
                if info is None:
                    self.send_error(HTTPStatus.NOT_FOUND, "No CameraInfo received yet")
                    return
                body = json.dumps(info).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if path == "/latest.jpg":
                jpeg, seq, stamp_ns = buffer.get_latest_jpeg()
                if jpeg is None:
                    self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, "No frame received yet")
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self.send_header("X-Frame-Seq", str(seq))
                self.send_header("X-Camera-Stamp-Ns", str(stamp_ns))
                self.end_headers()
                self.wfile.write(jpeg)
                return
            if path == "/stream.mjpg":
                boundary = b"frame"
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={boundary.decode()}")
                self.end_headers()
                last_seq = 0
                try:
                    while True:
                        jpeg, seq = buffer.wait_next_jpeg(last_seq, timeout_s=1.0)
                        if jpeg is None:
                            continue
                        last_seq = seq
                        header = (
                            b"--" + boundary + b"\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            b"Content-Length: " + str(len(jpeg)).encode("ascii") + b"\r\n\r\n"
                        )
                        self.wfile.write(header + jpeg + b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            self.send_error(HTTPStatus.NOT_FOUND, "Not Found")

    return ThreadingHTTPServer((host, int(port)), Handler)


def run_ros_node(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Go2 ROS 2 Camera Bridge Node")
    parser.add_argument("--image-topic", default=DEFAULT_IMAGE_TOPIC)
    parser.add_argument("--info-topic", default=DEFAULT_INFO_TOPIC)
    parser.add_argument("--backend-url", default=None, help="Optional Backend HTTP base URL for frame push")
    parser.add_argument("--http-host", default="127.0.0.1")
    parser.add_argument("--http-port", type=int, default=8765, help="0 to disable local HTTP server")
    parser.add_argument("--jpeg-quality", type=int, default=85)
    parser.add_argument("--use-sim-time", action="store_true", default=True)
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image

    buffer = CameraFrameBuffer(jpeg_quality=args.jpeg_quality)
    client = BackendFrameClient(args.backend_url, jpeg_quality=args.jpeg_quality) if args.backend_url else None

    server = None
    server_thread = None
    if args.http_port > 0:
        server = create_camera_http_server(buffer, args.http_host, args.http_port)
        server_thread = threading.Thread(target=server.serve_forever, name="camera-http-server", daemon=True)
        server_thread.start()

    rclpy.init()
    node = rclpy.create_node(
        "go2_camera_bridge",
        parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", value=bool(args.use_sim_time))
        ],
    )
    qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)

    def on_image(msg: Image) -> None:
        rgb = ros_image_to_rgb(msg.data, int(msg.width), int(msg.height), msg.encoding)
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        buffer.update_frame(rgb, stamp_ns=stamp_ns, frame_id=msg.header.frame_id)
        if client is not None:
            jpeg, _seq, _st = buffer.get_latest_jpeg()
            if jpeg is not None:
                client.push_jpeg(jpeg, stamp_ns=stamp_ns, frame_id=msg.header.frame_id)

    def on_info(msg: CameraInfo) -> None:
        buffer.update_camera_info(
            {
                "frame_id": msg.header.frame_id,
                "width": int(msg.width),
                "height": int(msg.height),
                "distortion_model": msg.distortion_model,
                "d": list(msg.d),
                "k": list(msg.k),
                "r": list(msg.r),
                "p": list(msg.p),
            }
        )

    node.create_subscription(Image, args.image_topic, on_image, qos)
    node.create_subscription(CameraInfo, args.info_topic, on_info, qos)

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if server is not None:
            server.shutdown()
            server.server_close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(run_ros_node())

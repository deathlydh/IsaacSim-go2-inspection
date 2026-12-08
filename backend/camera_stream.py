"""Live Camera Stream manager: JPEG snapshot and MJPEG streaming with optional CV overlay."""
from __future__ import annotations

import asyncio
import threading
import time
from typing import Any, AsyncGenerator, Callable

import cv2
import numpy as np

from adapters.mock_go2 import MockGo2Adapter


class CameraStreamManager:
    """Thread-safe camera frame buffer serving /api/v1/camera/latest.jpg and /api/v1/camera/stream."""

    def __init__(self, adapter_getter: Callable[[], Any]) -> None:
        self._adapter_getter = adapter_getter
        self._lock = threading.RLock()
        self._raw_rgb: np.ndarray | None = None
        self._annotated_rgb: np.ndarray | None = None
        self._station_capture_ts: float = 0.0
        self._hold_station_frame_s: float = 3.5

    def update_station_frames(
        self,
        raw_rgb: np.ndarray,
        annotated_rgb: np.ndarray | None = None,
    ) -> None:
        with self._lock:
            self._raw_rgb = raw_rgb.copy()
            self._annotated_rgb = annotated_rgb.copy() if annotated_rgb is not None else raw_rgb.copy()
            self._station_capture_ts = time.monotonic()

    def push_external_frame(self, rgb: np.ndarray, annotated_rgb: np.ndarray | None = None) -> None:
        """Accept pushed camera frames from Isaac Sim ROS 2 camera bridge."""
        self.update_station_frames(rgb, annotated_rgb)

    def get_frame_rgb(self, overlay: bool = True) -> np.ndarray:
        adapter = self._adapter_getter()
        with self._lock:
            age = time.monotonic() - self._station_capture_ts
            # Show recent station inspection capture (with/without CV overlay) when just inspected or parked
            if self._raw_rgb is not None and age <= self._hold_station_frame_s:
                return (self._annotated_rgb if (overlay and self._annotated_rgb is not None) else self._raw_rgb).copy()

        # Otherwise fetch live frame from active adapter
        if isinstance(adapter, MockGo2Adapter):
            return adapter.get_live_camera_rgb()
        try:
            frame = adapter.capture_frame()
            return frame.image_rgb
        except Exception:
            with self._lock:
                if self._raw_rgb is not None:
                    return self._raw_rgb.copy()
            # Clean placeholder frame
            blank = np.full((540, 960, 3), (15, 23, 38), dtype=np.uint8)
            cv2.putText(
                blank,
                "GO2 CAMERA STANDBY",
                (300, 275),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.0,
                (102, 240, 255),
                2,
                cv2.LINE_AA,
            )
            return blank

    def get_latest_jpeg(self, overlay: bool = True, quality: int = 84) -> bytes:
        rgb = self.get_frame_rgb(overlay=overlay)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        ok, enc = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        if not ok:
            raise RuntimeError("Failed to encode JPEG frame")
        return enc.tobytes()

    async def mjpeg_generator(
        self,
        overlay: bool = True,
        fps: float = 10.0,
        request: Any = None,
        max_frames: int | None = None,
    ) -> AsyncGenerator[bytes, None]:
        delay = 1.0 / max(1.0, min(fps, 20.0))
        sent = 0
        try:
            while max_frames is None or sent < max_frames:
                if request is not None and await request.is_disconnected():
                    break
                jpeg = await asyncio.to_thread(self.get_latest_jpeg, overlay=overlay)
                if request is not None and await request.is_disconnected():
                    break
                header = (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                )
                yield header + jpeg + b"\r\n"
                sent += 1
                if max_frames is not None and sent >= max_frames:
                    break
                await asyncio.sleep(delay)
        except (asyncio.CancelledError, ConnectionResetError, BrokenPipeError):
            return

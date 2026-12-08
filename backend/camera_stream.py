"""Live Camera Stream manager: JPEG snapshot and MJPEG streaming with optional CV overlay."""
from __future__ import annotations

import asyncio
import threading
import time
from typing import Any, AsyncGenerator, Callable

import cv2
import numpy as np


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

    def _get_held_station_frame(self, overlay: bool) -> np.ndarray | None:
        with self._lock:
            if self._raw_rgb is None:
                return None
            age = time.monotonic() - self._station_capture_ts
            if age <= self._hold_station_frame_s:
                chosen = self._annotated_rgb if (overlay and self._annotated_rgb is not None) else self._raw_rgb
                return chosen.copy()
        return None

    def get_frame_rgb(self, overlay: bool = True) -> np.ndarray:
        # 1. Hold recent station inspection capture (with/without CV overlay) for 3.5 s in any mode
        held = self._get_held_station_frame(overlay=overlay)
        if held is not None:
            return held

        # 2. Fetch live RGB frame from active adapter (both MockGo2Adapter and SimGo2Adapter)
        adapter = self._adapter_getter()
        live_rgb_fn = getattr(adapter, "get_live_camera_rgb", None)
        if callable(live_rgb_fn):
            try:
                rgb = live_rgb_fn()
                if isinstance(rgb, np.ndarray) and rgb.ndim == 3 and rgb.size > 0:
                    return rgb
            except Exception:
                pass

        # 3. Fallback to adapter.capture_frame()
        capture_fn = getattr(adapter, "capture_frame", None)
        if callable(capture_fn):
            try:
                frame = capture_fn()
                img = getattr(frame, "image_rgb", None)
                if isinstance(img, np.ndarray) and img.ndim == 3 and img.size > 0:
                    return img
            except Exception:
                pass

        # 4. Fallback to cached station frame
        with self._lock:
            if self._raw_rgb is not None:
                return self._raw_rgb.copy()

        # 5. Clean standby placeholder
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
        # If no station frame is held, use adapter's fast-path zero-reencode live JPEG when available
        held = self._get_held_station_frame(overlay=overlay)
        if held is None:
            adapter = self._adapter_getter()
            live_jpeg_fn = getattr(adapter, "get_live_camera_jpeg", None)
            if callable(live_jpeg_fn):
                try:
                    jpeg = live_jpeg_fn()
                    if isinstance(jpeg, (bytes, bytearray)) and len(jpeg) > 0:
                        return bytes(jpeg)
                except Exception:
                    pass
            rgb = self.get_frame_rgb(overlay=overlay)
        else:
            rgb = held

        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        ok, enc = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        if not ok:
            raise RuntimeError("Failed to encode JPEG frame")
        return enc.tobytes()

    def _resolve_target_fps(self, explicit_fps: float | None) -> float:
        if explicit_fps is not None:
            return max(1.0, min(float(explicit_fps), 20.0))
        adapter = self._adapter_getter()
        if getattr(adapter, "mode_name", "") == "isaac":
            return 8.0
        return 10.0

    async def mjpeg_generator(
        self,
        overlay: bool = True,
        fps: float | None = None,
        request: Any = None,
        max_frames: int | None = None,
    ) -> AsyncGenerator[bytes, None]:
        sent = 0
        try:
            while max_frames is None or sent < max_frames:
                if request is not None and await request.is_disconnected():
                    break
                t0 = time.monotonic()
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
                target_delay = 1.0 / self._resolve_target_fps(fps)
                sleep_s = max(0.01, target_delay - (time.monotonic() - t0))
                await asyncio.sleep(sleep_s)
        except (asyncio.CancelledError, ConnectionResetError, BrokenPipeError):
            return

"""Camera source that always hands you the newest frame.

OpenCV buffers network streams; reading frame by frame from a phone stream
can leave you seconds behind reality, which makes closed-loop control
unstable. A background thread keeps reading and only the latest frame is kept.

Sources:
  "http://<phone-ip>:8080/video"   Android "IP Webcam" app (MJPEG)
  "0", "1", ...                    USB webcam / DroidCam / phone-as-webcam
  "path/to/video.mp4"              recorded video (for testing)
"""

from __future__ import annotations

import threading
import time

import cv2
import numpy as np


def _parse_source(source):
    s = str(source)
    return int(s) if s.isdigit() else s


class LatestFrameCamera:
    def __init__(self, source, reconnect_s: float = 1.0):
        self.source = _parse_source(source)
        self.reconnect_s = reconnect_s
        self._cap = None
        self._lock = threading.Lock()
        self._frame: np.ndarray | None = None
        self._t = 0.0
        self._id = 0
        self._running = True
        self._fps_t0 = time.monotonic()
        self._fps_n = 0
        self.fps = 0.0
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _open(self):
        cap = cv2.VideoCapture(self.source)
        try:
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass
        return cap if cap.isOpened() else None

    def _loop(self):
        while self._running:
            if self._cap is None:
                self._cap = self._open()
                if self._cap is None:
                    time.sleep(self.reconnect_s)
                    continue
            ok, frame = self._cap.read()
            if not ok:
                self._cap.release()
                self._cap = None
                time.sleep(self.reconnect_s)
                continue
            now = time.monotonic()
            with self._lock:
                self._frame, self._t = frame, now
                self._id += 1
            self._fps_n += 1
            if now - self._fps_t0 >= 1.0:
                self.fps = self._fps_n / (now - self._fps_t0)
                self._fps_t0, self._fps_n = now, 0

    def read(self) -> tuple[np.ndarray | None, float, int]:
        """(frame, capture time.monotonic(), frame counter). Frame is None
        until the first image arrives. Check the counter to skip repeats."""
        with self._lock:
            return (None if self._frame is None else self._frame.copy()), self._t, self._id

    def wait_first_frame(self, timeout_s: float = 10.0) -> bool:
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            if self.read()[0] is not None:
                return True
            time.sleep(0.05)
        return False

    def close(self):
        self._running = False
        self._thread.join(timeout=2.0)
        if self._cap is not None:
            self._cap.release()

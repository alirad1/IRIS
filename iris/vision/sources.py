"""Frame sources. Vision code only sees BGR numpy frames, never where they came from.

Each source has read() -> BGR frame (raises ConnectionError when the source is
gone) and close().
"""
from __future__ import annotations

import socket

import cv2
import numpy as np

from iris import protocol


class TcpJpegSource:
    """Frames from iris.camera.streamer over TCP."""

    def __init__(self, host: str, port: int, timeout_s: float = 5.0) -> None:
        self.host, self.port = host, port
        self._sock = socket.create_connection((host, port), timeout=timeout_s)
        self._sock.settimeout(timeout_s)

    def read(self) -> np.ndarray:
        try:
            jpeg = protocol.recv_frame(self._sock)
        except socket.timeout:
            raise ConnectionError("no frame within timeout")
        frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ConnectionError("could not decode JPEG")
        return frame

    def close(self) -> None:
        self._sock.close()


class OpenCVSource:
    """A local webcam index or a video file, for testing without the Pi."""

    def __init__(self, spec) -> None:
        self._cap = cv2.VideoCapture(int(spec) if str(spec).isdigit() else spec)
        if not self._cap.isOpened():
            raise ConnectionError(f"cannot open {spec}")

    def read(self) -> np.ndarray:
        ok, frame = self._cap.read()
        if not ok:
            raise ConnectionError("end of stream")
        return frame

    def close(self) -> None:
        self._cap.release()


class FreezeDetector:
    """True once the picture has been exactly identical for `after_s` seconds.

    A live camera always has some sensor noise, so identical frames mean the
    camera (or its reader) has frozen and is repeating an old picture."""

    def __init__(self, after_s: float = 0.7) -> None:
        self.after_s = after_s
        self._sig = None
        self._since = None

    def update(self, frame, t: float) -> bool:
        import zlib

        sig = zlib.crc32(np.ascontiguousarray(frame[::8, ::8]).tobytes())
        if sig != self._sig:
            self._sig, self._since = sig, t
            return False
        return t - self._since >= self.after_s


class LatestFrame:
    """Reads a source in a background thread and keeps only the newest frame, so
    a slow consumer never works on stale, buffered frames.

    get(after_seq) waits for a frame newer than after_seq and returns
    (frame, t_received, seq). Raises ConnectionError if the source died."""

    def __init__(self, source) -> None:
        import threading
        import time as _time

        self._time = _time
        self.source = source
        self._cv = threading.Condition()
        self._frame = None
        self._t = 0.0
        self._seq = 0
        self._error: Exception | None = None
        self._stop = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop:
            try:
                f = self.source.read()
            except Exception as e:  # noqa: BLE001 - handed to the consumer
                with self._cv:
                    self._error = e
                    self._cv.notify_all()
                return
            with self._cv:
                self._frame, self._t, self._seq = f, self._time.monotonic(), self._seq + 1
                self._cv.notify_all()

    def get(self, after_seq: int = 0, timeout_s: float = 5.0):
        with self._cv:
            ok = self._cv.wait_for(lambda: self._seq > after_seq or self._error is not None,
                                   timeout=timeout_s)
            if self._error is not None:
                raise ConnectionError(str(self._error))
            if not ok:
                raise ConnectionError("no frame within timeout")
            return self._frame, self._t, self._seq

    def fresh(self, settle_s: float = 0.0, timeout_s: float = 5.0):
        """A frame captured after this call (plus settle_s), never a buffered one."""
        with self._cv:
            seq = self._seq
        if settle_s:
            self._time.sleep(settle_s)
            with self._cv:
                seq = self._seq
        return self.get(seq, timeout_s)

    def close(self) -> None:
        self._stop = True
        self.source.close()


# Later, to run vision on the Pi: a PicameraSource whose read() returns
# Picamera2.capture_array("main"), with no other change to vision code.

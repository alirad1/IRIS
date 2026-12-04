"""Pi camera streamer: camera -> JPEG -> TCP (4-byte BE length + JPEG).

The camera is chosen by config camera.source: "csi" (ribbon, Picamera2) or
"usb" (UVC webcam at /dev/video<camera.usb_device>).

Run on the Pi from ~/IRIS:
    ~/iris-servo-venv/bin/python -m iris.camera.streamer
    ~/iris-servo-venv/bin/python -m iris.camera.streamer --snapshot /tmp/iris.jpg

One client at a time; a new client takes over from the current one.
Never touches the PCA9685.
"""
from __future__ import annotations

import argparse
import select
import socket
import sys
import time

from iris import config as config_mod
from iris import protocol
from iris.vision.sources import FreezeDetector


class CsiCamera:
    """Ribbon-cable camera through Picamera2."""

    def __init__(self, width: int, height: int, framerate: float) -> None:
        from picamera2 import Picamera2

        self.cam = Picamera2()
        # "RGB888" in Picamera2 gives pixels in B,G,R order, which is what OpenCV wants.
        cam_cfg = self.cam.create_video_configuration(
            main={"size": (width, height), "format": "RGB888"},
            controls={"FrameRate": float(framerate)},
        )
        self.cam.configure(cam_cfg)
        self.cam.start()
        time.sleep(0.5)  # let auto exposure settle

    def read(self):
        return self.cam.capture_array("main")

    def close(self) -> None:
        self.cam.stop()
        self.cam.close()


class UsbCamera:
    """Any UVC webcam through OpenCV/V4L2 (MJPG so 640x480 runs at full rate).

    Note: some UVC cameras (e.g. the Arducam OV5648) lower their frame rate in
    dim light to expose longer. More light gives more fps."""

    def __init__(self, device: int, width: int, height: int, framerate: float) -> None:
        import cv2

        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise SystemExit(f"cannot open USB camera /dev/video{device}")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, framerate)
        # Leave the driver's default buffers: with only 1, every other frame drops.
        for _ in range(10):  # let auto exposure settle
            self.cap.read()

    def read(self):
        ok, frame = self.cap.read()
        if not ok:
            raise RuntimeError("USB camera stopped giving frames (unplugged?)")
        return frame

    def close(self) -> None:
        self.cap.release()


def open_camera(cc):
    if cc.source == "usb":
        return UsbCamera(cc.usb_device, cc.width, cc.height, cc.framerate)
    return CsiCamera(cc.width, cc.height, cc.framerate)


def encode(cv2, frame, quality: int) -> bytes:
    ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    if not ok:
        raise RuntimeError("JPEG encode failed")
    return buf.tobytes()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="IRIS camera streamer")
    ap.add_argument("--config", default=str(config_mod.DEFAULT_CONFIG_PATH))
    ap.add_argument("--snapshot", metavar="PATH", help="save one frame as JPEG and exit")
    args = ap.parse_args(argv)
    cc = config_mod.load(args.config).camera

    import cv2

    cam = open_camera(cc)
    try:
        if args.snapshot:
            frame = cam.read()
            with open(args.snapshot, "wb") as f:
                f.write(encode(cv2, frame, 90))
            print(f"saved {frame.shape[1]}x{frame.shape[0]} frame to {args.snapshot}")
            return 0

        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", cc.tcp_port))
        srv.listen(4)
        print(f"{cc.source} camera {cc.width}x{cc.height} @ {cc.framerate} fps, TCP port {cc.tcp_port}. "
              "One viewer at a time; a new viewer takes over from the old one.", flush=True)
        conn, peer = None, None
        n, t0 = 0, time.monotonic()
        freeze, last_reopen = FreezeDetector(after_s=1.0), 0.0
        try:
            while True:
                # A new viewer replaces the current one (e.g. a forgotten window).
                ready, _, _ = select.select([srv], [], [], 0 if conn else None)
                if ready:
                    new, addr = srv.accept()
                    new.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    new.settimeout(2.0)
                    if conn is not None:
                        print(f"client {peer} replaced by {addr[0]}", flush=True)
                        conn.close()
                    else:
                        print(f"client {addr[0]} connected", flush=True)
                    conn, peer = new, addr[0]
                    n, t0 = 0, time.monotonic()
                frame = cam.read()
                now = time.monotonic()
                if freeze.update(frame, now) and now - last_reopen > 5.0:
                    # Identical pictures for over a second: the camera reader froze
                    # and keeps repeating an old frame. Reopening fixes it.
                    print("camera picture frozen; reopening the camera", flush=True)
                    cam.close()
                    cam = open_camera(cc)
                    freeze = FreezeDetector(after_s=1.0)
                    last_reopen = time.monotonic()
                    continue
                try:
                    protocol.send_frame(conn, encode(cv2, frame, cc.jpeg_quality))
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError,
                        socket.timeout, OSError):
                    print(f"client {peer} disconnected", flush=True)
                    conn.close()
                    conn, peer = None, None
                    continue
                n += 1
                if n % 300 == 0:
                    print(f"{n / (time.monotonic() - t0):.1f} fps", flush=True)
        except KeyboardInterrupt:
            pass
        finally:
            if conn is not None:
                conn.close()
            srv.close()
    finally:
        cam.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

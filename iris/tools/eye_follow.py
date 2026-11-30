"""PC: follow mode for the camera on the arm. Keeps the hand at the aim point.

    .venv\\Scripts\\python -m iris.tools.eye_follow --preview   # shows what it would do, sends nothing
    .venv\\Scripts\\python -m iris.tools.eye_follow             # moves the arm

Needs the Pi running the camera streamer and the motor service in normal mode
(bash ~/IRIS/scripts/run_pi.sh) and config/eye.json from eye_calibrate.

Keys: space = pause/resume (pause holds), q = quit (arm holds),
      click = set the aim point there (where the light lands, once there is one).
"""
from __future__ import annotations

import argparse
import sys
import time

import cv2

from iris import config as config_mod
from iris import pihost
from iris.config import JOINT_NAMES
from iris.aim.follow_logic import OneEuro
from iris.eye.servo_logic import DEFAULT_EYE_PATH, EyeModel, EyeServo, PosHistory
from iris.tools.motor_client import connect_checked
from iris.vision.hand import HandTracker
from iris.vision.sources import LatestFrame, TcpJpegSource

WIN = "IRIS eye follow (space pause, q quit, click = aim point)"
COLORS = {"TRACKING": (80, 220, 80), "CENTERED": (230, 200, 60), "AT LIMIT": (0, 165, 255),
          "LOST": (60, 60, 230), "PAUSED": (200, 200, 200)}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="IRIS follow mode, camera on the arm")
    ap.add_argument("--host", help="Pi address (default: ~/.ssh/config iris-pi)")
    ap.add_argument("--motor-host", help="motor service address (default: --host)")
    ap.add_argument("--eye", default=str(DEFAULT_EYE_PATH))
    ap.add_argument("--preview", action="store_true", help="never send motor commands")
    ap.add_argument("--gain", type=float, default=0.7, help="0.2-1.0 (default 0.7)")
    ap.add_argument("--deadband", type=float, default=35.0,
                    help="px from the aim point before it starts correcting (default 35)")
    ap.add_argument("--frames", type=int, default=0, help="stop after N frames (testing)")
    ap.add_argument("--no-window", action="store_true")
    args = ap.parse_args(argv)
    if not 0.05 <= args.gain <= 1.0:
        print("--gain must be between 0.05 and 1.0")
        return 2

    cfg = config_mod.load()
    host = pihost.resolve(args.host)
    model = EyeModel.load(args.eye, expect_config=config_mod.fingerprint())
    limits = [(j.min, j.max) for j in cfg.joints]

    motor = None
    if args.preview:
        start = [j.home for j in cfg.joints]
    else:
        motor = connect_checked(args.motor_host or host, cfg.motor.udp_port)
        start = list(motor.last["pos"])
        limits = [tuple(x) for x in motor.last["limits"]]  # the Pi's limits count
    servo = EyeServo(model, limits, start, gain=args.gain,
                     inner_px=min(12.0, args.deadband / 2), outer_px=args.deadband)
    hist = PosHistory()
    hist.add(time.monotonic(), start)
    filt = OneEuro()

    cam = LatestFrame(TcpJpegSource(host, cfg.camera.tcp_port))
    tracker = HandTracker()
    clicks = []
    if not args.no_window:
        cv2.namedWindow(WIN)
        cv2.setMouseCallback(WIN, lambda ev, x, y, *_: clicks.append((x, y))
                             if ev == cv2.EVENT_LBUTTONDOWN else None)
    t0 = time.monotonic()
    seq, n, counts, paused, msg = 0, 0, {}, False, ""
    print(("PREVIEW: no motor commands. " if args.preview else "")
          + f"Steering with {', '.join(JOINT_NAMES[i] for i in model.use)}.", flush=True)
    try:
        while True:
            frame, t_frame, seq = cam.get(seq)
            hand = tracker.detect(frame, int((t_frame - t0) * 1000))
            p = filt(hand.point_px, t_frame) if hand else None
            if hand is None:
                filt.reset()
            d = servo.update(p, t_frame, hist)
            counts[d.state] = counts.get(d.state, 0) + 1
            if motor is not None:
                r = None
                if d.kind == "target":
                    r = motor.target(d.targets)
                elif d.kind == "hold":
                    r = motor.hold()
                else:
                    r = motor.status()
                if r is not None:
                    hist.add(time.monotonic(), r["pos"])
                    msg = "" if r.get("ok") else str(r.get("error"))
                else:
                    msg = motor.error or "motor service not answering"
            n += 1

            if not args.no_window:
                for (x, y) in clicks:
                    model.aim_px = (float(x), float(y))
                    model.save(args.eye)
                    msg = f"aim point set to ({x}, {y}) and saved"
                clicks.clear()
                v = frame.copy()
                ax, ay = int(model.aim_px[0]), int(model.aim_px[1])
                col = COLORS.get(d.state, (255, 255, 255))
                cv2.circle(v, (ax, ay), int(servo.outer_px), (120, 120, 120), 1, cv2.LINE_AA)
                cv2.drawMarker(v, (ax, ay), col, cv2.MARKER_CROSS, 30, 2)
                if hand is not None:
                    for x, y in hand.landmarks_px:
                        cv2.circle(v, (int(x), int(y)), 2, (0, 220, 255), -1)
                if p is not None:
                    cv2.circle(v, (int(p[0]), int(p[1])), 10, (80, 220, 80), 2, cv2.LINE_AA)
                    cv2.line(v, (ax, ay), (int(p[0]), int(p[1])), col, 1, cv2.LINE_AA)
                cv2.rectangle(v, (0, 0), (v.shape[1], 26), (0, 0, 0), -1)
                label = d.state + ("  [PREVIEW]" if args.preview else "")
                cv2.putText(v, label, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1, cv2.LINE_AA)
                if msg:
                    cv2.putText(v, msg[:60], (180, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                                (60, 60, 230), 1, cv2.LINE_AA)
                if d.targets is not None:
                    tx = "  ".join(f"{nm}{x:+.1f}" for nm, x in zip(JOINT_NAMES, d.targets))
                    cv2.putText(v, tx, (8, v.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                                (230, 230, 230), 1, cv2.LINE_AA)
                cv2.imshow(WIN, v)
                k = cv2.waitKey(1) & 0xFF
                if k == ord("q"):
                    break
                if k == ord(" "):
                    paused = not paused
                    pd = servo.pause(paused, hist.at(float("inf")))
                    if motor is not None and pd.kind == "hold":
                        motor.hold()
            if args.frames and n >= args.frames:
                break
    except ConnectionError as e:
        print(f"camera stream ended: {e}")
    finally:
        if motor is not None:
            motor.hold()
            motor.close()
        cam.close()
        tracker.close()
        cv2.destroyAllWindows()
    el = time.monotonic() - t0
    print(f"{n} frames in {el:.1f} s ({n / max(el, 1e-6):.1f} fps); states: {counts}. "
          "The arm holds where it is.")
    return 0


if __name__ == "__main__":
    sys.exit(main())

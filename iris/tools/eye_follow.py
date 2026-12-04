"""PC: follow mode for the camera on the arm. Keeps the hand at the aim point.

    python -m iris.tools.eye_follow --host <Pi IP> --preview   # shows what it would do, sends nothing
    python -m iris.tools.eye_follow --host <Pi IP>             # moves the arm
    python -m iris.tools.eye_follow --source 0                 # own webcam, no Pi, nothing moves

Needs the Pi running the camera streamer and the motor service in normal mode
(bash ~/IRIS/scripts/run_pi.sh) and config/eye.json from eye_calibrate.

It starts OFF: the hand is tracked and drawn, but the arm doesn't follow until
you press space. Keys: space = on/off (off brakes and holds), h = off and go
home, q = quit (arm holds). The window can be resized or maximized; the picture
keeps its shape. The aim point is the centre of the picture.

Steering joints: --joints (default j0,pair,j4). Joints not listed are moved to
their home at start and held there (j3 by default). --weights makes a joint do
less of the work when another can do the same (default j4=3: pair does most of
the up/down, j4 helps).
"""
from __future__ import annotations

import argparse
import sys
import time
from collections import deque

import cv2
import numpy as np

from iris import config as config_mod
from iris import pihost
from iris.config import JOINT_NAMES
from iris.eye.servo_logic import DEFAULT_EYE_PATH, EyeModel, EyeServo, PosHistory
from iris.tools.motor_client import connect_checked, stationary
from iris.vision.filters import OneEuro
from iris.vision.hand import HandTracker
from iris.vision.sources import FreezeDetector, LatestFrame, OpenCVSource, TcpJpegSource

WIN = "IRIS   [space] on/off   [h] home   [q] quit"
SCALE = 2  # draw on a 2x picture so the text stays sharp on a big screen

# BGR
YELLOW = (0, 220, 255)
GREEN = (80, 220, 80)
RED = (60, 60, 230)
GREY = (170, 170, 170)
FONT = cv2.FONT_HERSHEY_SIMPLEX


def draw_overlay(frame, state, aim_px, outer_px, hand_landmarks=None, point=None,
                 fps=0.0, msg="", preview=False, off=False):
    """The picture shown on screen. Returns a new 2x image; frame is untouched."""
    S = SCALE
    v = cv2.resize(frame, None, fx=S, fy=S, interpolation=cv2.INTER_LINEAR)
    ax, ay = int(aim_px[0] * S), int(aim_px[1] * S)

    # Aim point: where the light points.
    cv2.circle(v, (ax, ay), int(outer_px * S), GREY, 1, cv2.LINE_AA)
    cv2.drawMarker(v, (ax, ay), GREY if off else GREEN, cv2.MARKER_CROSS, 24, 1, cv2.LINE_AA)

    if hand_landmarks is not None:
        for x, y in hand_landmarks:
            cv2.circle(v, (int(x * S), int(y * S)), 3, YELLOW, -1, cv2.LINE_AA)
    if point is not None:
        px, py = int(point[0] * S), int(point[1] * S)
        if not off:
            cv2.line(v, (ax, ay), (px, py), GREEN, 1, cv2.LINE_AA)
        cv2.circle(v, (px, py), 14, GREEN, 2, cv2.LINE_AA)

    lines = [(f"{fps:4.1f} fps", YELLOW),
             (("OFF" if off and state == "PAUSED" else state) + ("  [preview]" if preview else ""),
              YELLOW)]
    if msg:
        lines.append((msg[:60], RED))
    for i, (txt, col) in enumerate(lines):
        cv2.putText(v, txt, (12, 28 + 26 * i), FONT, 0.6, col, 1, cv2.LINE_AA)
    return v


def fit_to_window(img, win_w, win_h):
    """Pad with black so the picture has the window's shape; the window then scales
    it without stretching (some OpenCV backends ignore WINDOW_KEEPRATIO)."""
    if win_w <= 0 or win_h <= 0:
        return img
    h, w = img.shape[:2]
    if win_w * h > w * win_h:      # window wider than the picture
        pad = int(round(h * win_w / win_h)) - w
        return cv2.copyMakeBorder(img, 0, 0, pad // 2, pad - pad // 2, cv2.BORDER_CONSTANT)
    if win_w * h < w * win_h:      # window taller
        pad = int(round(w * win_h / win_w)) - h
        return cv2.copyMakeBorder(img, pad // 2, pad - pad // 2, 0, 0, cv2.BORDER_CONSTANT)
    return img


def parse_joints(text):
    names = [n.strip() for n in text.split(",") if n.strip()]
    bad = [n for n in names if n not in JOINT_NAMES]
    if bad:
        raise SystemExit(f"--joints: unknown {bad}; choose from {list(JOINT_NAMES)}")
    return [JOINT_NAMES.index(n) for n in names]


def parse_weights(text):
    w = [1.0] * len(JOINT_NAMES)
    for part in filter(None, (x.strip() for x in text.split(","))):
        name, _, val = part.partition("=")
        if name not in JOINT_NAMES:
            raise SystemExit(f"--weights: unknown joint {name!r}")
        try:
            w[JOINT_NAMES.index(name)] = float(val)
        except ValueError:
            raise SystemExit(f"--weights: {part!r} should look like j4=3")
        if w[JOINT_NAMES.index(name)] <= 0:
            raise SystemExit("--weights must be > 0")
    return w


def drive(motor, goal, timeout_s=30.0):
    """Stream a goal until the arm is still on it (or timeout). Returns last status."""
    t0, st = time.monotonic(), None
    while time.monotonic() - t0 < timeout_s:
        st = motor.target(goal)
        if st is not None and stationary(st, goal):
            return st
        time.sleep(0.05)
    return st


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="IRIS follow mode, camera on the arm")
    ap.add_argument("--host", help="Pi address (default: ~/.ssh/config iris-pi)")
    ap.add_argument("--motor-host", help="motor service address (default: --host)")
    ap.add_argument("--eye", default=str(DEFAULT_EYE_PATH))
    ap.add_argument("--preview", action="store_true", help="never send motor commands")
    ap.add_argument("--source", help="local webcam index or video file instead of the Pi "
                                     "(implies --preview)")
    ap.add_argument("--gain", type=float, default=0.7, help="0.2-1.0 (default 0.7)")
    ap.add_argument("--deadband", type=float, default=35.0,
                    help="px from the aim point before it starts correcting (default 35)")
    ap.add_argument("--joints", default="j0,pair,j4",
                    help="joints to steer with (default j0,pair,j4); others stay at home")
    ap.add_argument("--weights", default="j4=3",
                    help="higher = joint used less, e.g. j4=3,j0=1 (default j4=3)")
    ap.add_argument("--start-on", action="store_true",
                    help="start following right away (default: start off, space turns it on)")
    ap.add_argument("--frames", type=int, default=0, help="stop after N frames (testing)")
    ap.add_argument("--no-window", action="store_true")
    args = ap.parse_args(argv)
    if not 0.05 <= args.gain <= 1.0:
        print("--gain must be between 0.05 and 1.0")
        return 2

    cfg = config_mod.load()
    if args.source is not None:
        args.preview = True
    host = None if args.source is not None else pihost.resolve(args.host)
    try:
        model = EyeModel.load(args.eye, expect_config=config_mod.fingerprint())
    except ValueError as e:
        print(e)
        return 1
    limits = [(j.min, j.max) for j in cfg.joints]
    use = parse_joints(args.joints)
    weights = parse_weights(args.weights)
    missing = [JOINT_NAMES[i] for i in use if np.hypot(*model.J[:, i]) < 0.3]
    if missing:
        print(f"{', '.join(missing)} wasn't moved during calibration, so it can't steer. "
              f"Leave it out of --joints or recalibrate moving it too.")
        return 1
    s = np.linalg.svd(model.J[:, use], compute_uv=False)
    if len(use) < 2 or s[-1] < 0.2 * s[0]:
        print(f"{args.joints} can't steer both left/right and up/down with this calibration. "
              "Add a joint to --joints.")
        return 1
    homes = [j.home for j in cfg.joints]
    fixed = {i: homes[i] for i in range(len(JOINT_NAMES)) if i not in use}

    motor = None
    if args.preview:
        start = [j.home for j in cfg.joints]
    else:
        motor = connect_checked(args.motor_host or host, cfg.motor.udp_port)
        start = list(motor.last["pos"])
        limits = [tuple(x) for x in motor.last["limits"]]  # the Pi's limits count
    servo = EyeServo(model, limits, start, gain=args.gain,
                     inner_px=min(12.0, args.deadband / 2), outer_px=args.deadband,
                     use=use, weights=weights, fixed=fixed)
    if motor is not None and servo.goal != start:
        print("Moving " + ", ".join(JOINT_NAMES[i] for i in fixed) + " to home first...",
              flush=True)
        st = drive(motor, servo.goal)
        if st is not None:
            start = list(st["pos"])
    hist = PosHistory()
    hist.add(time.monotonic(), start)
    filt = OneEuro()

    cam = LatestFrame(OpenCVSource(args.source) if args.source is not None
                      else TcpJpegSource(host, cfg.camera.tcp_port))
    tracker = HandTracker()
    t0 = time.monotonic()
    seq, n, counts, msg = 0, 0, {}, ""
    paused = not args.start_on  # OFF until space
    if paused:
        servo.pause(True)
        if motor is not None:
            motor.hold()
    times = deque(maxlen=30)
    if not args.no_window:
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
        cv2.resizeWindow(WIN, 1280, 960)
    homing = None  # goal while the h key is taking the arm home
    freeze = FreezeDetector()  # a frozen picture must never be steered on
    print(("PREVIEW: no motor commands. " if args.preview else "")
          + f"Steering with {', '.join(JOINT_NAMES[i] for i in use)}"
          + (f"; holding {', '.join(JOINT_NAMES[i] for i in fixed)} at home" if fixed else "")
          + ". Starts " + ("ON" if args.start_on else "OFF: press space to follow")
          + ".", flush=True)
    try:
        while True:
            frame, t_frame, seq = cam.get(seq)
            frozen = freeze.update(frame, t_frame)
            # Frozen picture = no information: treat it like a lost hand (brake, hold).
            hand = None if frozen else tracker.detect(frame, int((t_frame - t0) * 1000))
            p = filt(hand.point_px, t_frame) if hand else None
            if hand is None:
                filt.reset()
            d = servo.update(p, t_frame, hist)
            if frozen and homing is None:
                d.state = "CAMERA FROZEN"
            if homing is not None:
                d.kind, d.targets, d.state = "target", list(homing), "HOMING"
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
                    if homing is not None and stationary(r, homing):
                        homing = None  # home reached; stay paused (space resumes)
                    msg = "" if r.get("ok") else str(r.get("error"))
                else:
                    msg = motor.error or "motor service not answering"
            n += 1

            if not args.no_window:
                times.append(t_frame)
                fps = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
                v = draw_overlay(frame, d.state, model.aim_px, servo.outer_px,
                                 hand.landmarks_px if hand is not None else None, p,
                                 fps, msg, args.preview, off=paused and homing is None)
                try:
                    _, _, ww, wh = cv2.getWindowImageRect(WIN)
                    v = fit_to_window(v, ww, wh)
                except cv2.error:
                    pass
                cv2.imshow(WIN, v)
                k = cv2.waitKey(1) & 0xFF
                if k == ord("q"):
                    break
                if k == ord(" "):
                    homing = None
                    paused = not paused
                    pd = servo.pause(paused, hist.at(float("inf")))
                    if motor is not None and pd.kind == "hold":
                        motor.hold()
                if k == ord("h"):
                    paused = True
                    servo.pause(True)
                    homing = list(homes) if motor is not None else None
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

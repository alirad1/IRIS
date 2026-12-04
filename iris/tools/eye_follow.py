"""PC: follow mode for the camera on the arm. Keeps the hand at the aim point.

    .venv\\Scripts\\python -m iris.tools.eye_follow --preview   # shows what it would do, sends nothing
    .venv\\Scripts\\python -m iris.tools.eye_follow             # moves the arm

Needs the Pi running the camera streamer and the motor service in normal mode
(bash ~/IRIS/scripts/run_pi.sh) and config/eye.json from eye_calibrate.

Keys: space = pause/resume (pause holds), h = pause and go home, q = quit (arm holds).
The aim point is the centre of the picture.

Steering joints: --joints (default j0,pair,j4). Joints not listed are moved to
their home at start and held there (j3 by default). --weights makes a joint do
less of the work when another can do the same (default j4=3: pair does most of
the up/down, j4 helps).
"""
from __future__ import annotations

import argparse
import sys
import time

import cv2
import numpy as np

from iris import config as config_mod
from iris import pihost
from iris.config import JOINT_NAMES
from iris.eye.servo_logic import DEFAULT_EYE_PATH, EyeModel, EyeServo, PosHistory
from iris.tools.motor_client import connect_checked, stationary
from iris.vision.filters import OneEuro
from iris.vision.hand import HandTracker
from iris.vision.sources import FreezeDetector, LatestFrame, TcpJpegSource

WIN = "IRIS follow (space pause, h home, q quit)"
COLORS = {"TRACKING": (80, 220, 80), "CENTERED": (230, 200, 60), "AT LIMIT": (0, 165, 255),
          "LOST": (60, 60, 230), "PAUSED": (200, 200, 200), "HOMING": (200, 200, 200),
          "CAMERA FROZEN": (60, 60, 230)}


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
    ap.add_argument("--gain", type=float, default=0.7, help="0.2-1.0 (default 0.7)")
    ap.add_argument("--deadband", type=float, default=35.0,
                    help="px from the aim point before it starts correcting (default 35)")
    ap.add_argument("--joints", default="j0,pair,j4",
                    help="joints to steer with (default j0,pair,j4); others stay at home")
    ap.add_argument("--weights", default="j4=3",
                    help="higher = joint used less, e.g. j4=3,j0=1 (default j4=3)")
    ap.add_argument("--frames", type=int, default=0, help="stop after N frames (testing)")
    ap.add_argument("--no-window", action="store_true")
    args = ap.parse_args(argv)
    if not 0.05 <= args.gain <= 1.0:
        print("--gain must be between 0.05 and 1.0")
        return 2

    cfg = config_mod.load()
    host = pihost.resolve(args.host)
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

    cam = LatestFrame(TcpJpegSource(host, cfg.camera.tcp_port))
    tracker = HandTracker()
    t0 = time.monotonic()
    seq, n, counts, paused, msg = 0, 0, {}, False, ""
    homing = None  # goal while the h key is taking the arm home
    freeze = FreezeDetector()  # a frozen picture must never be steered on
    print(("PREVIEW: no motor commands. " if args.preview else "")
          + f"Steering with {', '.join(JOINT_NAMES[i] for i in use)}"
          + (f"; holding {', '.join(JOINT_NAMES[i] for i in fixed)} at home" if fixed else "")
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

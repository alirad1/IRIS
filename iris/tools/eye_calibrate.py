"""PC: measure what each joint does to the arm camera's picture. MOVES THE ARM.

    .venv\\Scripts\\python -m iris.tools.eye_calibrate                  # j0, pair, j4
    .venv\\Scripts\\python -m iris.tools.eye_calibrate --joints j0,pair,j3,j4

Needs the Pi running the camera streamer and the motor service in normal mode
(bash ~/IRIS/scripts/run_pi.sh). For each joint, one at a time, it moves 3
degrees, measures how far the scene shifted in the picture, and moves back.
Keep the view still while it runs: no hands or people moving in it, and point
the camera at something with texture (floor, table with objects), not a blank wall.
Saves config/eye.json, which eye_follow uses.
"""
from __future__ import annotations

import argparse
import sys
import time

import numpy as np

from iris import config as config_mod
from iris import pihost
from iris.config import JOINT_NAMES
from iris.eye.servo_logic import DEFAULT_EYE_PATH, EyeModel, measure_shift
from iris.tools.motor_client import connect_checked, stationary
from iris.vision.sources import LatestFrame, TcpJpegSource

STEP_DEG = 3.0
SETTLE_S = 0.8
MIN_PX_PER_DEG = 1.0
MIN_CONFIDENCE = 0.08


class Fail(Exception):
    pass


def move_to(motor, goal, timeout_s=15.0):
    t0 = time.monotonic()
    while True:
        st = motor.target(goal)
        if st is None:
            raise Fail(f"motor service stopped answering ({motor.error}); stopping")
        if not st.get("ok"):
            raise Fail(f"motor service rejected the move: {st.get('error')}")
        if stationary(st, goal, tol=0.02):
            return st
        if time.monotonic() - t0 > timeout_s:
            raise Fail("move took too long")
        time.sleep(0.05)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Measure joint -> picture motion for the arm camera")
    ap.add_argument("--joints", default="j0,pair,j4",
                    help="joints to measure and steer with (default j0,pair,j4; j3 left out)")
    ap.add_argument("--host", help="Pi address (default: ~/.ssh/config iris-pi)")
    ap.add_argument("--motor-host", help="motor service address (default: --host)")
    ap.add_argument("--out", default=str(DEFAULT_EYE_PATH))
    args = ap.parse_args(argv)

    names = [n.strip() for n in args.joints.split(",") if n.strip()]
    bad = [n for n in names if n not in JOINT_NAMES]
    if bad or len(names) < 2:
        print(f"--joints needs at least 2 of {JOINT_NAMES}; got {names}")
        return 2
    idx = [JOINT_NAMES.index(n) for n in names]

    cfg = config_mod.load()
    host = pihost.resolve(args.host)
    motor = connect_checked(args.motor_host or host, cfg.motor.udp_port)
    cam = LatestFrame(TcpJpegSource(host, cfg.camera.tcp_port))
    J = np.zeros((2, 4))
    report = {}
    try:
        start = list(motor.status()["pos"])
        frame, _, _ = cam.fresh()
        h, w = frame.shape[:2]
        print(f"Arm at {[round(x, 1) for x in start]}. Measuring {', '.join(names)} "
              f"with {STEP_DEG:g} deg moves. Keep the view still.\n", flush=True)
        for i in idx:
            name = JOINT_NAMES[i]
            lo, hi = motor.last["limits"][i]  # the Pi's limits are the ones that count
            d = STEP_DEG if start[i] + STEP_DEG <= hi else -STEP_DEG
            if not lo <= start[i] + d <= hi:
                raise Fail(f"{name} has no room for a {STEP_DEG} deg move inside its limits")
            a, _, _ = cam.fresh(SETTLE_S)
            goal = list(start)
            goal[i] += d
            print(f"  {name}: {start[i]:+.1f} -> {goal[i]:+.1f} ...", end="", flush=True)
            move_to(motor, goal)
            b, _, _ = cam.fresh(SETTLE_S)
            move_to(motor, start)
            c, _, _ = cam.fresh(SETTLE_S)
            fx, fy, fc = measure_shift(a, b)       # out
            bx, by, bc = measure_shift(b, c)       # back
            col = np.array([(fx - bx) / 2.0, (fy - by) / 2.0]) / d
            mismatch = float(np.hypot(fx + bx, fy + by))
            conf = min(fc, bc)
            J[:, i] = col
            report[name] = {"px_per_deg": [round(col[0], 2), round(col[1], 2)],
                            "confidence": round(conf, 3), "out_back_mismatch_px": round(mismatch, 1)}
            print(f" picture moves ({col[0]:+.2f}, {col[1]:+.2f}) px per deg"
                  f"   [confidence {conf:.2f}, out/back mismatch {mismatch:.1f} px]", flush=True)
            if conf < MIN_CONFIDENCE:
                print(f"     low confidence: the scene may be too plain or something moved. "
                      f"{name} will not be used.")
                J[:, i] = 0.0
    except Fail as e:
        print(f"\nSTOPPED: {e}. The arm holds where it is; nothing saved.")
        motor.hold()
        return 1
    except ConnectionError as e:
        print(f"\nSTOPPED: camera stream problem ({e}). The arm holds; nothing saved.")
        motor.hold()
        return 1
    finally:
        cam.close()

    use = [i for i in idx if np.hypot(*J[:, i]) >= MIN_PX_PER_DEG]
    skipped = [JOINT_NAMES[i] for i in idx if i not in use]
    if len(use) < 2:
        print(f"\nOnly {len(use)} joint(s) clearly move the picture; need 2. Nothing saved.")
        return 1
    Ju = J[:, use]
    s = np.linalg.svd(Ju, compute_uv=False)
    if s[-1] < 0.25 * s[0]:
        print("\nThe measured joints all move the picture in nearly the same direction, so "
              "they can't steer both left/right and up/down. Nothing saved. Try adding "
              "another joint with --joints.")
        return 1
    model = EyeModel(J, use, (w / 2.0, h / 2.0), (w, h), config_mod.fingerprint())
    model.save(args.out, extra={"measured_at_pose": [round(x, 2) for x in start],
                                "measurements": report})
    print(f"\nSaved {args.out}. Steering with {', '.join(JOINT_NAMES[i] for i in use)}"
          + (f" (not used: {', '.join(skipped)}: they barely move the picture)" if skipped else "")
          + ". Aim point = picture centre.")
    return 0


if __name__ == "__main__":
    sys.exit(main())

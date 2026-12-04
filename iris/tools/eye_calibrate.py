"""PC: manual calibration for the camera on the arm. You drive; it measures.

    .venv\\Scripts\\python -m iris.tools.eye_calibrate

Needs the Pi running the camera streamer and the motor service in normal mode
(bash ~/IRIS/scripts/run_pi.sh).

1. Put a small mark that won't move on the table (tape, a coin) where the camera sees it.
2. Click the mark. Jog the arm somewhere else, click the mark again. Repeat about
   10 times, changing every joint you want it to steer with (j0, pair, j4...).
3. The panel shows the fit error. Below ~8 px is good.
4. Check: the yellow circle is where it predicts the mark is. Jog around; it
   should stay on the mark. If it does, press S to save config/eye.json.

Keys: 1-4 joint, a/d jog, w/s step size, space stop, h home,
      click = "the mark is here", u undo, c clear (twice), S save, q quit.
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
from iris.eye.servo_logic import DEFAULT_EYE_PATH, EyeModel, fit_jacobian
from iris.tools.motor_client import connect_checked, stationary
from iris.vision.sources import FreezeDetector, LatestFrame, TcpJpegSource

STEPS = (1.0, 2.0, 5.0, 10.0)
PANEL_W = 320
GOOD_RMS_PX = 8.0
WIN = "IRIS camera calibration"
WHITE, GREY, GREEN, YELLOW, RED, CYAN = ((235, 235, 235), (150, 150, 150), (80, 220, 80),
                                         (0, 220, 255), (60, 60, 230), (230, 200, 60))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Manual calibration for the camera on the arm")
    ap.add_argument("--host", help="Pi address (default: ~/.ssh/config iris-pi)")
    ap.add_argument("--out", default=str(DEFAULT_EYE_PATH))
    ap.add_argument("--motor-host", help=argparse.SUPPRESS)  # testing with a dry-run service
    args = ap.parse_args(argv)

    cfg = config_mod.load()
    host = pihost.resolve(args.host)
    motor = connect_checked(args.motor_host or host, cfg.motor.udp_port)
    st = motor.last
    goal = list(st["pos"])
    limits = [tuple(x) for x in st["limits"]]
    cam = LatestFrame(TcpJpegSource(host, cfg.camera.tcp_port))

    clicks, fit, fit_msg = [], None, "click the mark to start"
    saved, msg = True, "Put a fixed mark on the table, then click it."
    pending = []
    cv2.namedWindow(WIN)
    cv2.setMouseCallback(WIN, lambda ev, x, y, *_: pending.append((x, y))
                         if ev == cv2.EVENT_LBUTTONDOWN else None)
    sel, step_i, clear_armed, quit_armed, seq = 0, 2, False, False, 0
    freeze = FreezeDetector()

    def refit():
        nonlocal fit, fit_msg
        try:
            fit = fit_jacobian(clicks)
            fit_msg = ""
        except ValueError as e:
            fit, fit_msg = None, str(e)

    try:
        while True:
            frame, t_frame, seq = cam.get(seq)
            frozen = freeze.update(frame, t_frame)
            h, w = frame.shape[:2]
            reply = motor.target(goal)
            if reply is not None:
                st = reply
            moving = not stationary(st, goal)

            for (x, y) in pending:
                if x >= w:
                    continue
                if frozen:
                    msg = "camera picture is frozen: click not recorded"
                    continue
                if moving or reply is None:
                    msg = "wait until the arm has stopped, then click"
                    continue
                clicks.append(((float(x), float(y)), list(st["pos"])))
                saved = False
                refit()
                msg = f"click {len(clicks)} at ({x}, {y})"
            pending.clear()

            k = cv2.waitKey(1) & 0xFF
            if k != 255:
                clear_armed = clear_armed and k == ord("c")
                quit_armed = quit_armed and k == ord("q")
            if k in (ord("1"), ord("2"), ord("3"), ord("4")):
                sel = k - ord("1")
                msg = f"picked {JOINT_NAMES[sel]}"
            elif k in (ord("a"), ord("d")):
                lo, hi = limits[sel]
                g = goal[sel] + (STEPS[step_i] if k == ord("d") else -STEPS[step_i])
                goal[sel] = min(max(g, lo), hi)
                msg = f"{JOINT_NAMES[sel]} -> {goal[sel]:+.1f}" + (" (at limit)" if g != goal[sel] else "")
            elif k == ord("w"):
                step_i = min(step_i + 1, len(STEPS) - 1)
                msg = f"step {STEPS[step_i]:g} deg"
            elif k == ord("s"):
                step_i = max(step_i - 1, 0)
                msg = f"step {STEPS[step_i]:g} deg"
            elif k == ord(" "):
                motor.hold()
                time.sleep(0.3)
                s2 = motor.status()
                if s2:
                    st, goal = s2, list(s2["pos"])
                msg = "stopped"
            elif k == ord("h"):
                goal = [j.home for j in cfg.joints]
                msg = "going home"
            elif k == ord("u") and clicks:
                clicks.pop()
                refit()
                saved = False
                msg = f"removed last click ({len(clicks)} left)"
            elif k == ord("c"):
                if clear_armed:
                    clicks, clear_armed, saved = [], False, False
                    refit()
                    msg = "all clicks cleared"
                else:
                    clear_armed = True
                    msg = "press c again to clear ALL clicks"
            elif k == ord("S"):
                if fit is None:
                    msg = f"not saved: {fit_msg}"
                else:
                    model = EyeModel(fit.J, fit.use, (w / 2.0, h / 2.0), (w, h),
                                     config_mod.fingerprint())
                    model.save(args.out, extra={
                        "fit_rms_px": round(fit.rms_px, 2),
                        "clicks": [{"px": [round(p[0], 1), round(p[1], 1)],
                                    "pose": [round(x, 2) for x in q]} for p, q in clicks]})
                    saved = True
                    msg = (f"saved {args.out}" if fit.rms_px <= GOOD_RMS_PX else
                           f"saved, but fit error {fit.rms_px:.1f} px is high: check clicks")
            elif k == ord("q"):
                if not saved and not quit_armed:
                    quit_armed = True
                    msg = "not saved! q again to quit anyway, S to save"
                else:
                    break

            # ---- draw
            v = frame.copy()
            cv2.drawMarker(v, (w // 2, h // 2), CYAN, cv2.MARKER_CROSS, 24, 1)
            if fit is not None:
                px, py = fit.predict(st["pos"])
                if 0 <= px < w and 0 <= py < h:
                    cv2.circle(v, (int(px), int(py)), 14, YELLOW, 2, cv2.LINE_AA)
            for (p, q) in clicks:  # show clicks taken at (about) this pose
                if np.max(np.abs(np.array(q) - np.array(st["pos"]))) < 0.5:
                    cv2.drawMarker(v, (int(p[0]), int(p[1])), GREEN, cv2.MARKER_TILTED_CROSS, 14, 2)

            panel = np.zeros((h, PANEL_W, 3), np.uint8)
            y = 22

            def put(text, color=WHITE, scale=0.47):
                nonlocal y
                cv2.putText(panel, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1,
                            cv2.LINE_AA)
                y += 19

            put("CAMERA CALIBRATION", CYAN, 0.6)
            if frozen:
                put("CAMERA FROZEN - clicks ignored", RED)
            else:
                put("MOVING" if moving else "still: click the mark", YELLOW if moving else GREEN)
            if reply is None:
                put(motor.error or "motor service not answering", RED)
            for i, n in enumerate(JOINT_NAMES):
                put(f"{'>' if i == sel else ' '} {n:5s} {st['pos'][i]:+7.1f} -> {goal[i]:+7.1f}",
                    WHITE if i == sel else GREY)
            put(f"step {STEPS[step_i]:g} deg   clicks {len(clicks)}" + ("" if saved else " *"))
            y += 4
            if fit is not None:
                col = GREEN if fit.rms_px <= GOOD_RMS_PX else YELLOW
                put(f"fit error {fit.rms_px:.1f} px " + ("(good)" if col == GREEN else "(check)"), col)
                for i in fit.use:
                    put(f"  {JOINT_NAMES[i]}: {fit.J[0, i]:+.2f}, {fit.J[1, i]:+.2f} px/deg", GREY)
                put("yellow circle should sit on the mark", GREY)
            else:
                for chunk in (fit_msg[i:i + 40] for i in range(0, len(fit_msg), 40)):
                    put(chunk, YELLOW)
            y += 4
            for line in ("1-4 joint  a/d jog  w/s step", "space stop  h home",
                         "click = the mark is here", "u undo  c clear(x2)  S save  q quit"):
                put(line, GREY, 0.43)
            y = h - 28
            for chunk in (msg[i:i + 40] for i in range(0, min(len(msg), 80), 40)):
                put(chunk, YELLOW, 0.43)
            cv2.imshow(WIN, np.hstack([v, panel]))
    except ConnectionError as e:
        print(f"camera stream ended: {e}")
    finally:
        motor.hold()
        motor.close()
        cam.close()
        cv2.destroyAllWindows()
    print(f"{len(clicks)} clicks, {'saved' if saved else 'NOT saved'}. The arm holds where it is.")
    return 0


if __name__ == "__main__":
    sys.exit(main())

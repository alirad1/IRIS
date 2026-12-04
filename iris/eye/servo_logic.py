"""Camera on the arm: move the joints so the hand stays at the aim pixel.

Pure logic, unit tested in simulation. Pieces:
  * Jacobian J (2 x 4, pixels per degree): column i = how the picture moves when
    joint i turns +1 degree. fit_jacobian computes it from clicks on a fixed mark
    taken at different arm poses (tools/eye_calibrate).
  * EyeServo: hand pixel -> joint goal. Each frame it solves "which small joint
    move brings the hand to the aim pixel" (damped least squares on J), scales
    it by a gain, and adds it to the joint angles AT THE TIME THE FRAME WAS
    TAKEN (camera latency compensation, so it doesn't overshoot). A deadband
    with hysteresis keeps it still once the hand is centred. Hand lost: hold.
The motor service adds its own speed/accel limits on top.
"""
from __future__ import annotations

import json
import math
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import numpy as np

from iris.config import JOINT_NAMES, REPO_ROOT

DEFAULT_EYE_PATH = REPO_ROOT / "config" / "eye.json"


# ---- manual calibration: fit J from clicks on a fixed mark -------------------

MIN_JOINT_RANGE_DEG = 3.0


@dataclass
class Fit:
    J: np.ndarray            # 2 x 4 px per degree (0 for joints not varied)
    use: List[int]           # joints that were varied enough to measure
    p0: np.ndarray           # where the mark appears at pose q_ref
    q_ref: np.ndarray        # mean pose of the clicks
    rms_px: float            # how far the clicks are from the fitted model
    resid_px: List[float]    # per click

    def predict(self, pose: Sequence[float]) -> Tuple[float, float]:
        """Where the mark should appear in the picture with the arm at `pose`."""
        p = self.p0 + self.J @ (np.asarray(pose, dtype=float) - self.q_ref)
        return float(p[0]), float(p[1])


def fit_jacobian(clicks: Sequence[Tuple[Sequence[float], Sequence[float]]]) -> Fit:
    """clicks: (pixel of the mark, arm pose when clicked). The mark must not move.

    Model: pixel = p0 + J (pose - q_ref), solved by least squares per image axis.
    Raises ValueError with a plain reason when there isn't enough to fit yet."""
    if len(clicks) < 3:
        raise ValueError("click the mark at least 3 times, from different arm poses")
    P = np.array([c[0] for c in clicks], dtype=float)
    Q = np.array([c[1] for c in clicks], dtype=float)
    ranges = Q.max(axis=0) - Q.min(axis=0)
    use = [i for i in range(Q.shape[1]) if ranges[i] >= MIN_JOINT_RANGE_DEG]
    if len(use) < 2:
        raise ValueError(f"vary at least 2 joints by {MIN_JOINT_RANGE_DEG:g}+ deg between clicks")
    k = len(use)
    if len(clicks) < k + 3:
        raise ValueError(f"need at least {k + 3} clicks for {k} joints ({len(clicks)} so far)")
    q_ref = Q.mean(axis=0)
    A = np.hstack([np.ones((len(clicks), 1)), Q[:, use] - q_ref[use]])
    if np.linalg.matrix_rank(A) < k + 1:
        raise ValueError("the joints were always moved together; vary them separately")
    sol, *_ = np.linalg.lstsq(A, P, rcond=None)            # (1+k) x 2
    J = np.zeros((2, Q.shape[1]))
    J[:, use] = sol[1:].T
    s = np.linalg.svd(J[:, use], compute_uv=False)
    if s[0] < 0.5 or s[-1] < 0.25 * s[0]:
        raise ValueError("these joints all move the picture the same way, so they can't "
                         "steer both left/right and up/down; vary another joint")
    resid = np.hypot(*(P - A @ sol).T)
    return Fit(J, use, sol[0], q_ref, float(np.sqrt(np.mean(resid ** 2))), resid.tolist())


# ---- the calibration file ---------------------------------------------------

@dataclass
class EyeModel:
    J: np.ndarray                 # 2 x 4, px per degree
    use: List[int]                # joint indices used for steering
    aim_px: Tuple[float, float]   # where the light points in the picture
    image_size: Tuple[int, int]
    config: str = ""

    def save(self, path: Path = DEFAULT_EYE_PATH, extra: Optional[dict] = None) -> None:
        data = {
            "config": self.config,
            "saved": time.strftime("%Y-%m-%d %H:%M:%S"),
            "image_size": list(self.image_size),
            "aim_px": [round(self.aim_px[0], 1), round(self.aim_px[1], 1)],
            "use": [JOINT_NAMES[i] for i in self.use],
            "px_per_deg": {JOINT_NAMES[i]: [round(float(self.J[0, i]), 3),
                                            round(float(self.J[1, i]), 3)] for i in range(4)},
        }
        if extra:
            data.update(extra)
        tmp = Path(str(path) + ".tmp")
        tmp.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        tmp.replace(path)

    @staticmethod
    def load(path: Path = DEFAULT_EYE_PATH, expect_config: Optional[str] = None) -> "EyeModel":
        if not Path(path).exists():
            raise ValueError(f"{path} doesn't exist yet. Run the calibration first:\n"
                             "  .venv\\Scripts\\python -m iris.tools.eye_calibrate")
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        if expect_config is not None and d.get("config") != expect_config:
            raise ValueError("eye.json was measured with different servo settings "
                             "(channels/trims/invert changed). Run eye_calibrate again.")
        J = np.array([[d["px_per_deg"][n][0] for n in JOINT_NAMES],
                      [d["px_per_deg"][n][1] for n in JOINT_NAMES]], dtype=float)
        return EyeModel(J, [JOINT_NAMES.index(n) for n in d["use"]],
                        tuple(d["aim_px"]), tuple(d["image_size"]), d.get("config", ""))


def solve_step(J: np.ndarray, use: Sequence[int], err_px: Sequence[float],
               damping: float = 0.05, weights: Optional[Sequence[float]] = None) -> np.ndarray:
    """Joint move (degrees, all 4) that moves the picture by -err_px, using only
    the joints in `use`. Weighted, damped least squares: a joint with a higher
    weight is "more expensive" and does less of the work when another joint can
    do the same thing; damping keeps a weak joint from getting a huge command."""
    use = list(use)
    Ju = J[:, use]
    w = np.ones(len(use)) if weights is None else np.asarray([weights[i] for i in use], float)
    Winv = np.diag(1.0 / w)
    JWJ = Ju @ Winv @ Ju.T
    lam2 = damping * max(float(np.trace(JWJ)) / 2.0, 1e-9)
    dq_u = Winv @ Ju.T @ np.linalg.solve(JWJ + lam2 * np.eye(2), -np.asarray(err_px, dtype=float))
    dq = np.zeros(J.shape[1])
    dq[list(use)] = dq_u
    return dq


# ---- the controller ---------------------------------------------------------

class PosHistory:
    """Joint positions over time, to look up where the arm was when a frame was taken."""

    def __init__(self, keep_s: float = 3.0) -> None:
        self.keep_s = keep_s
        self.buf: deque = deque()

    def add(self, t: float, pos: Sequence[float]) -> None:
        self.buf.append((t, list(pos)))
        while self.buf and t - self.buf[0][0] > self.keep_s:
            self.buf.popleft()

    def at(self, t: float) -> Optional[List[float]]:
        if not self.buf:
            return None
        best = self.buf[0][1]
        for tt, p in self.buf:
            if tt <= t:
                best = p
            else:
                break
        return list(best)


@dataclass
class EyeDecision:
    kind: str                         # "target", "hold" or "none"
    targets: Optional[List[float]] = None
    err_px: Optional[Tuple[float, float]] = None
    state: str = ""                   # TRACKING / CENTERED / AT LIMIT / LOST / PAUSED


class EyeServo:
    def __init__(self, model: EyeModel, limits: Sequence[Tuple[float, float]],
                 start_pos: Sequence[float], gain: float = 0.7,
                 inner_px: float = 12.0, outer_px: float = 35.0,
                 latency_s: float = 0.15, max_step_deg: float = 10.0,
                 lost_grace_s: float = 0.4, use: Optional[Sequence[int]] = None,
                 weights: Optional[Sequence[float]] = None,
                 fixed: Optional[dict] = None) -> None:
        """use: joints to steer with (default: the calibrated ones). weights: per
        joint (4 values), higher = used less. fixed: {joint index: angle} for
        joints that never steer and are always held at that angle (e.g. home)."""
        self.m = model
        self.use = list(model.use if use is None else use)
        self.weights = None if weights is None else list(weights)
        self.fixed = dict(fixed or {})
        self.limits = list(limits)
        self.gain = gain
        self.inner_px, self.outer_px = inner_px, outer_px
        self.latency_s = latency_s
        self.max_step_deg = max_step_deg
        self.lost_grace_s = lost_grace_s
        self.goal = self._pin(list(start_pos))
        self.correcting = False
        self.last_seen: Optional[float] = None
        self.holding = True
        self.paused = False
        self.at_limit = False

    def _pin(self, goal: List[float]) -> List[float]:
        for i, v in self.fixed.items():
            goal[i] = v
        return goal

    def pause(self, paused: bool, pos: Optional[Sequence[float]] = None) -> EyeDecision:
        self.paused = paused
        if paused:
            self.holding, self.correcting = True, False
            return EyeDecision("hold", state="PAUSED")
        if pos is not None:
            self.goal = self._pin(list(pos))
        return EyeDecision("none", state="LOST")

    def update(self, hand_px: Optional[Sequence[float]], t_frame: float,
               history: PosHistory) -> EyeDecision:
        if self.paused:
            return EyeDecision("none", state="PAUSED")
        if hand_px is None:
            if not self.holding and self.last_seen is not None \
                    and t_frame - self.last_seen <= self.lost_grace_s:
                return EyeDecision("target", list(self.goal), None, "TRACKING")
            if not self.holding:
                self.holding, self.correcting = True, False
                return EyeDecision("hold", state="LOST")
            return EyeDecision("none", state="LOST")

        if self.holding:
            # Resume from wherever the arm actually is now.
            now_pos = history.at(float("inf"))
            if now_pos is not None:
                self.goal = self._pin(now_pos)
            self.holding = False
        self.last_seen = t_frame
        ex, ey = hand_px[0] - self.m.aim_px[0], hand_px[1] - self.m.aim_px[1]
        dist = math.hypot(ex, ey)
        if self.correcting and dist < self.inner_px:
            self.correcting = False
        elif not self.correcting and dist > self.outer_px:
            self.correcting = True

        if self.correcting:
            q_frame = history.at(t_frame - self.latency_s) or self.goal
            dq = self.gain * solve_step(self.m.J, self.use, (ex, ey), weights=self.weights)
            n = float(np.max(np.abs(dq))) if dq.size else 0.0
            if n > self.max_step_deg:
                dq *= self.max_step_deg / n
            goal = list(self.goal)
            self.at_limit = False
            for i in self.use:
                g = q_frame[i] + dq[i]
                lo, hi = self.limits[i]
                if g < lo or g > hi:
                    self.at_limit = True
                goal[i] = min(max(g, lo), hi)
            self.goal = goal
            state = "AT LIMIT" if self.at_limit else "TRACKING"
        else:
            state = "CENTERED"
        return EyeDecision("target", list(self.goal), (ex, ey), state)

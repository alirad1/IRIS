"""Camera-on-arm controller, simulated end to end with the real motion limits."""
from __future__ import annotations

import math
import tempfile
import unittest
from collections import deque
from pathlib import Path

import numpy as np

from iris.eye.servo_logic import (EyeModel, EyeServo, PosHistory, fit_jacobian,
                                  solve_step)
from iris.vision.filters import OneEuro
from iris.motor.core import MotionController
from tests.helpers import wide_cfg

AIM = (320.0, 240.0)
# True picture motion per degree for j0, pair, j3, j4 (j3 only rolls the image).
J_TRUE = np.array([[6.0, -1.0, 0.0, 5.0],
                   [1.0, 7.0, 0.0, -4.0]])


def rot(J, deg):
    a = math.radians(deg)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    return R @ J


def simulate(J_est, hand_start=(470.0, 330.0), seconds=10.0, fps=17.0, latency=0.15,
             hand_motion=None, use=(0, 1, 3)):
    """Returns the pixel error over time and the final controller state."""
    cfg = wide_cfg(speed=10.0, accel=40.0)
    ctl = MotionController(cfg)
    ctl.reset_to_home(0.0)
    model = EyeModel(np.array(J_est, dtype=float), list(use), AIM, (640, 480))
    servo = EyeServo(model, ctl.limits, ctl.pos, latency_s=latency)
    hist = PosHistory()
    q0 = list(ctl.pos)
    e0 = np.array(hand_start) - np.array(AIM)

    def hand_px(t, q):
        world = e0 + (hand_motion(t) if hand_motion else 0)
        return np.array(AIM) + world + J_TRUE @ (np.array(q) - np.array(q0))

    dt = 0.02
    t, next_cap = 0.0, 0.0
    pending = deque()          # frames in flight: (deliver_time, hand pixel at capture)
    errs, states = [], []
    while t < seconds:
        t += dt
        ctl.step(t)
        hist.add(t, ctl.pos)
        if t >= next_cap:
            pending.append((t + latency, hand_px(t, ctl.pos)))
            next_cap += 1.0 / fps
        while pending and pending[0][0] <= t:
            _, px = pending.popleft()
            d = servo.update(tuple(px), t, hist)
            states.append(d.state)
            if d.kind == "target":
                ctl.set_target(d.targets, t)
            elif d.kind == "hold":
                ctl.hold()
        errs.append(hand_px(t, ctl.pos) - np.array(AIM))
    return np.array(errs), states, ctl


class Convergence(unittest.TestCase):
    def check(self, J_est, label):
        errs, states, ctl = simulate(J_est)
        final = np.hypot(*errs[-1])
        self.assertLess(final, 35.0, f"{label}: did not centre (final error {final:.1f} px)")
        # No oscillation: projected on the starting error direction, the error
        # may cross zero at most once and never swing back past the deadband.
        d0 = errs[0] / np.linalg.norm(errs[0])
        proj = errs @ d0
        self.assertGreater(proj.min(), -35.0, f"{label}: overshot by {-proj.min():.1f} px")
        crossings = np.sum(np.diff(np.sign(proj[np.abs(proj) > 12])) != 0)
        self.assertLessEqual(crossings, 1, f"{label}: oscillated ({crossings} crossings)")
        # The joint the picture can't see (j3) is never moved.
        self.assertEqual(ctl.pos[2], 0.0)
        return errs

    def test_exact_calibration(self):
        self.check(J_TRUE, "exact")

    def test_calibration_too_small(self):
        self.check(J_TRUE * 0.6, "J x0.6")

    def test_calibration_too_big(self):
        self.check(J_TRUE * 1.5, "J x1.5")

    def test_calibration_rotated(self):
        self.check(rot(J_TRUE, 15), "rotated 15 deg")

    def test_stays_still_once_centred(self):
        errs, states, ctl = simulate(J_TRUE, seconds=12)
        self.assertEqual(states[-1], "CENTERED")
        # Last 3 s: no motion at all.
        self.assertLess(np.ptp(errs[-150:, 0]) + np.ptp(errs[-150:, 1]), 1e-6)

    def test_follows_a_slow_moving_hand(self):
        move = lambda t: np.array([30.0 * math.sin(t / 2.0), 20.0 * math.sin(t / 3.0)])
        errs, states, _ = simulate(J_TRUE, hand_start=AIM, seconds=20, hand_motion=move)
        self.assertLess(np.max(np.hypot(errs[:, 0], errs[:, 1])), 60.0)


class Freeze(unittest.TestCase):
    def test_identical_frames_are_flagged_live_ones_are_not(self):
        from iris.vision.sources import FreezeDetector
        rng = np.random.default_rng(0)
        f = FreezeDetector(after_s=0.7)
        live = [f.update(rng.integers(0, 255, (480, 640, 3), dtype=np.uint8), i / 17) for i in range(40)]
        self.assertFalse(any(live))
        still = rng.integers(0, 255, (480, 640, 3), dtype=np.uint8)
        frozen = [f.update(still.copy(), 3 + i / 17) for i in range(20)]
        self.assertFalse(frozen[5])        # 0.3 s: not yet
        self.assertTrue(frozen[-1])        # > 0.7 s identical: frozen
        self.assertFalse(f.update(rng.integers(0, 255, (480, 640, 3), dtype=np.uint8), 5.0))

    def test_frozen_picture_makes_follow_hold(self):
        # eye_follow passes no hand while frozen; the servo must brake and hold.
        hist = PosHistory()
        hist.add(0.0, [0, 0, 0, 0])
        s = EyeServo(EyeModel(J_TRUE, [0, 1, 3], AIM, (640, 480)), [(-90, 90)] * 4, [0, 0, 0, 0])
        self.assertEqual(s.update((500, 300), 0.0, hist).kind, "target")
        self.assertEqual(s.update(None, 1.0, hist).kind, "hold")


class JointChoice(unittest.TestCase):
    # Ali's measured calibration (2026-12-04): pair and j4 both move the picture
    # up/down, j3 is the strong left/right joint, j0 a weak left/right one.
    J_ALI = np.array([[1.626, 0.132, -4.358, -0.215],
                      [-0.128, -4.784, 0.43, -4.123]])

    def test_weight_shifts_work_from_j4_to_pair(self):
        even = solve_step(self.J_ALI, [0, 1, 3], (0.0, 60.0))
        heavy = solve_step(self.J_ALI, [0, 1, 3], (0.0, 60.0), weights=[1, 1, 1, 3])
        self.assertLess(abs(heavy[3]), abs(even[3]) / 2)   # j4 does much less
        self.assertGreater(abs(heavy[1]), abs(even[1]))    # pair picks it up
        np.testing.assert_allclose(self.J_ALI @ heavy, [0, -60], atol=6)  # same result

    def test_fixed_joint_is_held(self):
        hist = PosHistory()
        hist.add(0.0, [10, 5, 68.7, -100])
        s = EyeServo(EyeModel(self.J_ALI, [0, 1, 2, 3], AIM, (640, 480)),
                     [(-130, 130)] * 4, [10, 5, 68.7, -100], use=[0, 1, 3],
                     weights=[1, 1, 1, 3], fixed={2: 0.0})
        self.assertEqual(s.goal[2], 0.0)                   # j3 sent home from the start
        d = s.update((520, 400), 0.0, hist)
        self.assertEqual(d.targets[2], 0.0)
        s.pause(True)
        s.pause(False, [12, 6, 50, -101])
        self.assertEqual(s.goal[2], 0.0)                   # still held after resume

    def test_centres_with_real_numbers_without_j3(self):
        global J_TRUE
        saved = J_TRUE
        J_TRUE = self.J_ALI
        try:
            errs, states, ctl = simulate(self.J_ALI, use=(0, 1, 3))
        finally:
            J_TRUE = saved
        e = np.hypot(errs[:, 0], errs[:, 1])
        self.assertLess(e[-1], 35.0)
        d0 = errs[0] / np.linalg.norm(errs[0])
        self.assertGreater((errs @ d0).min(), -35.0)       # no big overshoot


class Pieces(unittest.TestCase):
    def test_solve_step_moves_picture_by_minus_error(self):
        dq = solve_step(J_TRUE, [0, 1, 3], (60.0, -30.0), damping=1e-6)
        np.testing.assert_allclose(J_TRUE @ dq, [-60.0, 30.0], atol=1e-3)
        self.assertEqual(dq[2], 0.0)

    def test_lost_hand_grace_then_hold_then_resume(self):
        hist = PosHistory()
        hist.add(0.0, [0, 0, 0, 0])
        s = EyeServo(EyeModel(J_TRUE, [0, 1, 3], AIM, (640, 480)),
                     [(-90, 90)] * 4, [0, 0, 0, 0])
        self.assertEqual(s.update((500, 300), 0.0, hist).kind, "target")
        self.assertEqual(s.update(None, 0.2, hist).kind, "target")
        self.assertEqual(s.update(None, 0.6, hist).kind, "hold")
        self.assertEqual(s.update(None, 0.7, hist).kind, "none")
        hist.add(0.8, [3, 1, 0, 2])
        d = s.update((330, 245), 0.8, hist)   # back, already near the centre
        self.assertEqual(d.kind, "target")
        self.assertEqual(d.targets, [3, 1, 0, 2])  # resumes from where the arm is

    def test_limits_respected(self):
        hist = PosHistory()
        hist.add(0.0, [0, 0, 0, 0])
        s = EyeServo(EyeModel(J_TRUE, [0, 1, 3], AIM, (640, 480)),
                     [(-1, 1)] * 4, [0, 0, 0, 0])
        d = s.update((640, 480), 0.0, hist)
        self.assertEqual(d.state, "AT LIMIT")
        self.assertTrue(all(-1 <= x <= 1 for x in d.targets))

    def test_still_hand_jitter_is_smoothed(self):
        f = OneEuro()
        rng = np.random.default_rng(2)
        out = [f((300 + rng.normal(0, 3), 200 + rng.normal(0, 3)), i / 30) for i in range(300)]
        self.assertLess(max(math.hypot(a[0] - 300, a[1] - 200) for a in out[100:]), 3.0)


def clicks_for(J, poses, mark=(300.0, 220.0), noise=0.0, seed=0):
    """Simulated clicks on a fixed mark: where it appears at each pose."""
    rng = np.random.default_rng(seed)
    q0 = np.array(poses[0], dtype=float)
    return [(tuple(np.array(mark) + J @ (np.array(q) - q0) + rng.normal(0, noise, 2)), list(q))
            for q in poses]


POSES = [[0, 0, 0, 0], [6, 0, 0, 0], [-6, 0, 0, 0], [0, 6, 0, 0], [0, -6, 0, 0],
         [0, 0, 0, 6], [0, 0, 0, -6], [5, 5, 0, -5], [-5, 4, 0, 5], [4, -5, 0, 4]]


class ManualFit(unittest.TestCase):
    def test_recovers_J_exactly(self):
        fit = fit_jacobian(clicks_for(J_TRUE, POSES))
        np.testing.assert_allclose(fit.J, J_TRUE, atol=1e-9)
        self.assertEqual(fit.use, [0, 1, 3])          # j3 never varied -> not used
        self.assertLess(fit.rms_px, 1e-6)
        x, y = fit.predict([6, 0, 0, 0])
        self.assertAlmostEqual(x, 300 + 36)
        self.assertAlmostEqual(y, 220 + 6)

    def test_click_noise_shows_in_error_but_fit_is_close(self):
        fit = fit_jacobian(clicks_for(J_TRUE, POSES, noise=2.0))
        self.assertLess(np.max(np.abs(fit.J - J_TRUE)), 0.6)
        self.assertGreater(fit.rms_px, 0.5)
        self.assertLess(fit.rms_px, 4.0)

    def test_a_misclick_is_visible(self):
        c = clicks_for(J_TRUE, POSES)
        c[4] = ((c[4][0][0] + 60, c[4][0][1]), c[4][1])   # clicked the wrong thing
        self.assertGreater(fit_jacobian(c).rms_px, 10.0)

    def test_tells_you_what_is_missing(self):
        with self.assertRaisesRegex(ValueError, "at least 3"):
            fit_jacobian(clicks_for(J_TRUE, POSES[:2]))
        with self.assertRaisesRegex(ValueError, "vary at least 2 joints"):
            fit_jacobian(clicks_for(J_TRUE, [[0, 0, 0, 0], [6, 0, 0, 0], [-6, 0, 0, 0], [3, 0, 0, 0]]))
        together = [[0, 0, 0, 0], [5, 5, 0, 0], [-5, -5, 0, 0], [3, 3, 0, 0], [-2, -2, 0, 0]]
        with self.assertRaisesRegex(ValueError, "together"):
            fit_jacobian(clicks_for(J_TRUE, together))
        parallel = np.array([[5.0, 10.0, 0, 0], [1.0, 2.0, 0, 0]])
        with self.assertRaisesRegex(ValueError, "same way"):
            fit_jacobian(clicks_for(parallel, POSES[:5]))

    def test_model_save_load(self):
        m = EyeModel(J_TRUE, [0, 1, 3], AIM, (640, 480), "abc")
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "eye.json"
            m.save(p)
            m2 = EyeModel.load(p, expect_config="abc")
            np.testing.assert_allclose(m2.J, J_TRUE)
            self.assertEqual(m2.use, [0, 1, 3])
            with self.assertRaises(ValueError):
                EyeModel.load(p, expect_config="other")


if __name__ == "__main__":
    unittest.main()

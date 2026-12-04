# IRIS: autonomous surgical light arm

A robot arm that aims a (future) surgical light at the surgeon's hand. A USB camera on the end of the arm sees the hand; follow mode moves the joints to keep the hand in the middle of the picture. Motion must be smooth and slow: no jitter, oscillation, overshoot, or sudden moves.

The user is Ali. The project is finished for the school demo on 2026-12-05 (state below). The README has the exact run commands, a demo-day checklist and a plain-words "How it works".

## Hardware

- Raspberry Pi 5 (8 GB). User: `prestonnguyen`. IP: ask me (I get it with `hostname -I` on the Pi; it changes often). When it changes, update `HostName` under `Host iris-pi` in `~/.ssh/config` on the PC. Every tool and script reads it from there. SSH key login is set up (`~/.ssh/iris_pi`). Code goes in the GitHub repo https://github.com/alirad1/IRIS (**public**).
- Existing Pi venv with Picamera2, OpenCV, I2C and Adafruit libs: `/home/prestonnguyen/iris-servo-venv`. Use it, and don't create a new venv. Ali said (2026-12-04) it's fine to add packages to it (e.g. MediaPipe), carefully.
- Camera: Arducam 5MP OV5648 USB camera (UVC, 95° H, IR-cut), 640x480 MJPG, on `/dev/video0`. It's taped/mounted on the black U bracket at the end of the arm (on j3, below j4), so it MOVES with the arm. Quirks:
  - It runs at about 17 fps in normal room light and up to 30 with more light.
  - Leave exposure on auto. Turning off `exposure_dynamic_framerate` or using manual exposure gives a black picture.
  - The OpenCV reader once froze and kept resending one old frame. The streamer now reopens the camera when frames stay identical for 1 s, and the PC tools treat a frozen picture as "no hand" (hold).
  - The old CSI camera fixed at the top of the stand was removed, because the arm blocked its view.
- PCA9685 at I2C 0x40, 50 Hz. Five 270° servos, 500–2500 µs, Adafruit `Servo` with `actuation_range=270` (135 = centre). The servos run on a separate 6V supply.
- No light is attached yet.
- j3's servo is unreliable ("the crappy motor": twitches sometimes when the pair moves). Ali won't fix it now, so follow mode holds j3 at home and doesn't steer with it.

## Channels and limits

| Logical joint | PCA9685 channel(s) | Limits (config/iris.json) | Home |
|---|---|---|---|
| `j0` (top) | CH0 | −73.5 … +131.5 | +40 |
| `pair` | CH1 and CH2, mirrored, `invert: true` | −29.6 … +59.9 | +12.8 |
| `j3` | CH3 | −92 … +92 | 0 |
| `j4` (bottom) | CH4 | −123.5 … −89.7 | −106.5 |

- The channels were verified on hardware on 2026-11-21.
- Ali calibrated the limits himself on 2026-12-04 with the Pi calibration tool. They sit 3° inside the ends he marked.
- `pair` invert (Ali's request): positive points away from the stand, so in practice CH1 = 135 − pair and CH2 = 135 + pair. Invert flips the whole joint; the two servos stay mirrored either way.
- Joint axes, in a frame on the bottom disk (b1 out of the disk, b2 up, b3 = b1 × b2): `j3` rotates about b1 and `j4` about b3. Direction names aren't needed, because the camera calibration is empirical.

The pair rule is the most important rule in this project. CH1 and CH2 are one joint. No function, CLI, config, or network message may ever command CH1 or CH2 separately. If they get different commands, the arm breaks.

## Architecture (as built)

- **Pi, `iris.motor.service`:** the ONLY thing that touches the PCA9685. It takes UDP 5005 JSON: `target [j0,pair,j3,j4]`, `status`, and `hold` (brake now). It enforces everything itself:
  - It clamps to the config limits.
  - Speed 10 deg/s and accel 40 deg/s², with no overshoot.
  - It holds if no command arrives for 0.5 s.
  - It snaps to home at start (after a 3 s countdown) and releases PWM on exit, so the servos go limp.
  - `--calibrate` mode, used by `iris.tools.calibrate`, uses the physical servo range at 15 deg/s and never lets the target get more than 3° ahead of the joint.
  - It reports a config fingerprint, so tools refuse to work with a service running different servo settings.
- **Pi, `iris.camera.streamer`:** the camera as JPEG over TCP 5006 (4-byte big-endian length + JPEG). `camera.source` must be `usb` (CSI support was removed with the CSI camera). A new viewer takes over from the old one.
- **Pi, `scripts/run_pi.sh`:** starts the streamer if it isn't running, then the motor service in normal mode, with a log tail. Ctrl+C stops the motors. It refuses, with instructions, if a calibration-mode service is still running.
- **Pi, `iris.tools.calibrate`:** joint limits and home, run by Ali in the Pi Connect shell. It starts its own calibrate-mode service. Keys: `n`/`x` jump to the saved min/max, `[`/`]` mark ends, `z` sets home, `S` saves, `q` quits. Marks are kept in `config/calibration_session.json`. If the shell drops, re-running the tool reconnects without snapping. Ctrl+S flow control is disabled in it (it froze the shell once).
- **PC, `iris.tools.eye_calibrate`:** manual camera calibration. Click a fixed mark on the table from about 10 arm poses; least squares fits a 2×4 px/deg Jacobian. It shows the fit error and a live yellow "predicted mark" circle, and saves `config/eye.json`.
  - The current calibration (48 clicks, 2026-12-04) has a fit error of **27.8 px**, which is high. It included j3 moves and possibly some frozen frames. Recommended: redo it without moving j3, with moderate moves, until the error is under 8 px.
- **Laptop/PC, `iris.tools.eye_follow`:** follow mode. MediaPipe hand → one-euro filter → weighted damped least squares on the Jacobian. It compensates for camera lag (0.15 s) by using the joint positions from when the frame was taken.
  - Deadband hysteresis: it starts correcting at 35 px and stops at 12 px.
  - Defaults: steer with `--joints j0,pair,j4`, j3 moved to home and held, `--weights j4=3` (pair does most of the up/down).
  - Hand lost or camera frozen: brake and hold.
  - It starts OFF (hand drawn, arm holds) until space; `--start-on` skips that. Keys: space on/off, `h` off + home, `q` quits. No fullscreen key (it stretched on Windows and left a gap on the Mac); the window resizes/maximizes keeping its aspect ratio.
  - The window is resizable and drawn at 2x (`draw_overlay`) so it reads on a projector.
  - Ali tested it on 2026-12-04: "looks good".
- **PC, `iris.tools.track_view`:** just the camera view with hand tracking.
- PC tools take joint limits from the running motor service (the Pi is the source of truth).
- `scripts/deploy.ps1` copies the code to `~/IRIS` with tar + scp. It refuses if the Pi's `config/iris.json` differs from the PC's; use `scripts/pull_config.ps1` first (after Ali calibrates on the Pi), or `-Force` only after checking the Pi copy matches the last commit.
- Tests: `python -m unittest` (fake PCA9685, plus a simulation of the camera-on-arm loop with the real motion limits). They run on the PC and on the Pi.

## Demo setup (decided 2026-12-04)

- Follow mode runs on Ali's **Mac laptop** (Apple Silicon, Python 3.13, cloned from GitHub), which is also the live viewer. The Pi runs only the streamer and the motor service, as before. Nothing new was installed on the Pi.
- Network: school Wi-Fi, laptop uses `--host <IP>` with the IP from `hostname -I` in Pi Connect. Backup: Ali's phone hotspot, to be saved on the Pi as the `phone` NetworkManager connection (README, Setup).
- The hand model is committed in `models/` so a clone runs without downloads.

## Ideas parked after the demo

1. Run follow mode on the Pi (mediapipe 1.2.3 has an aarch64 wheel for the Pi venv's Python 3.13; it pulls `opencv-contrib-python`, which can clash with the venv's cv2).
2. A physical on/off button + LED, autostart with systemd, a local web page with the live view.
3. A stable address: Pi hotspot or Tailscale. A GitHub showcase page (needs an https tunnel).
4. Camera recalibration (above).

## Working with Ali

- He drives the Pi through the **Raspberry Pi Connect remote shell** in the browser. Give exact, paste-able, numbered steps. He prefers running tools himself and keeping chat (tokens) short.
- He wants to make the decisions: explain options plainly, recommend one, then do it.
- The repo is public: never `git add -A` blindly. Check `git status` for untracked files; `poster/` is personal and ignored. Commit messages are in his voice, with no AI attribution.
- Starting background processes on the Pi over SSH from Windows hangs unless they're fully detached: `setsid -f cmd > log 2>&1 < /dev/null`, and `ssh -n`.

## Safety rules for you (Claude)

- Never run anything that moves a servo without me saying I'm watching and ready, in that same message.
- Never raise limits except by writing values I confirmed out loud.
- Moves during calibration: max 2-3 degrees per step, slow speed. (Ali's own calibration tool may go faster, at his request.)
- If anything fails on the Pi, stop and tell me. Don't retry motor commands in a loop.

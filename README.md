# IRIS

Robot arm that aims a (future) surgical light at the surgeon's hand. A USB camera on the end of the arm sees the hand. The PC finds the hand with MediaPipe and steers the joints to keep it in the middle of the picture. The Pi drives 5 servos through a PCA9685 and streams the camera.

```
PC                                             Pi 5
iris.tools.eye_follow     <-- TCP 5006 ----    iris.camera.streamer   (USB camera, 640x480 JPEG)
iris.tools.eye_calibrate  --- UDP 5005 --->    iris.motor.service     (only thing that touches the PCA9685)
iris.tools.track_view
```

## Safety model

- **Pair rule.** CH1 and CH2 are one logical joint, `pair`, and always get mirror-image angles. The signs are in code (`iris/motor/core.py`); config can only flip the whole joint (`invert`). Every PWM write covers all 5 channels, and no API, CLI or network message can name a channel.
- The motor service accepts only `[j0, pair, j3, j4]` and enforces everything itself:
  - It clamps to the config limits.
  - It limits speed (10 deg/s) and acceleration (40 deg/s²), with no overshoot.
  - If no valid target arrives for 0.5 s, it brakes and holds. A `hold` command brakes at once.
  - On exit, it turns all PWM off.
- **On startup the servos snap to `home`.** Hobby servos have no position feedback, so put the arm near home first. The service counts down 3 s.
- **When the service stops, the servos go limp.** Support the arm.

## Joints (`config/iris.json`)

| Joint | Channel(s) | Limits | Home |
|---|---|---|---|
| `j0` (top) | CH0 | −56.5 … +84.7 | +40 |
| `pair` | CH1, CH2 mirrored (`invert`: + points away from the stand) | −29.6 … +59.9 | +12.8 |
| `j3` | CH3, rotates about b1 (out from the bottom disk) | −135 … +135 | 0 |
| `j4` (bottom) | CH4, rotates about b3 = b1 × b2 | −129.4 … +57.1 | −106.5 |

Limits are kept 3° inside the ends marked during calibration. The config is validated on load, and hard caps in `iris/config.py` stop the speed, timeout and calibration step from being loosened.

**Camera.** `camera.source` is `"usb"` (the Arducam 5MP OV5648, 95°, on `/dev/video0`) or `"csi"` (ribbon camera). The Arducam runs at about 17 fps in a normal room and up to 30 fps with more light. Keep its exposure on auto: its manual exposure gives a black picture.

## Running it

**1. Pi** (Pi Connect shell). This starts the camera streamer and the motor service. **The servos snap to home**, so place the arm first. Ctrl+C stops the motors, and they go limp.
```bash
bash ~/IRIS/scripts/run_pi.sh
```

**2. Calibrate the camera** (PC, once, and again if the camera moves).
```powershell
.venv\Scripts\python -m iris.tools.eye_calibrate
```
- Put a small mark that won't move on the table (tape, a coin).
- Click it, jog the arm (`1`–`4` pick a joint, `a`/`d` jog, `w`/`s` step size), and click it again. Do this about 10 times, varying each joint it should steer with.
- The panel shows the fit error; under 8 px is good.
- The yellow circle is where it predicts the mark is. Jog around: it should stay on the mark.
- `S` saves `config/eye.json`. `u` undoes, `c` (twice) clears, `q` quits.

**3. Follow** (PC). Use `--preview` first, which moves nothing:
```powershell
.venv\Scripts\python -m iris.tools.eye_follow --preview
.venv\Scripts\python -m iris.tools.eye_follow
```
It moves the joints so your hand sits on the cross in the middle of the picture. The status line shows:
- TRACKING: moving to bring your hand to the cross.
- CENTERED: close enough, holding still.
- AT LIMIT: a joint is at its end.
- LOST: no hand, holding.
- PAUSED.

`space` pauses, and `q` quits with the arm holding. To tune: `--gain` (default 0.7; lower is gentler) and `--deadband` (default 35 px, how far off before it corrects).

**Just look through the camera** (PC): `.venv\Scripts\python -m iris.tools.track_view`.

## Joint limits and home (Pi shell)

```bash
cd ~/IRIS && ~/iris-servo-venv/bin/python -m iris.tools.calibrate
```
Type `go`; the servos snap to home. Then:
- `1`–`4` pick a joint.
- `a`/`d` jog it (smoothly, never more than 3° ahead of the joint, at 5 deg/s).
- `w`/`s` change the step size.
- `[` and `]` mark the two ends.
- `z` sets home.
- `h` goes home.
- `S` saves.
- `q` quits.

Any key stops a move. If the shell drops, run the same command again: it reconnects without snapping. Afterwards, pull the result into the repo (deploy refuses to run while the PC and Pi copies differ):
```powershell
powershell -ExecutionPolicy Bypass -File scripts\pull_config.ps1
```

## Setup, deploy, tests

PC, once:
```powershell
py -3.13 -m venv .venv
.venv\Scripts\python -m pip install -r requirements-pc.txt
mkdir models
curl.exe -L -o models\hand_landmarker.task https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
```
`ssh iris-pi` logs in with a key. When the Pi's IP changes (`hostname -I` on the Pi), edit `HostName` under `Host iris-pi` in `%USERPROFILE%\.ssh\config`. The tools read the address from there too.

Deploy to `~/IRIS` on the Pi (uses the existing venv `~/iris-servo-venv`; installs nothing):
```powershell
powershell -ExecutionPolicy Bypass -File scripts\deploy.ps1
```

Tests (fake hardware, plus a simulation of the camera-on-arm control loop):
```powershell
.venv\Scripts\python -m unittest
```
On the Pi: `cd ~/IRIS && ~/iris-servo-venv/bin/python -m unittest`

## Layout

```
config/iris.json            joints, limits, home, camera
config/eye.json             camera calibration (made by eye_calibrate)
iris/config.py              load + validate
iris/protocol.py            UDP command format, TCP frame format
iris/motor/core.py          pair rule, clamping, speed/accel limit, timeout
iris/motor/hw.py            real and fake PCA9685
iris/motor/service.py       motor service (Pi)
iris/camera/streamer.py     camera -> TCP (Pi)
iris/vision/                frame sources, hand tracker, smoothing filter
iris/eye/servo_logic.py     camera-on-arm calibration fit and steering
iris/tools/calibrate.py     joint limits/home (Pi)
iris/tools/eye_calibrate.py camera calibration (PC)
iris/tools/eye_follow.py    follow mode (PC)
iris/tools/track_view.py    camera view with hand tracking (PC)
iris/tools/motor_client.py  talking to the motor service
scripts/                    run_pi.sh, deploy.ps1, pull_config.ps1
tests/                      unittest
```

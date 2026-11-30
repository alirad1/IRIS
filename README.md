# IRIS

Robot arm that aims a surgical light at the surgeon's hand. A fixed camera (Pi, CSI) watches the table; the PC tracks the hand with MediaPipe; the Pi drives 5 servos through a PCA9685.

```
PC                                         Pi 5
iris.tools.track_view  <-- TCP 5006 ----   iris.camera.streamer   (Picamera2, 640x480 JPEG)
iris.tools.twitch      --- UDP 5005 --->   iris.motor.service     (only thing that touches the PCA9685)
```

## Safety model

- **Pair rule.** CH1 and CH2 are one logical joint, `pair`: CH1 = 135 + trim + pair, CH2 = 135 + trim − pair. The signs are in code (`iris/motor/core.py`) and can't be set in config. Every PWM write covers all 5 channels, and no API, CLI or network message can name a channel.
- The motor service accepts only `[j0, pair, j3, j4]` and enforces everything itself:
  - It clamps to the config limits.
  - It limits speed (10 deg/s) and acceleration (40 deg/s²), with no overshoot.
  - If no valid target arrives for 0.5 s, it brakes and holds.
  - On exit (Ctrl-C or SIGTERM), it turns all PWM off.
- **On startup the servos snap to `home`.** Hobby servos have no position feedback. The service prints a warning and counts down 3 s, so put the arm near home first.
- **When the service exits, the servos go limp.** Support the arm.
- `--calibrate` is only for calibrating:
  - Limits widen to the servo's physical range.
  - The service rejects any target more than 3° from the current position.
  - Speed is capped at 5 deg/s.
  - It can only be turned on from the command line.

## Config

`config/iris.json` is shared by the PC and the Pi. Each joint has `min`, `max`, `home` (logical degrees, 0 = servo centre 135) and `servos: [{channel, trim}]`. Until calibration, every joint is limited to −10..+10. The values are validated on load, and hard caps in `iris/config.py` stop the speed, timeout and calibration step from being loosened.

| Logical joint | Channel(s) | Axis | Limits | Home |
|---|---|---|---|---|
| `j0` (top) | CH0 | | −56.5 … +84.7 | +40 |
| `pair` | CH1, CH2 mirrored (`invert`: + points away from the stand) | | −29.6 … +59.9 | +12.8 |
| `j3` | CH3 | b1 (out from the bottom disk) | −135 … +135 (full servo range) | 0 |
| `j4` (bottom) | CH4 | b3 = b1 × b2 (along the j4 motor; b2 is up) | −68.5 … +57.1 | 0 |

The channel mapping was verified on hardware 2026-11-21. The limits were calibrated the same day, kept 3° inside the marked ends.

## PC setup (Windows, once)

```powershell
py -3.13 -m venv .venv
.venv\Scripts\python -m pip install -r requirements-pc.txt
mkdir models
curl.exe -L -o models\hand_landmarker.task https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
```

The SSH key and alias are set up once. Afterwards `ssh iris-pi` works with no password. When the Pi's IP changes, run `hostname -I` on the Pi and edit the `HostName` line under `Host iris-pi` in `%USERPROFILE%\.ssh\config`. The PC tools read the address from there too.

## Tests (no hardware)

```powershell
.venv\Scripts\python -m unittest -v
```

On the Pi: `cd ~/IRIS && ~/iris-servo-venv/bin/python -m unittest -v`

## Deploy to the Pi

```powershell
powershell -ExecutionPolicy Bypass -File scripts\deploy.ps1
```

This copies `iris/`, `config/`, `tests/` and the README into `~/IRIS` on the Pi. Add `-WithModel` to copy the MediaPipe model as well. Uses the existing venv `~/iris-servo-venv`; nothing gets installed.

## Camera

`camera.source` in `config/iris.json` picks the camera: `"usb"` uses any UVC webcam at `/dev/video<usb_device>` (currently the Arducam 5MP OV5648, 95°, on the arm below j4), and `"csi"` uses the ribbon camera. The Arducam lowers its frame rate in dim light (about 17 fps in a normal room) and speeds up toward 30 fps with more light. Leave its exposure on auto: its manual exposure gives a black picture.

The camera now moves with the arm, so the fixed-camera tools `aim_calibrate` and `follow` don't apply to it. Use the camera-on-arm tools below instead.

## Follow mode with the camera on the arm

1. **j3 home first.** The motor service snaps every joint to home, so j3's home must be the angle where the camera faces the way you want. Set it once in the calibration tool: `3`, jog with `a`/`d`, `z`, `S`, `q`. Then run `scripts\pull_config.ps1` on the PC.
2. **Pi:** `bash ~/IRIS/scripts/run_pi.sh`. The servos snap to home.
3. **Measure the joints (moves the arm).** Each joint moves 3° and back, one at a time, while the tool measures how the picture shifts. Keep the view still, with no hands in it. This saves `config/eye.json`.
   ```powershell
   .venv\Scripts\python -m iris.tools.eye_calibrate
   ```
   It uses j0, pair and j4 by default; add j3 with `--joints j0,pair,j3,j4`.
4. **Follow.** Use `--preview` first, which moves nothing:
   ```powershell
   .venv\Scripts\python -m iris.tools.eye_follow --preview
   .venv\Scripts\python -m iris.tools.eye_follow
   ```
   - It moves the joints so your hand sits on the cross in the middle of the picture.
   - The status line shows TRACKING, CENTERED (close enough, holding still), AT LIMIT, LOST (holding) or PAUSED.
   - `space` pauses, `q` quits, and clicking sets the aim point (for when a light is mounted).
   - Tuning: `--gain` (default 0.7; lower is gentler) and `--deadband` (default 35 px; how far off before it corrects).

## Phase 3: aim calibration and follow mode (fixed camera)

1. Pi (Pi Connect shell). This starts the camera streamer and the motor service in normal mode. **The servos snap to home**, so put the arm near home first. Ctrl+C stops it, and the servos go limp.
   ```bash
   bash ~/IRIS/scripts/run_pi.sh
   ```
2. PC: aim calibration. Jog the arm (`1`–`4` pick a joint, `a`/`d` jog, `w`/`s` change the step size), then click the spot it aims at. Repeat for about 9 spots spread over the area, then press `S` to save to `config/aim_map.json`.
   ```powershell
   .venv\Scripts\python -m iris.tools.aim_calibrate
   ```
3. PC: follow mode. Use `--preview` first to see what it would do without moving anything.
   ```powershell
   .venv\Scripts\python -m iris.tools.follow --preview
   .venv\Scripts\python -m iris.tools.follow
   ```
   - The status line shows FOLLOW, OUT OF REACH (aiming at the nearest calibrated spot), LOST (holding) or PAUSED.
   - `space` pauses and resumes; `q` quits, and the arm holds where it is.

Smoothing: a one-euro filter on the hand point, a 10 px deadband (`--deadband`), and the motor service's 10 deg/s speed and 40 deg/s² acceleration limits.

## Run

All Pi commands run from `~/IRIS`, in an SSH session (`ssh iris-pi`).

Camera streamer (Pi):
```bash
cd ~/IRIS && ~/iris-servo-venv/bin/python -m iris.camera.streamer
```

Hand tracking view (PC). The window shows the stream, the hand landmarks and a green cross on the palm centre. Press `q` to quit.
```powershell
.venv\Scripts\python -m iris.tools.track_view
```

Motor service, dry run (Pi). This uses a fake PCA9685: no I2C, nothing moves.
```bash
cd ~/IRIS && ~/iris-servo-venv/bin/python -m iris.motor.service --dry-run
```

Motor service, real servos (Pi). **Place the arm near home first; it snaps to home.**
```bash
cd ~/IRIS && ~/iris-servo-venv/bin/python -m iris.motor.service --max-speed 5
```

Calibrate limits and home (Pi shell, one command; it starts and stops the motor service itself):
```bash
cd ~/IRIS && ~/iris-servo-venv/bin/python -m iris.tools.calibrate
```
Type `go`, and all servos snap to home. Then use the keys:
- `1`–`4` pick a joint.
- `a`/`d` (or ←/→) jog it, at most 3° per press at 5 deg/s.
- `w`/`s` change the step size.
- `[` and `]` mark the low and high ends.
- `z` sets home.
- `h` walks every joint back to home.
- `S` saves. Limits are saved 3° inside the marked ends.
- `q` quits, and the servos go limp.

After calibrating, pull the config into the repo before the next deploy. Deploy refuses to run while the two copies differ.
```powershell
powershell -ExecutionPolicy Bypass -File scripts\pull_config.ps1
```

Manual jog (Pi shell or PC, while the motor service runs). You type each move and it happens when you press Enter. Angles are absolute logical degrees (0 = home), within the service limits:
```bash
cd ~/IRIS && ~/iris-servo-venv/bin/python -m iris.tools.jog
jog> pair 10      # CH1 -> 145, CH2 -> 125
jog> home
jog> quit
```
In `--calibrate` mode, jog refuses any single move bigger than 3°.

Channel check (PC, while the motor service runs). This moves one logical joint +3° and back:
```powershell
.venv\Scripts\python -m iris.tools.twitch pair
.venv\Scripts\python -m iris.tools.twitch j0
```

Stop the service with Ctrl-C. The servos go limp.

## Layout

```
config/iris.json          the one config file
iris/config.py            load + validate
iris/protocol.py          UDP command format, TCP frame format
iris/motor/core.py        pair rule, clamping, speed/accel limit, timeout (pure, tested)
iris/motor/hw.py          real and fake PCA9685
iris/motor/service.py     UDP motor service
iris/camera/streamer.py   Picamera2 -> TCP
iris/vision/sources.py    frame sources (vision code doesn't know where frames come from)
iris/vision/hand.py       MediaPipe hand landmarker -> hand point
iris/tools/               PC tools: track_view, twitch
scripts/deploy.ps1        copy to the Pi
tests/                    unittest, fake hardware only
```

# IRIS

Robot arm that aims a (future) surgical light at the surgeon's hand. A USB camera on the end of the arm sees the hand. The laptop finds the hand with MediaPipe and steers the joints to keep it in the middle of the picture. The Pi drives 5 servos through a PCA9685 and streams the camera.

```
Laptop                                         Pi 5
iris.tools.eye_follow     <-- TCP 5006 ----    iris.camera.streamer   (USB camera, 640x480 JPEG)
iris.tools.eye_calibrate  --- UDP 5005 --->    iris.motor.service     (only thing that touches the PCA9685)
iris.tools.track_view
```

## How it works

1. **Camera (Pi).** `iris.camera.streamer` reads the USB camera with OpenCV, compresses each picture to JPEG and sends it over the network.
2. **Finding the hand (laptop).** `eye_follow` receives the picture and runs Google's MediaPipe hand model on it. That gives 21 points on the hand; we use the middle of the palm.
3. **Smoothing.** A one-euro filter takes out the jitter of the hand point without adding much delay.
4. **Steering.** The camera calibration (`config/eye.json`) says how many pixels the picture moves when each joint turns one degree. From that, the laptop works out the small joint move that brings the hand to the centre, and sends the new joint targets to the Pi 15–30 times a second. A dead zone keeps the arm still when the hand is already close to the centre.
5. **Motors (Pi).** `iris.motor.service` is the only program that moves the servos. Whatever it is sent, it keeps every joint inside its limits, moves slowly and smoothly (10 deg/s, gentle acceleration), and stops and holds by itself if nothing arrives for half a second.

Libraries: OpenCV (camera and images), MediaPipe (hand tracking), NumPy (the maths), Adafruit PCA9685 and Motor libraries on the Pi (servo signals).

## Safety model

- **Pair rule.** CH1 and CH2 are one logical joint, `pair`, and always get mirror-image angles. The signs are in code (`iris/motor/core.py`); config can only flip the whole joint (`invert`). Every PWM write covers all 5 channels, and no API, CLI or network message can name a channel.
- The motor service accepts only `[j0, pair, j3, j4]` and enforces everything itself:
  - It clamps to the config limits.
  - It limits speed (10 deg/s) and acceleration (40 deg/s²), with no overshoot.
  - If no valid target arrives for 0.5 s, it brakes and holds. A `hold` command brakes at once.
  - On exit, it turns all PWM off.
- **On startup the servos snap to `home`.** Hobby servos have no position feedback, so put the arm near home first. The service counts down 3 s.
- **When the service stops, the servos go limp.** Support the arm.

What happens when something goes wrong:

| Event | What the arm does |
|---|---|
| Hand leaves the picture | Brakes and holds |
| Camera picture freezes | Brakes and holds |
| Laptop app quits, crashes, or Wi-Fi drops | The Pi gets no commands, so within 0.5 s it brakes and holds |
| Space pressed (OFF) | Brakes and holds |
| Emergency | Unplug the 6 V servo supply (or Ctrl+C in the Pi shell). The servos go limp, so hold the arm |

## Joints (`config/iris.json`)

| Joint | Channel(s) | Limits | Home |
|---|---|---|---|
| `j0` (top) | CH0 | −73.5 … +131.5 | +40 |
| `pair` | CH1, CH2 mirrored (`invert`: + points away from the stand) | −29.6 … +59.9 | +12.8 |
| `j3` | CH3, rotates about b1 (out from the bottom disk) | −92 … +92 | 0 |
| `j4` (bottom) | CH4, rotates about b3 = b1 × b2 | −123.5 … −89.7 | −106.5 |

Limits are kept 3° inside the ends marked during calibration. The config is validated on load, and hard caps in `iris/config.py` stop the speed, timeout and calibration step from being loosened. Follow mode steers with j0, pair and j4 and holds j3 at home.

**Camera.** The Arducam 5MP OV5648 USB camera (95°) on `/dev/video0`. It runs at about 17 fps in a normal room and up to 30 fps with more light. Keep its exposure on auto: its manual exposure gives a black picture.

## Demo day

**Pi** (Pi Connect shell). Place the arm near home first: **the servos snap to home**.
```bash
bash ~/IRIS/scripts/run_pi.sh
```
In a second Pi Connect tab, get the Pi's address (the first number):
```bash
hostname -I
```

**Laptop** (Terminal, in the IRIS folder). Replace `<IP>` with the Pi's address:
```bash
.venv/bin/python -m iris.tools.eye_follow --host <IP>
```
(Windows: `.venv\Scripts\python` instead of `.venv/bin/python`.)

It opens **OFF**: the hand is tracked and drawn, but the arm doesn't move.

| Key | Does |
|---|---|
| space | ON / OFF. OFF brakes and holds |
| h | OFF, and the arm goes home |
| f | Fullscreen on / off |
| q | Quit. The arm holds |

The top bar says what it's doing: Following, Centred (holding), At a joint limit, No hand (holding), Camera frozen (holding), Going home, Off.

To try it without moving the arm, add `--preview`. To tune: `--gain` (default 0.7; lower is gentler) and `--deadband` (default 35 px, how far off before it corrects).

**If the laptop can't connect** (`Motor service ... is not answering` or a camera timeout) while the Pi is running, the network is probably blocking devices from reaching each other. Switch both the laptop and the Pi to your phone's hotspot (see Setup), run `hostname -I` again, and use the new address.

At the end: `q` on the laptop, then Ctrl+C in the Pi shell **while holding the arm** (the servos go limp).

## Setup

**Mac laptop**, once. Python 3.13 from python.org on an Apple Silicon Mac (Intel Mac: Python 3.12):
```bash
git clone https://github.com/alirad1/IRIS.git
cd IRIS
python3.13 -m venv .venv
.venv/bin/python -m pip install -r requirements-pc.txt
.venv/bin/python -m unittest
.venv/bin/python -m iris.tools.track_view --source 0
```
The last line tests hand tracking with the Mac's own webcam (macOS asks for camera permission for Terminal the first time). `q` quits. The hand model (`models/hand_landmarker.task`, Google MediaPipe, Apache 2.0) is in the repo.

**Windows PC**, once:
```powershell
py -3.13 -m venv .venv
.venv\Scripts\python -m pip install -r requirements-pc.txt
```
`ssh iris-pi` logs in with a key. When the Pi's IP changes (`hostname -I` on the Pi), edit `HostName` under `Host iris-pi` in `%USERPROFILE%\.ssh\config`. The tools read the address from there too, so `--host` is optional on this PC.

**Phone hotspot as a backup network** (Pi Connect shell, once, at home). This only saves it; the Pi keeps its current Wi-Fi:
```bash
sudo nmcli con add type wifi ifname wlan0 con-name phone ssid "HOTSPOT NAME" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "HOTSPOT PASSWORD"
```
To switch at the demo, turn the hotspot on and run `sudo nmcli con up phone` (Pi Connect reconnects after a few seconds). Join the same hotspot on the laptop.

**Deploy** the code to `~/IRIS` on the Pi (from the Windows PC; uses the existing venv `~/iris-servo-venv`; installs nothing):
```powershell
powershell -ExecutionPolicy Bypass -File scripts\deploy.ps1
```

Tests (fake hardware, plus a simulation of the camera-on-arm control loop): `python -m unittest` in the venv. On the Pi: `cd ~/IRIS && ~/iris-servo-venv/bin/python -m unittest`

## Calibrating

**Camera** (laptop or PC, once, and again if the camera moves):
```bash
.venv/bin/python -m iris.tools.eye_calibrate --host <IP>
```
- Put a small mark that won't move on the table (tape, a coin).
- Click it, jog the arm (`1`–`4` pick a joint, `a`/`d` jog, `w`/`s` step size), and click it again. Do this about 10 times, varying j0, pair and j4 (leave j3 alone).
- The panel shows the fit error; under 8 px is good.
- The yellow circle is where it predicts the mark is. Jog around: it should stay on the mark.
- `S` saves `config/eye.json`. `u` undoes, `c` (twice) clears, `q` quits.

**Just look through the camera:** `.venv/bin/python -m iris.tools.track_view --host <IP>`.

**Joint limits and home** (Pi shell):
```bash
cd ~/IRIS && ~/iris-servo-venv/bin/python -m iris.tools.calibrate
```
Type `go`; the servos snap to home. Then:
- `1`–`4` pick a joint.
- `a`/`d` jog it (smoothly, never more than 3° ahead of the joint).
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

## Layout

```
config/iris.json            joints, limits, home, camera
config/eye.json             camera calibration (made by eye_calibrate)
models/                     MediaPipe hand model
iris/config.py              load + validate
iris/protocol.py            UDP command format, TCP frame format
iris/motor/core.py          pair rule, clamping, speed/accel limit, timeout
iris/motor/hw.py            real and fake PCA9685
iris/motor/service.py       motor service (Pi)
iris/camera/streamer.py     camera -> TCP (Pi)
iris/vision/                frame sources, hand tracker, smoothing filter
iris/eye/servo_logic.py     camera-on-arm calibration fit and steering
iris/tools/calibrate.py     joint limits/home (Pi)
iris/tools/eye_calibrate.py camera calibration (laptop/PC)
iris/tools/eye_follow.py    follow mode (laptop/PC)
iris/tools/track_view.py    camera view with hand tracking (laptop/PC)
iris/tools/motor_client.py  talking to the motor service
scripts/                    run_pi.sh, deploy.ps1, pull_config.ps1
tests/                      unittest
```

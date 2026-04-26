# 🎯 Autonomous Laser Turret

A real-time autonomous laser turret that detects and tracks a person using computer vision, mapping their chest position to physical servo motors via an Arduino.

Built with Python + OpenCV + YOLOv8 + Arduino.

---

## Demo

The turret detects a person in the camera frame, locks a targeting reticle onto their upper chest, and rotates servo motors in real time to follow them as they move — front, back, and side orientations all work.

---

## How It Works

1. **YOLOv8 (nano)** runs person detection on every frame via webcam
2. **ByteTrack** assigns persistent IDs to each detected person so the target is never lost between frames
3. The **chest aim point** is calculated as a fraction down the bounding box (tunable via `NECK_RATIO`)
4. An **EMA smoother** stabilises the coordinates so the reticle doesn't jitter
5. A **servo controller** handles tracking breaks with dead-reckoning — if the detector loses the target for a few frames, the servo keeps moving in the last known direction and decelerates to a stop instead of snapping or freezing
6. Pixel coordinates are mapped to **servo angles (0–180°)** with Y-axis flipped to match physical tilt direction
7. A **rate limiter** caps serial commands at 15Hz to prevent Arduino buffer overflow
8. Angles are sent over **serial** to an Arduino in the format `angleX,angleY,laser\n`
9. The Arduino moves the servos and controls the laser module accordingly

---

## Features

- 🔒 Locks on target immediately — no warmup or calibration needed
- 🔄 Follows front, back, and side body orientations
- 🧠 Dead-reckoning during brief detection breaks — no servo twitch
- ⚡ Slew rate limiting and deadband for safe, smooth servo movement
- 🔫 Laser turns on while tracking, cuts off when target is lost
- 📺 Live HUD showing FPS, target coordinates, servo state, and Arduino status
- 🎮 Preview mode — runs without Arduino connected for vision testing
- 🔧 Easily expandable from 1 servo (pan only) to 2 servos (pan + tilt)

---

## Hardware Required

| Component | Details |
|---|---|
| Arduino Uno (or compatible) | Any board with serial |
| Servo motor x1 (or x2) | SG90 or MG996R recommended |
| Laser module | KY-008 or similar, 5V |
| Webcam | Any USB webcam |
| External 5V supply | Power bank or wall adapter — for servos |
| Jumper wires | — |

---

## Wiring

```
Servo X (pan)   signal  →  Arduino Pin 9
Servo Y (tilt)  signal  →  Arduino Pin 10  (if using 2 servos)
Laser +                 →  Arduino Pin 7
Servo VCC               →  External 5V
Servo GND               →  GND (shared with Arduino GND)
```

> ⚠️ Power servos from an external 5V supply. Arduino's onboard regulator cannot reliably drive servos and will cause jitter or resets.

---

## Software Setup

### Python

```bash
pip install ultralytics opencv-python pyserial
```

### Arduino

Open `turret_arduino.ino` in Arduino IDE, select your board and port, and upload.

---

## Running

```bash
# With Arduino connected
python turret_tracker.py --source 0 --port COM7

# Preview mode (no Arduino)
python turret_tracker.py --source 0
```

| Argument | Default | Description |
|---|---|---|
| `--source` | `0` | Camera index or video file path |
| `--port` | None | Arduino serial port (COM7, /dev/ttyUSB0, etc.) |
| `--model` | `yolov8n.pt` | YOLO model — n=fastest, s/m=more accurate |

### Controls

| Key | Action |
|---|---|
| `Q` | Quit |
| `S` | Save screenshot |
| `L` | Toggle laser on/off |

---

## Tuning

All tuning parameters are at the top of `turret_tracker.py`:

| Parameter | Default | Effect |
|---|---|---|
| `NECK_RATIO` | `0.50` | Aim point — 0=head, 0.5=chest, 0.7=waist |
| `SMOOTH_ALPHA` | `0.4` | EMA smoothing — lower=smoother, higher=faster response |
| `CONF_THRESHOLD` | `0.35` | YOLO confidence — lower=more detections |
| `YOLO_IMG_SIZE` | `320` | Inference resolution — lower=faster |
| `MAX_HOLD_FRAMES` | `8` | Frames to dead-reckon when target lost |
| `SLEW_RATE` | `12` | Max pixel movement per frame |
| `DEADBAND` | `3` | Min pixel error before servo moves |
| `SEND_RATE_HZ` | `15` | Max serial commands per second |

---

## File Structure

```
├── turret_tracker.py       # Main Python vision + serial script
├── turret_arduino.ino      # Arduino servo + laser controller
├── test_1_servo_manual.py  # Standalone servo test via terminal
└── README.md
```

---

## Serial Protocol

Python sends to Arduino:

```
angleX,angleY,laser\n
```

- `angleX` — pan angle 0–180°
- `angleY` — tilt angle 0–180°
- `laser` — 1 = on, 0 = off

Example: `112,094,1\n`

---

## Roadmap

- [ ] Add second servo for tilt (up/down tracking)
- [ ] PyQt5 UI with manual override and target confirm button
- [ ] Multi-target priority selection
- [ ] PID controller to replace EMA for tighter tracking
- [ ] YOLO model swap to `yolov8s` for better accuracy on partial bodies

---

## Dependencies

- [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics)
- [OpenCV](https://opencv.org/)
- [PySerial](https://pyserial.readthedocs.io/)
- [Arduino Servo Library](https://www.arduino.cc/reference/en/libraries/servo/)

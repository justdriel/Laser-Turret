# 🎯 Autonomous Laser Turret

## 📌 Overview

This repository contains the full software and firmware implementation of an autonomous laser turret capable of detecting, locking onto, and physically tracking a person in real time. The system uses a webcam feed processed by a Python computer vision pipeline to drive servo motors via an Arduino microcontroller, pointing a laser at the subject's chest regardless of their orientation — front, back, or side.

This project was developed as a practical embedded systems and computer vision challenge, combining real-time object detection, serial communication, and physical actuation into a single working system. Key engineering problems solved along the way included eliminating detection lag from classical CV approaches (HOG), handling tracking breaks without causing violent servo snaps, and managing serial buffer overflow from high-frequency Python-to-Arduino communication.

---

## ✨ Key Features

- **Instant Lock-On:** Targets and locks onto a person on the very first detection frame — no calibration sweep or warmup required.
- **Orientation-Agnostic:** Tracks front, back, and side body silhouettes reliably using YOLOv8's person class.
- **Break-Resistant:** Dead-reckoning servo controller predicts target position during brief detection gaps using velocity estimation, preventing servo twitch or snap-to-home behaviour.
- **Safe Servo Output:** Slew rate limiting caps maximum movement per frame; a deadband threshold eliminates hunting and gear wear on stationary targets.
- **Rate-Limited Serial:** Python-to-Arduino transmission is capped at 15Hz to prevent serial buffer overflow at 9600 baud, a common source of servo lag in naive implementations.
- **Preview Mode:** Runs the full vision pipeline without an Arduino connected, for isolated computer vision testing.
- **Live HUD:** Displays FPS, target coordinates, servo state (TRACKING / HOLDING / LOST), live servo angles, and Arduino connection status.

---

## 🏗️ Architecture & Modules

### 1. Vision Pipeline (`turret_tracker.py`)
Captures webcam frames and runs **YOLOv8n** inference restricted to class `0` (person). Uses Ultralytics' built-in **ByteTrack** (`persist=True`) to maintain stable person IDs across frames — this is the core reason the tracker does not break during fast movement or brief occlusions. The aim point is computed as a parameterized fraction down the bounding box (`NECK_RATIO = 0.50` targets the upper chest).

### 2. EMA Smoother (`SmoothPoint`)
An Exponential Moving Average filter applied to raw detected coordinates. Unlike a deque trail average, EMA locks on the very first frame with zero delay and continuously smooths subsequent motion. Alpha of `0.4` gives a responsive yet stable result.

### 3. Servo Controller (`ServoController`)
Manages the pixel-space servo target independently from the detector. When the detector returns a position, it updates velocity estimates and feeds the slew-rate-limited output. When the detector returns nothing, it dead-reckons by continuing in the last known direction with a `0.7` velocity decay per frame — covering typical 8-frame detection gaps without any visible servo disturbance.

### 4. Coordinate Mapper (`pixels_to_angles`)
Maps pixel aim coordinates to servo angles using `np.interp`. The Y axis is deliberately inverted (`[180, 0]`) because camera pixel Y increases downward while servo tilt angle increases upward — a mismatch that causes inverted tilt behaviour if not corrected.

### 5. Rate-Limited Serial Transmitter (`send_to_arduino`)
Enforces a maximum transmission rate of 15 commands per second regardless of frame rate. Sends in the format `angleX,angleY,laser\n` matching the Arduino parser exactly.

### 6. Arduino Firmware (`turret_arduino.ino`)
Parses the incoming serial string, extracts three comma-separated values, clamps angles to `0–180°` using `constrain()`, writes to the servo objects, and sets the laser pin. Sends `READY` on startup for connection verification.

---

## 🔬 Engineering Challenges & Solutions

### OpenCV HOG — Too Slow, Too Unreliable
The first iteration used OpenCV's built-in HOG pedestrian detector. At `winStride=(4,4)` and `scale=1.03` it ran at 3–8 FPS, making servo output choppy and unusable. Switching to YOLOv8n at `imgsz=320` gave 20–30 FPS on CPU with significantly better detection across all body orientations.

### Detection Breaks Causing Servo Snaps
A naive implementation that simply stopped sending serial commands when detection dropped would cause the servo to freeze mid-motion or snap to its last commanded angle. The `ServoController` class solves this by maintaining velocity state and continuing to issue smoothly decelerating commands for up to 8 frames after detection loss.

### Serial Buffer Overflow
At 20+ FPS, sending a serial command every frame floods the Arduino's 64-byte serial buffer at 9600 baud. This manifests as progressive servo lag that compounds over time. The rate limiter fixes this by enforcing a minimum interval between sends.

### Y-Axis Inversion
Camera coordinate systems have Y=0 at the top, increasing downward. Servo tilt works the opposite way. Without the interp flip (`[180, 0]`), moving up in the frame causes the servo to tilt down — the turret tracks inversely.

---

## 🧠 Key Learnings

- **Classical CV vs. Neural Inference:** HOG is fast to set up but brittle in practice. YOLOv8n on CPU is fast enough for real-time actuation and vastly more robust across body orientations and partial occlusions.
- **Tracking vs. Detection:** Running detection every frame is expensive and unnecessary. ByteTrack maintains identity between frames, decoupling detection rate from tracking smoothness.
- **EMA over Window Averaging:** A deque trail average introduces lag proportional to window size before locking on. EMA achieves the same smoothing effect with zero lock-on delay.
- **Serial as a Bottleneck:** UART at 9600 baud is slow. Without rate limiting, high-frequency Python loops will overflow the Arduino buffer and produce compounding servo lag — a non-obvious failure mode that looks like a tracking problem.
- **Hardware Power Isolation:** Servos drawing current through the Arduino's 5V regulator cause voltage sag and reset behaviour. External power supply with shared ground is a hard requirement for stable operation.

---

## 🔧 Hardware

| Component | Details |
|---|---|
| Arduino Uno | Serial communication + PWM servo control |
| Servo Motor x1 / x2 | SG90 or MG996R — Pan (+ Tilt optional) |
| Laser Module | KY-008 or similar, 5V |
| USB Webcam | Any index 0 camera |
| External 5V Supply | Powers servos independently |

### Wiring
```
Servo X (pan)  signal  →  Pin 9
Servo Y (tilt) signal  →  Pin 10
Laser +                →  Pin 7
Servo VCC              →  External 5V
Servo GND              →  GND (shared with Arduino)
```

---

## ⚙️ Setup

### Python
```bash
pip install ultralytics opencv-python pyserial
```

### Arduino
Upload `turret_arduino.ino` via Arduino IDE. Open Serial Monitor at 9600 baud — you should see `READY`. Close Serial Monitor before running the Python script (the port cannot be shared).

---

## 🚀 Running

```bash
# Full system
python turret_tracker.py --source 0 --port COM7

# Vision preview only (no Arduino)
python turret_tracker.py --source 0
```

| Key | Action |
|---|---|
| `Q` | Quit (centres servos and kills laser on exit) |
| `S` | Save screenshot |
| `L` | Toggle laser |

---

## 📁 File Structure

```
├── turret_tracker.py       # Python vision + serial pipeline
├── turret_arduino.ino      # Arduino servo + laser firmware
├── test_1_servo_manual.py  # Standalone servo test tool
└── README.md
```

---

## 🗺️ Roadmap

- [ ] Second servo for tilt axis (up/down tracking)
- [ ] PID controller to replace EMA for tighter closed-loop tracking
- [ ] PyQt5 GUI with manual override and target confirmation
- [ ] Multi-target priority logic (closest, largest, or confirmed)
- [ ] Upgrade to `yolov8s` for improved partial-body detection

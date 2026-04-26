"""
Autonomous Laser Turret — YOLO + ByteTrack + Arduino Serial
------------------------------------------------------------
Requirements:
    pip install ultralytics opencv-python pyserial

Run:
    python turret_tracker.py --port COM3
    python turret_tracker.py --port /dev/ttyUSB0 --source 0
"""

import cv2
import numpy as np
import argparse
import time
import serial
import serial.tools.list_ports
from collections import deque
from ultralytics import YOLO

# ══════════════════════════════════════════════════════
#  CONFIG
# ══════════════════════════════════════════════════════
DISPLAY_HEIGHT  = 480
YOLO_IMG_SIZE   = 320
CONF_THRESHOLD  = 0.35
NECK_RATIO      = 0.50          # 0=top of head, 0.5=chest

SMOOTH_ALPHA    = 0.4           # EMA: lower=smoother, higher=more responsive

# Serial
BAUD_RATE       = 9600
SEND_RATE_HZ    = 15            # max servo commands per second (avoid buffer jam)

# Servo dead-reckoning during tracking breaks
MAX_HOLD_FRAMES = 8             # frames to predict position when lost
VELOCITY_DECAY  = 0.7           # how fast predicted velocity bleeds off
SLEW_RATE       = 12            # max pixel movement per frame (prevents violent jumps)
DEADBAND        = 3             # pixels — ignore tiny movements (prevents servo buzz)

COL_LOCKED      = (0, 0, 255)
COL_BBOX        = (0, 200, 200)
# ══════════════════════════════════════════════════════


def list_ports():
    ports = serial.tools.list_ports.comports()
    print("\n=== Available serial ports ===")
    if not ports:
        print("  None found")
    for p in ports:
        print(f"  {p.device:25s} {p.description}")
    print()


def connect_arduino(port, baud):
    if port is None:
        list_ports()
        port = input("Enter port (or press Enter to run without Arduino): ").strip()
        if not port:
            return None
    try:
        ard = serial.Serial(port, baud, timeout=1)
        time.sleep(2)
        print(f"✅ Arduino connected on {port}")
        return ard
    except Exception as e:
        print(f"⚠️  Arduino not connected ({e}) — running in preview mode")
        return None


def send_to_arduino(arduino, angle_x, angle_y, laser, last_send):
    """Rate-limited serial send. Returns timestamp of send."""
    if arduino is None:
        return last_send
    now = time.time()
    if now - last_send < 1.0 / SEND_RATE_HZ:
        return last_send                    # too soon, skip this frame
    cmd = f"{angle_x},{angle_y},{laser}\n"
    try:
        arduino.write(cmd.encode())
    except Exception as e:
        print(f"[SERIAL ERROR] {e}")
    return now


def pixels_to_angles(cx, cy, frame_w, frame_h):
    """
    Map pixel aim point → servo angles.
    X: left=0°, right=180°
    Y: top=180°, bottom=0°  (flipped — camera Y is inverted vs servo tilt)
    """
    angle_x = int(np.clip(np.interp(cx, [0, frame_w], [0, 180]),   0, 180))
    angle_y = int(np.clip(np.interp(cy, [0, frame_h], [180, 0]),   0, 180))
    return angle_x, angle_y


class SmoothPoint:
    """EMA smoother — locks instantly on first detection."""
    def __init__(self, alpha=SMOOTH_ALPHA):
        self.alpha = alpha
        self.x = self.y = None

    def update(self, x, y):
        if self.x is None:
            self.x, self.y = float(x), float(y)
        else:
            self.x = self.alpha * x + (1 - self.alpha) * self.x
            self.y = self.alpha * y + (1 - self.alpha) * self.y
        return int(self.x), int(self.y)


class ServoController:
    """
    Manages servo output.
    - Tracking: smooth EMA position
    - Lost:     dead-reckon with decaying velocity (no snap/twitch)
    - Slew rate limiting + deadband for hardware safety
    """
    def __init__(self):
        self.sx = self.sy  = None   # current servo pixel position
        self.vx = self.vy  = 0.0   # velocity estimate
        self.lost_for      = 0
        self.state         = "IDLE"
        self._prev_sx      = None
        self._prev_sy      = None

    def update(self, cx, cy):
        """Pass real coords when tracking, None when lost."""
        if cx is not None:
            if self.sx is not None:
                raw_vx = cx - self.sx
                raw_vy = cy - self.sy
                self.vx = 0.6*raw_vx + 0.4*self.vx if abs(raw_vx) >= DEADBAND else 0.0
                self.vy = 0.6*raw_vy + 0.4*self.vy if abs(raw_vy) >= DEADBAND else 0.0
            else:
                self.vx = self.vy = 0.0
            self.sx       = float(cx)
            self.sy       = float(cy)
            self.lost_for = 0
            self.state    = "TRACKING"
        else:
            self.lost_for += 1
            if self.sx is not None and self.lost_for <= MAX_HOLD_FRAMES:
                self.vx   *= VELOCITY_DECAY
                self.vy   *= VELOCITY_DECAY
                self.sx   += self.vx
                self.sy   += self.vy
                self.state = "HOLDING"
            else:
                self.state = "LOST"

        if self.sx is None:
            return None, None

        # Slew rate limit
        if self._prev_sx is not None:
            dx = float(np.clip(self.sx - self._prev_sx, -SLEW_RATE, SLEW_RATE))
            dy = float(np.clip(self.sy - self._prev_sy, -SLEW_RATE, SLEW_RATE))
            out_x = int(self._prev_sx + dx)
            out_y = int(self._prev_sy + dy)
        else:
            out_x = int(self.sx)
            out_y = int(self.sy)

        self._prev_sx = out_x
        self._prev_sy = out_y
        return out_x, out_y


def neck_point(x1, y1, x2, y2):
    return (x1 + x2) // 2, int(y1 + (y2 - y1) * NECK_RATIO)


def draw_reticle(frame, cx, cy, state="TRACKING", r=40):
    ov  = frame.copy()
    col = {"TRACKING": (0,0,255), "HOLDING": (0,165,255), "LOST": (60,60,180)}.get(state, (0,255,0))
    t   = 2
    g   = r // 3 + 5
    cv2.circle(ov, (cx,cy), r,      col, t)
    cv2.circle(ov, (cx,cy), r//3,   col, t)
    cv2.line(ov, (cx-r,cy),  (cx-g,cy),  col, t)
    cv2.line(ov, (cx+g,cy),  (cx+r,cy),  col, t)
    cv2.line(ov, (cx,cy-r),  (cx,cy-g),  col, t)
    cv2.line(ov, (cx,cy+g),  (cx,cy+r),  col, t)
    for sx, sy in [(-1,-1),(1,-1),(-1,1),(1,1)]:
        cv2.line(ov, (cx+sx*(r-6),cy+sy*(r-6)), (cx+sx*(r+6),cy+sy*(r+6)), col, t)
    cv2.circle(ov, (cx,cy), 5, col, -1)
    cv2.addWeighted(ov, 0.82, frame, 0.18, 0, frame)


def draw_bbox(frame, x1, y1, x2, y2, tid):
    col = COL_BBOX
    br, t = 18, 2
    for (px,py),(dx1,dy1),(dx2,dy2) in [
        ((x1,y1),( br,0),(0, br)), ((x2,y1),(-br,0),(0, br)),
        ((x1,y2),( br,0),(0,-br)), ((x2,y2),(-br,0),(0,-br)),
    ]:
        cv2.line(frame,(px,py),(px+dx1,py+dy1),col,t)
        cv2.line(frame,(px,py),(px+dx2,py+dy2),col,t)
    cv2.putText(frame,f"ID:{tid}",(x1+4,y1-6),cv2.FONT_HERSHEY_SIMPLEX,0.4,col,1,cv2.LINE_AA)


def draw_hud(frame, targets, fps, elapsed, arduino_ok, servo_state, angle_x, angle_y):
    font  = cv2.FONT_HERSHEY_SIMPLEX
    g     = (0, 220, 0)
    red   = (0, 60, 255)
    yel   = (0, 200, 200)
    h, w  = frame.shape[:2]

    status = "LOCKED — TRACKING" if targets else "SCANNING..."
    s_col  = red if targets else g
    cv2.putText(frame, f"TURRET  |  {status}",          (12,22), font, 0.55, s_col, 1, cv2.LINE_AA)
    cv2.putText(frame, f"TARGETS : {len(targets)}",     (12,44), font, 0.44, g,     1, cv2.LINE_AA)
    cv2.putText(frame, f"FPS     : {fps:.1f}",          (12,62), font, 0.44, g,     1, cv2.LINE_AA)
    cv2.putText(frame, f"T+      : {elapsed:.1f}s",     (12,80), font, 0.44, g,     1, cv2.LINE_AA)

    # Servo state
    sc = {"TRACKING": g, "HOLDING": yel, "LOST": red, "IDLE": g}.get(servo_state, g)
    cv2.putText(frame, f"SERVO   : {servo_state}",      (12,98), font, 0.44, sc,    1, cv2.LINE_AA)

    # Angle readout
    if angle_x is not None:
        cv2.putText(frame, f"ANGLES  : X={angle_x:3d}  Y={angle_y:3d}", (12,116), font, 0.44, g, 1, cv2.LINE_AA)

    # Arduino connection status
    ard_col = g if arduino_ok else (0,80,255)
    ard_txt = "CONNECTED" if arduino_ok else "NO ARDUINO (preview)"
    cv2.putText(frame, f"ARDUINO : {ard_txt}",          (12,134), font, 0.44, ard_col, 1, cv2.LINE_AA)

    for i, (tid, cx, cy) in enumerate(targets):
        cv2.putText(frame, f"T{tid}  AIM [{cx:4d},{cy:4d}]",
                    (12, 154+i*18), font, 0.42, red, 1, cv2.LINE_AA)

    cv2.rectangle(frame, (0,0), (w-1,h-1), (0,100,0), 1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", default=0)
    parser.add_argument("--model",  default="yolov8n.pt")
    parser.add_argument("--port",   default=None, help="Arduino serial port e.g. COM3")
    args = parser.parse_args()
    src  = int(args.source) if str(args.source).isdigit() else args.source

    arduino   = connect_arduino(args.port, BAUD_RATE)
    last_send = 0.0

    print("[INFO] Loading YOLO...")
    model = YOLO(args.model)
    print("[INFO] Ready — Q=quit  S=screenshot  L=laser toggle")

    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        print(f"[ERROR] Cannot open: {src}")
        return
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    smoothers  = {}
    servo_ctrl = ServoController()
    fps_buf    = deque(maxlen=20)
    prev_t     = time.time()
    t0         = prev_t
    laser      = 1              # laser on while tracking
    angle_x = angle_y = 90     # start centred

    # Centre servos on startup
    send_to_arduino(arduino, 90, 90, 0, 0)

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        now = time.time()
        fps_buf.append(1.0 / max(now - prev_t, 1e-6))
        prev_t = now
        fps    = float(np.mean(fps_buf))

        sf    = DISPLAY_HEIGHT / frame.shape[0]
        fw    = int(frame.shape[1] * sf)
        frame = cv2.resize(frame, (fw, DISPLAY_HEIGHT))
        fh, fw_real = frame.shape[:2]

        # ── YOLO ByteTrack ───────────────────────────────────────────
        results = model.track(
            frame,
            classes=[0],
            conf=CONF_THRESHOLD,
            imgsz=YOLO_IMG_SIZE,
            tracker="bytetrack.yaml",
            persist=True,
            verbose=False,
        )[0]

        hud_targets = []
        seen_ids    = set()
        primary_aim = None      # aim point of closest/first target

        if results.boxes is not None and results.boxes.id is not None:
            for box, tid in zip(results.boxes, results.boxes.id):
                x1,y1,x2,y2 = [int(v) for v in box.xyxy[0]]
                track_id     = int(tid)
                seen_ids.add(track_id)

                if track_id not in smoothers:
                    smoothers[track_id] = SmoothPoint()

                raw_cx, raw_cy = neck_point(x1, y1, x2, y2)
                cx, cy         = smoothers[track_id].update(raw_cx, raw_cy)

                draw_bbox(frame, x1, y1, x2, y2, track_id)
                draw_reticle(frame, cx, cy, "TRACKING")
                hud_targets.append((track_id, cx, cy))

                # Use first detected target as primary for servo
                if primary_aim is None:
                    primary_aim = (cx, cy)

        # Clean lost tracks
        for k in [k for k in smoothers if k not in seen_ids]:
            del smoothers[k]

        # ── Servo controller ─────────────────────────────────────────
        if primary_aim:
            sx, sy = servo_ctrl.update(primary_aim[0], primary_aim[1])
        else:
            sx, sy = servo_ctrl.update(None, None)  # lost — dead-reckon

        # Draw reticle in hold colour if dead-reckoning
        if servo_ctrl.state == "HOLDING" and sx is not None:
            draw_reticle(frame, sx, sy, "HOLDING")

        # ── Pixel → servo angles ─────────────────────────────────────
        if sx is not None:
            angle_x, angle_y = pixels_to_angles(sx, sy, fw_real, fh)
            laser_out = laser if servo_ctrl.state == "TRACKING" else 0
            last_send = send_to_arduino(arduino, angle_x, angle_y, laser_out, last_send)

        draw_hud(frame, hud_targets, fps, now-t0,
                 arduino is not None, servo_ctrl.state, angle_x, angle_y)

        cv2.imshow("Laser Turret — Target Acquisition", frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('s'):
            fname = f"screenshot_{int(time.time())}.png"
            cv2.imwrite(fname, frame)
            print(f"[INFO] Saved {fname}")
        elif key == ord('l'):
            laser = 1 - laser
            print(f"[INFO] Laser {'ON' if laser else 'OFF'}")

    # Safe shutdown — centre and laser off
    send_to_arduino(arduino, 90, 90, 0, 0)
    if arduino:
        arduino.close()
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Vision controller for a 5-servo robotic arm (MediaPipe + OpenCV + pyserial).

MODE 1 (default, or index finger up)  -> hand gestures select preset poses (hold 2.5 s)
    fist                  HOME
    open hand (5 fingers) POS1
    thumb only            POS2
    index+middle+ring     POS3
    4 fingers (no thumb)  POS4
    pinky only            POS5
    index only            stay in / return to mode 1 (arm holds its pose)

MODE 2 (index + middle up, hold 6 s)  -> arm copies YOUR left arm
    base      <- arm yaw (left/right swing)
    shoulder  <- upper-arm lift
    elbow     <- elbow bend
    wrist     <- hand pitch relative to forearm
    gripper   <- hand open / closed
    Hold "index only" for 6 s to go back to mode 1.

Keys: q quit | c calibrate base (arm pointing straight at the camera)
      a swap tracked arm | h home | 1 / 2 force mode

Run:  python vision_arm_controller.py --list
      python vision_arm_controller.py --port COM5
      python vision_arm_controller.py --dry          (no hardware, prints only)

Install: pip install opencv-python mediapipe pyserial numpy
"""
import argparse
import math
import sys
import time
from collections import Counter, deque

import cv2
import mediapipe as mp
import numpy as np
import serial
from serial.tools import list_ports

# ============================== CONFIG ==============================
BAUD = 115200
FRAME_W, FRAME_H = 640, 480
ARM = "left"             # which of YOUR arms is tracked in mode 2
ENABLE_MODE2 = False     # keep mode 2 code intact, but disable mode 2 completely
SEND_HZ = 30
SMOOTH = 0.35            # mode-2 smoothing (0..1, higher = faster/noisier)

GESTURE_HOLD_S = 2.5     # hold a preset gesture this long to trigger it
MODE_HOLD_S = 6.0        # hold a mode gesture this long to switch mode
POSE_SETTLE_S = 2.0      # wait for current pose to complete before switching

# Mode-1 presets: [base, shoulder, elbow, wrist, gripper]  (degrees)
# Tuned for robotics-project2(23).SLDASM (link1=120mm, link2=80mm) & gripper [20..120]
PRESETS = {
    "HOME": [90,   90,  90,  90,  60],   # CAD neutral upright L-pose
    "POS1": [90,  105,  75,  90, 115],   # ready / reach forward, gripper open
    "POS2": [45,  115,  65, 105,  30],   # pick left, gripper closed
    "POS3": [90,   75, 105,  80,  30],   # lift / carry center, gripper closed
    "POS4": [135, 115,  65, 105, 110],   # place right, gripper open
    "POS5": [90,   65, 130,  90,  25],   # compact tucked rest, gripper closed
}

# Mode-2 mapping: servo = offset + sign * gain * raw, clipped to [lo, hi]   -> TUNE
#   base     raw = yaw in deg, 0 = arm pointing at camera (after 'c' calibration)
#   shoulder raw = upper-arm lift: 0 hanging, 90 horizontal, 180 overhead
#   elbow    raw = elbow interior angle: ~180 straight, smaller when bent
#   wrist    raw = hand pitch minus forearm pitch (+ = hand tilts up)
JOINTS = [
    dict(sign=+1, gain=1.0, offset=90, lo=0, hi=180),   # base
    dict(sign=+1, gain=1.0, offset=0,  lo=0, hi=180),   # shoulder
    dict(sign=+1, gain=1.0, offset=0,  lo=0, hi=180),   # elbow
    dict(sign=+1, gain=1.0, offset=90, lo=0, hi=180),   # wrist
]
GRIP_CLOSED_DEG, GRIP_OPEN_DEG = 30, 100   # gripper servo angles
HAND_RATIO_CLOSED, HAND_RATIO_OPEN = 1.0, 1.8   # fingertip-to-wrist / palm size
# ====================================================================

ARM_IDX = {
    "right": dict(sh=12, el=14, wr=16, pk=18, ix=20),
    "left":  dict(sh=11, el=13, wr=15, pk=17, ix=19),
}
UP = np.array([0.0, -1.0, 0.0])        # MediaPipe world frame: y points down
RIGHT = np.array([1.0, 0.0, 0.0])
FORWARD = np.array([0.0, 0.0, -1.0])   # towards the camera
FONT = cv2.FONT_HERSHEY_SIMPLEX


# ---------------------------- geometry -------------------------------
def unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else v


def elevation(v):
    return math.degrees(math.asin(float(np.clip(np.dot(unit(v), UP), -1, 1))))


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def arm_angles(wl, ix):
    """Return (yaw or None, shoulder, elbow, wrist) in degrees from pose world landmarks."""
    def p(k):
        l = wl[ix[k]]
        return np.array([l.x, l.y, l.z])
    sh, el, wr = p("sh"), p("el"), p("wr")
    knuckles = (p("ix") + p("pk")) / 2.0
    shoulder = elevation(el - sh) + 90.0
    cosang = float(np.clip(np.dot(unit(sh - el), unit(wr - el)), -1, 1))
    elbow = math.degrees(math.acos(cosang))
    wrist = elevation(knuckles - wr) - elevation(wr - el)
    v = wr - sh
    x, z = float(np.dot(v, RIGHT)), float(np.dot(v, FORWARD))
    yaw = None
    if math.hypot(x, z) > 0.35 * np.linalg.norm(v):     # yaw undefined when arm hangs
        yaw = math.degrees(math.atan2(x, z))
    return yaw, shoulder, elbow, wrist


# ----------------------------- hands ---------------------------------
def hand_points(hl, w, h):
    return np.array([[l.x * w, l.y * h, l.z * w] for l in hl.landmark])


def palm_size_norm(hl):
    a, b = hl.landmark[0], hl.landmark[9]
    return math.hypot(a.x - b.x, a.y - b.y)


def finger_states(P):
    """(thumb, index, middle, ring, pinky) -> True when extended. Rotation independent."""
    d = lambda a, b: float(np.linalg.norm(P[a] - P[b]))
    palm = d(0, 9) + 1e-6
    thumb = d(4, 5) > 0.50 * palm and d(4, 17) > d(3, 17)
    others = [d(t, 0) > 1.1 * d(pip, 0) for t, pip in ((8, 6), (12, 10), (16, 14), (20, 18))]
    return (bool(thumb), *[bool(o) for o in others])


def classify(f):
    t, i, m, r, p = f
    if not (i or m or r or p):
        return "POS2" if t else "HOME"
    if i and not (m or r or p):
        return "MODE1"
    if i and m and not (r or p):
        return "MODE2"
    if i and m and r and not p:
        return "POS3"
    if i and m and r and p:
        return "POS1" if t else "POS4"
    if p and not (i or m or r):
        return "POS5"
    return None


def grip_from_hand(P):
    d = lambda a, b: float(np.linalg.norm(P[a] - P[b]))
    palm = d(0, 9) + 1e-6
    ratio = np.mean([d(t, 0) for t in (8, 12, 16, 20)]) / palm
    o = float(np.clip((ratio - HAND_RATIO_CLOSED) / (HAND_RATIO_OPEN - HAND_RATIO_CLOSED), 0, 1))
    return GRIP_CLOSED_DEG + o * (GRIP_OPEN_DEG - GRIP_CLOSED_DEG)


def pick_hand(hands, pose_wrist, handedness=None, target_arm=None):
    if not hands:
        return None
    if pose_wrist is not None:
        return min(hands, key=lambda hl: math.hypot(hl.landmark[0].x - pose_wrist.x,
                                                    hl.landmark[0].y - pose_wrist.y))
    if handedness and target_arm:
        # MediaPipe HandLandmarker labels non-mirrored webcam hands inverted vs user perspective
        want = "Right" if target_arm == "left" else "Left"
        matched = [
            hl for hl, cats in zip(hands, handedness)
            if cats and cats[0].category_name == want
        ]
        if matched:
            return max(matched, key=palm_size_norm)
    return max(hands, key=palm_size_norm)


# ----------------------------- serial --------------------------------
class Link:
    def __init__(self, port, baud, dry):
        self.ser, self.last, self.t = None, None, 0.0
        if not dry:
            try:
                self.ser = serial.Serial(port, baud, timeout=0)
            except serial.SerialException as e:
                sys.exit(f"Cannot open {port}: {e}")
            time.sleep(2.0)

    def send(self, angles, force=False):
        a = [int(round(min(180, max(0, x)))) for x in angles]
        now = time.time()
        if not force and (a == self.last or now - self.t < 1.0 / SEND_HZ):
            return
        line = "S," + ",".join(map(str, a)) + "\n"
        if self.ser:
            try:
                self.ser.write(line.encode())
            except serial.SerialException as e:
                print("Serial error:", e)
                self.ser = None
        else:
            print(line.strip())
        self.last, self.t = a, now


# --------------------------- controller ------------------------------
class Controller:
    def __init__(self, link):
        self.link = link
        self.mode = 1
        self.arm = ARM
        self.cmd = np.array(PRESETS["HOME"], float)
        self.cand, self.cand_t, self.fired = None, time.time(), False
        self.hold_frac = 0.0
        self.yaw_ref, self.yaw_last = 0.0, None
        self.raw = None
        self.active_pose = "HOME"
        self.pose_busy_until = 0.0
        self.status = "ready (HOME)"

    def set_mode(self, m):
        if m == 2 and not ENABLE_MODE2:
            self.status = "MODE 2 disabled"
            return
        self.mode = m
        self.status = f"MODE {m}"
        print(self.status)

    def go_preset(self, name):
        self.cmd = np.array(PRESETS[name], float)
        self.link.send(self.cmd, force=True)
        self.active_pose = name
        self.pose_busy_until = time.time() + POSE_SETTLE_S
        self.status = f"preset {name}"

    def update_gesture(self, g, now):
        if g != self.cand:
            self.cand, self.cand_t, self.fired = g, now, False
        held = now - self.cand_t
        self.hold_frac = 0.0
        if g is None:
            return
        if ENABLE_MODE2 and ((self.mode == 1 and g == "MODE2") or (self.mode == 2 and g == "MODE1")):
            self.hold_frac = min(held / MODE_HOLD_S, 1.0)
            if held >= MODE_HOLD_S and not self.fired:
                self.fired = True
                self.set_mode(2 if g == "MODE2" else 1)
        elif self.mode == 1 and g in PRESETS:
            if now < self.pose_busy_until:
                self.cand_t = now
                self.status = f"settling {self.active_pose}..."
                return
            self.hold_frac = min(held / GESTURE_HOLD_S, 1.0)
            if held >= GESTURE_HOLD_S and not self.fired:
                self.fired = True
                self.go_preset(g)

    def calibrate(self):
        if self.yaw_last is not None:
            self.yaw_ref = self.yaw_last
            self.status = "base calibrated"

    def follow(self, pose_res, hl, P):
        if pose_res is None or not pose_res.pose_world_landmarks:
            self.status = "no pose"
            return
        wl = pose_res.pose_world_landmarks.landmark
        ix = ARM_IDX[self.arm]
        if min(wl[ix[k]].visibility for k in ("sh", "el", "wr")) < 0.5:
            self.status = "arm not visible"
            return
        yaw, shoulder, elbow, wrist = arm_angles(wl, ix)
        if yaw is not None:
            self.yaw_last = yaw
        rel_yaw = wrap180(self.yaw_last - self.yaw_ref) if self.yaw_last is not None else 0.0
        self.raw = (rel_yaw, shoulder, elbow, wrist)

        tgt = []
        for r, J in zip(self.raw, JOINTS):
            tgt.append(float(np.clip(J["offset"] + J["sign"] * J["gain"] * r, J["lo"], J["hi"])))

        grip = self.cmd[4]
        if hl is not None and P is not None:
            wr2d = pose_res.pose_landmarks.landmark[ix["wr"]]
            if math.hypot(hl.landmark[0].x - wr2d.x, hl.landmark[0].y - wr2d.y) < 0.25:
                grip = grip_from_hand(P)
        tgt.append(grip)

        self.cmd = SMOOTH * np.array(tgt) + (1 - SMOOTH) * self.cmd
        self.link.send(self.cmd)
        self.status = "following"


def draw_hud(img, ctl, stable, fingers):
    h = img.shape[0]
    fs = "".join("1" if f else "0" for f in fingers) if fingers else "-"
    lines = [
        f"MODE {ctl.mode}" + (f"  (mimic {ctl.arm} arm)" if ctl.mode == 2 else f"  (pose: {ctl.active_pose})"),
        f"gesture: {stable}   fingers T-I-M-R-P: {fs}",
        "servos: " + " ".join(f"{int(round(a)):3d}" for a in ctl.cmd),
        ctl.status,
    ]
    if ctl.mode == 2 and ctl.raw:
        lines.append("raw yaw/sh/el/wr: " + " ".join(f"{v:6.1f}" for v in ctl.raw))
    for k, t in enumerate(lines):
        cv2.putText(img, t, (10, 22 + 22 * k), FONT, 0.55, (0, 255, 0), 1, cv2.LINE_AA)
    if ctl.hold_frac > 0:
        cv2.rectangle(img, (10, h - 28), (210, h - 10), (255, 255, 255), 1)
        cv2.rectangle(img, (10, h - 28), (10 + int(200 * ctl.hold_frac), h - 10), (0, 200, 255), -1)


# ------------------------------ main ---------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--dry", action="store_true", help="no serial, print packets")
    args = ap.parse_args()

    if args.list:
        for p in list_ports.comports():
            print(p.device, "-", p.description)
        return
    if not args.port and not args.dry:
        sys.exit("Give --port COMx (see --list) or use --dry")

    link = Link(args.port, args.baud, args.dry)
    ctl = Controller(link)

    cap = cv2.VideoCapture(args.cam)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
    if not cap.isOpened():
        sys.exit("Cannot open camera")

    from pathlib import Path
    from mediapipe.tasks import python as mp_python
    from mediapipe.tasks.python import vision as mp_vision

    models_dir = Path(__file__).resolve().parent / "models"
    hand_model = models_dir / "hand_landmarker.task"
    pose_model = models_dir / "pose_landmarker_lite.task"
    if not hand_model.exists() or not pose_model.exists():
        sys.exit(f"Missing MediaPipe .task models in {models_dir}")

    hand_opts = mp_vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=str(hand_model)),
        running_mode=mp_vision.RunningMode.VIDEO,
        num_hands=2,
        min_hand_detection_confidence=0.6,
        min_hand_presence_confidence=0.5,
        min_tracking_confidence=0.5,
    )
    pose_opts = mp_vision.PoseLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=str(pose_model)),
        running_mode=mp_vision.RunningMode.VIDEO,
        min_pose_detection_confidence=0.5,
        min_pose_presence_confidence=0.5,
        min_tracking_confidence=0.5,
    )
    hands = mp_vision.HandLandmarker.create_from_options(hand_opts)
    pose = mp_vision.PoseLandmarker.create_from_options(pose_opts) if ENABLE_MODE2 else None

    class _LMList:
        __slots__ = ("landmark",)
        def __init__(self, landmark):
            self.landmark = landmark

    class _PoseRes:
        __slots__ = ("pose_landmarks", "pose_world_landmarks")
        def __init__(self, pl, pwl):
            self.pose_landmarks = pl
            self.pose_world_landmarks = pwl

    def _draw_lms(img, lms, color=(0, 255, 0)):
        ih, iw = img.shape[:2]
        for l in lms:
            cv2.circle(img, (int(l.x * iw), int(l.y * ih)), 3, color, -1)

    link.send(ctl.cmd, force=True)
    votes = deque(maxlen=7)
    t0 = time.monotonic()

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            h, w = frame.shape[:2]
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)   # NOT mirrored for processing
            mp_img = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            ts_ms = int((time.monotonic() - t0) * 1000)

            hand_res = hands.detect_for_video(mp_img, ts_ms)
            hands_lms = [_LMList(lms) for lms in (hand_res.hand_landmarks or [])]

            pose_res = None
            if ENABLE_MODE2 and ctl.mode == 2 and pose is not None:
                pr = pose.detect_for_video(mp_img, ts_ms)
                pl = _LMList(pr.pose_landmarks[0]) if pr.pose_landmarks else None
                pwl = _LMList(pr.pose_world_landmarks[0]) if pr.pose_world_landmarks else None
                pose_res = _PoseRes(pl, pwl)

            pose_wrist = None
            if pose_res is not None and pose_res.pose_landmarks:
                pose_wrist = pose_res.pose_landmarks.landmark[ARM_IDX[ctl.arm]["wr"]]
                _draw_lms(frame, pose_res.pose_landmarks.landmark, (255, 200, 0))

            hl = pick_hand(hands_lms, pose_wrist, hand_res.handedness, ctl.arm)
            P, fingers, raw_g = None, None, None
            if hl is not None:
                P = hand_points(hl, w, h)
                fingers = finger_states(P)
                raw_g = classify(fingers)
                _draw_lms(frame, hl.landmark, (0, 255, 0))

            votes.append(raw_g)
            top_g, top_n = Counter(votes).most_common(1)[0]
            stable = top_g if (top_g is not None and top_n >= 4) else None

            ctl.update_gesture(stable, time.time())
            if ENABLE_MODE2 and ctl.mode == 2 and raw_g != "MODE1":      # freeze while "exit mode 2" is shown
                ctl.follow(pose_res, hl, P)

            disp = cv2.flip(frame, 1)                   # mirror for display only
            draw_hud(disp, ctl, stable, fingers)
            cv2.imshow("Vision arm controller", disp)

            k = cv2.waitKey(1) & 0xFF
            if k == ord("q"):
                break
            elif k == ord("c"):
                ctl.calibrate()
            elif k == ord("a"):
                ctl.arm = "left" if ctl.arm == "right" else "right"
                ctl.yaw_last = None
            elif k == ord("h"):
                ctl.go_preset("HOME")
            elif k == ord("1"):
                ctl.set_mode(1)
            elif k == ord("2") and ENABLE_MODE2:
                ctl.set_mode(2)
    finally:
        hands.close()
        if pose is not None:
            pose.close()
        cap.release()
        cv2.destroyAllWindows()
        if link.ser:
            link.ser.close()


if __name__ == "__main__":
    main()

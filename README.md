# 5-DOF Vision Robotic Arm Controller

Hand-gesture vision controller for a 5-DOF robotic arm using **MediaPipe** (`HandLandmarker`), **OpenCV**, and **pyserial** on Python, paired with an **Arduino Uno** servo controller sketch.

## Project Structure

- `vision_arm_controller.py` — Webcam CV pipeline, gesture classifier, smoothing/gating logic, HUD, and serial sender.
- `arm_controller.ino` — Arduino Uno firmware receiving `S,...` / `H` serial commands and driving 5 servos with slew-rate limiting (`70 deg/s`).
- `models/` — MediaPipe `.task` models (`hand_landmarker.task`, `pose_landmarker_lite.task`).

## Hardware & Wiring (Arduino Uno)

- **Servos** (`base`, `shoulder`, `elbow`, `wrist`, `gripper`): signal pins `D3`, `D5`, `D6`, `D9`, `D10`.
- **Servo Power:** External 5–6 V power supply (do **not** power servos from the Uno 5V pin), with supply GND tied to Uno GND.
- **USB-TTL UART (`115200` baud, 8N1):**
  - `TTL TX` → Uno `RX (D0)`
  - `TTL RX` → Uno `TX (D1)`
  - `TTL GND` → Uno `GND`
  - Unplug `D0` before uploading `arm_controller.ino` over the Uno's USB port.

## Serial Protocol

ASCII newline-terminated commands at `115200` baud:

- `S,<base>,<shoulder>,<elbow>,<wrist>,<gripper>\n` — Target angles in degrees.
- `H\n` — Move to `HOME` (`90, 90, 90, 90, 60`).

Safety limits enforced in `arm_controller.ino`:
- `base`, `shoulder`, `elbow`, `wrist`: `0° – 180°`
- `gripper`: `20° – 120°`

## Mode 1 Gestures (Left-Hand Optimized)

Mode 1 is active by default (Mode 2 arm-mimic code is kept in `vision_arm_controller.py` and disabled via `ENABLE_MODE2 = False`).

Hold a gesture steady for **2.5 s** to trigger its pose. A **2.5 s** settle gate prevents switching to a new pose until the current move completes.

| Gesture | Action / Pose | `[base, shoulder, elbow, wrist, gripper]` |
| --- | --- | --- |
| Fist (no fingers) | `HOME` | `[180, 0, 0, 0, 0]` |
| Index only | `POS1` | `[180, 25, 25, 25, 25]` |
| Index + middle | `POS2` | `[180, 75, 65, 0, 35]` |
| Middle + ring + pinky | `POS3` | `[180, 75, 105, 0, 90]` |
| 4 fingers | `POS4` | `[180, 90, 90, 0, 110]` |
| Pinky only | `MODE_TOGGLE` | Toggles Mode 1 / Mode 2 (hold `6.0 s`, requires `ENABLE_MODE2 = True`) |

### Keyboard Controls (OpenCV Window)

- `q` — Quit
- `h` — Go to `HOME`
- `c` — Calibrate base yaw (for Mode 2)
- `a` — Swap tracked arm (`left` / `right`)
- `1` — Force Mode 1

## Setup & Usage

Install dependencies:

```powershell
pip install opencv-python mediapipe pyserial numpy
```

Test camera + CV without Arduino (`--dry` prints packets to console):

```powershell
python vision_arm_controller.py --dry
```

List available serial ports and run with the Arduino Uno:

```powershell
python vision_arm_controller.py --list
python vision_arm_controller.py --port COM5
```

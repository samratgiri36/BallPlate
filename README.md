# BallPlate: Ball-on-Plate Balancing Platform

**EENG 3910 final project · University of North Texas · Fall 2026**<br>
Samrat Giri, Edward Valadez, Oscar Diego · Instructor: Dr. Xinrong Li

<p align="center">
  <img src="docs/images/build.jpg" alt="The finished ball-on-plate platform: a framed plate on a center post, two servos with push rods, and the NUCLEO-L476RG on a breadboard" width="720">
</p>

A camera above the plate finds an orange golf ball. A Python and OpenCV tracker on a laptop turns the ball position into an error from the plate center and sends it over UART to an **STM32 NUCLEO-L476RG**. The board runs a **PD controller** and drives two servos with hardware PWM from **TIM2**, tilting the plate to push the ball back toward the middle.

## Demo

| PD controller (final version) | PID controller (tested, not kept) |
| :---: | :---: |
| [<img src="docs/images/pd_still.jpg" alt="Frame from the PD demo video" width="300">](docs/videos/PD_demo.mp4) | [<img src="docs/images/pid_still.jpg" alt="Frame from the PID demo video" width="300">](docs/videos/PID_demo.mp4) |
| [Watch PD_demo.mp4](docs/videos/PD_demo.mp4) (34 s) | [Watch PID_demo.mp4](docs/videos/PID_demo.mp4) (25 s) |

Two more test runs are in [`docs/videos/extra_runs`](docs/videos/extra_runs).

## How it works

```mermaid
flowchart LR
    CAM["USB camera<br/>above the plate"] --> PC["Laptop: ball_tracking.py<br/>OpenCV HSV mask, corner calibration,<br/>circularity filter, smoothing"]
    PC -- "UART 115200 baud<br/>X:x,Y:y (error, -50 to +50)" --> MCU["NUCLEO-L476RG<br/>PD control loop"]
    MCU -- "TIM2 CH1, PA0, 50 Hz" --> S1["Servo 1<br/>X axis"]
    MCU -- "TIM2 CH2, PA1, 50 Hz" --> S2["Servo 2<br/>Y axis"]
    S1 --> PLATE["Plate tilts"]
    S2 --> PLATE
    PLATE -. "ball rolls" .-> CAM
```

1. **Tracking (laptop).** Click the four plate corners once. The tracker warps the camera view into a flat 400 × 400 grid, masks the orange ball in HSV, keeps round blobs (area ≥ 300 px, circularity ≥ 0.55), smooths the position (α = 0.25) and scales the offset from the center to the range -50 to +50.
2. **Link.** Each frame it sends one line, `X:<x>,Y:<y>\n`, through the ST-LINK virtual COM port at 115200 baud.
3. **Control (STM32).** The firmware reads the line, computes a PD output per axis and sets each servo pulse around its own neutral, clamped to safe limits.
4. **Failsafe.** If no valid line arrives for 250 ms (ball lost or tracker stopped), both servos return to neutral and the controller resets.

<p align="center">
  <img src="docs/images/tracker.jpg" alt="Tracker windows: camera view with the plate outlined and the calibrated top-down grid" width="640">
</p>

## Hardware

| Part | Notes |
| --- | --- |
| STM32 NUCLEO-L476RG | Runs the control loop, PWM and UART |
| 2 × MG996R servos | One per tilt axis, driven at 50 Hz, 1 µs resolution |
| USB webcam | Mounted above the plate, read by OpenCV |
| Orange golf ball | High contrast against the dark plate |
| Handcrafted platform | 8″ × 10″ plate in a 9″ × 11″ frame, pivot about 7.5″ high, 7″ push rods, 1.5″ horns, 8½″ × 11½″ × ½″ base |

### Pins and peripherals

| Peripheral | Pins | Setting |
| --- | --- | --- |
| TIM2 PWM CH1 / CH2 | PA0 / PA1 | 80 MHz, PSC 79, ARR 19999: 1 µs tick, 20 ms period |
| USART2 | PA2 TX / PA3 RX | 115200 baud, 8N1, ST-LINK virtual COM port |
| B1 user button | PC13 | EXTI |
| LD2 LED | PA5 | GPIO output |

CubeMX screenshots are in [`firmware/cubemx_screenshots`](firmware/cubemx_screenshots).

## Control

Every received sample, for each axis:

```c
dt     = (now - prevTime) / 1000.0f;           // seconds, from HAL_GetTick()
deriv  = (error - prevError) / dt;
output = KP * error + KI * integral + KD * deriv;
Servo_SetPulse(TIM_CHANNEL_1, SERVO1_NEUTRAL - (int32_t)output);   // clamped to the servo limits
```

| | Kp | Ki | Kd | Notes |
| --- | --- | --- | --- | --- |
| **PD (final)** | 3.0 | 0 | 0.2 | Faster response, kept the ball off the edges |
| PID (tested) | 3.0 | 0.1 | 0.2 | Integral clamped to ±200 for anti-windup |

| Servo | Neutral | Range |
| --- | --- | --- |
| Servo 1 (X) | 1500 µs | 1225 to 1575 µs |
| Servo 2 (Y) | 1400 µs | 1345 to 1695 µs |

Servo 2's neutral is 1400 µs because that is where the handmade plate sits level.

### Why PD instead of PID

We built and tested a full PID, but the integral kept growing while the ball sat off-center and over-tilted the plate, especially once a servo reached its limit. Camera lag and moments of lost tracking made the accumulated error unreliable. Without the I term the platform reacted faster. The trade-off is that PD can leave a small offset from the center. More detail: [`docs/Why_we_dropped_the_I_term.pdf`](docs/Why_we_dropped_the_I_term.pdf).

## Results: PD vs. PID

We analyzed every frame of both demo videos at 10 frames per second, found the plate and the ball in each frame, and mapped the ball into plate coordinates.

<p align="center">
  <img src="docs/images/pd_vs_pid_tracking.png" alt="Top-down maps of ball positions for PD and PID, and distance from center over time" width="900">
</p>

| Measure | PD | PID |
| --- | --- | --- |
| Time at the edge (outer 5% of the plate) | **7%** | 19% |
| Average ball speed (plate widths per second) | **0.64** | 0.80 |
| Median distance from center (0 = center, 1 = edge) | ≈ 0.68 | ≈ 0.68 |

PD kept the ball off the edges more and moved it less violently. Neither version settles the ball exactly at the center. These were handheld clips with different pushes, so treat them as a comparison, not a lab measurement.

## Designed vs. built

The platform was first designed in CAD for 3D printing: a 180 × 180 mm plate on a center post with a universal joint, two servo brackets and push rods, about ±14° of tilt. The STL and STEP files are in [`hardware/cad`](hardware/cad), and the STEP files open in any CAD tool, such as Fusion 360 or SolidWorks.

Printing turned out to be too slow for our schedule (the simplest part alone was estimated at 2 h 37 min) and test prints came out rough, so we built the platform by hand from wood, cardboard, a dowel and metal rods, using the same layout.

| CAD design | Handcrafted build |
| :---: | :---: |
| <img src="docs/images/cad_preview.png" alt="CAD views of the designed platform" width="400"> | <img src="hardware/photos/final_build.jpg" alt="The handcrafted platform" width="300"> |

| | Designed | Built |
| --- | --- | --- |
| Plate | 180 × 180 mm (about 7″ square) | 8″ × 10″ in a 9″ × 11″ frame |
| Pivot height | 85 mm | about 7.5″ |
| Push rods / horns | 60 mm / 16 mm | 7″ / 1.5″ |
| Base | 160 × 150 mm | 8½″ × 11½″ × ½″ |

The bigger plate and longer linkage changed the tilt geometry, so we found the safe servo limits on the real platform and set a separate neutral and range for each servo.

## Getting started

### 1. Flash the firmware

1. Open STM32CubeIDE and choose **File > Import > Existing Projects into Workspace**.
2. Select `firmware/Ball_Balancing_System_PD_ONLY` (the final version). `firmware/Ball_Balancing_System_PID` is the PID version we compared against.
3. Build and run on the NUCLEO-L476RG over USB.
4. Connect servo 1 signal to **PA0** and servo 2 signal to **PA1**. Two servos can draw more current than the Nucleo's 5 V pin should supply, so a separate 5 to 6 V supply with a shared ground is the safer choice.

### 2. Run the tracker

```bash
cd tools
pip install -r requirements.txt
python ball_tracking.py
```

* Set the COM port at the top of the script (`COM5` by default) to the Nucleo's ST-LINK port. The camera is opened with `cv2.CAP_DSHOW`, which is for Windows. On macOS or Linux, use `cv2.VideoCapture(0)`.
* In the **Ball Tracking** window, click the plate corners in this order: top-left, top-right, bottom-right, bottom-left.
* Press **R** to redo the corners and **Q** to quit.

## Repository layout

```
BallPlate/
├── firmware/
│   ├── Ball_Balancing_System_PD_ONLY/   final STM32CubeIDE project (PD)
│   ├── Ball_Balancing_System_PID/       PID version used for comparison
│   └── cubemx_screenshots/              pinout, TIM2 PWM and USART2 settings
├── tools/
│   ├── ball_tracking.py                 OpenCV ball tracker and UART sender
│   └── requirements.txt
├── hardware/
│   ├── cad/                             STL and STEP files, assembly, print notes
│   └── photos/                          final build and a test print
└── docs/
    ├── Final_Project_Proposal.pdf / .docx
    ├── Final_Project_Report_draft.docx
    ├── Why_we_dropped_the_I_term.pdf
    ├── videos/                          PD and PID demos, extra test runs
    └── images/                          pictures used in this README
```

## Team

Samrat Giri · Edward Valadez · Oscar Diego

EENG 3910, Department of Electrical Engineering, University of North Texas. Instructor: Dr. Xinrong Li.

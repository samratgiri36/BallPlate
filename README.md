# BallPlate
EENG 3910 ball-on-plate PID project

Two-axis ball-on-plate balancing platform: an overhead camera tracks the ball with OpenCV on a PC, the PC sends `X:<x>,Y:<y>` lines over UART, and an STM32 NUCLEO-L476RG drives two MG996R servos with TIM2 PWM (50 Hz, 1.0 to 2.0 ms) to tilt the plate.

Team: Samrat Giri, Oscar Diego, Edward Valadez. Instructor: Dr. Xinrong Li.

## Repository layout

| Folder | Contents |
| --- | --- |
| `firmware/Ball_Balancing_System/` | STM32CubeIDE project: CubeMX `.ioc`, project files, linker scripts, launch config |
| `firmware/cubemx_screenshots/` | TIM2 PWM and USART2 configuration screenshots |
| `hardware/cad/` | Parametric CAD (`ballplate.py`, CadQuery), STL and STEP print files, assembly, print notes |
| `tools/` | `ball_tracking.py`: OpenCV ball tracker (HSV threshold, largest contour, enclosing circle) |
| `docs/` | Proposal, report draft, demo videos |

## Peripheral setup

| Peripheral | Pins | Setting |
| --- | --- | --- |
| TIM2 PWM CH1 / CH2 | PA0 / PA1 | PSC 79, ARR 19999: 1 µs tick, 20 ms period, 1500 µs center |
| USART2 | PA2 TX / PA3 RX | 115200 baud, 8N1 (ST-LINK virtual COM port) |
| B1 user button | PC13 | EXTI, falling edge |
| LD2 LED | PA5 | GPIO output |

## Still to add

- Firmware source (`Core/Src`, `Core/Inc`, `Core/Startup`, including `main.c`)
- Demo videos `1.mp4`, `2.mp4` and `5.mp4`

## Building

Open `firmware/Ball_Balancing_System` in STM32CubeIDE and let CubeMX regenerate the HAL `Drivers/` folder from the `.ioc` before building.

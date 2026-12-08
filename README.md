# Robotic Hand Control — EMG & Computer Vision

![Python](https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white)
![MicroPython](https://img.shields.io/badge/MicroPython-2B2728?style=flat-square&logo=micropython&logoColor=white)
![Raspberry Pi Pico](https://img.shields.io/badge/Raspberry%20Pi%20Pico-Wi--Fi-C51A4A?style=flat-square&logo=raspberrypi&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white)
![MediaPipe](https://img.shields.io/badge/MediaPipe-Hand%20Tracking-0097A7?style=flat-square)
![Project](https://img.shields.io/badge/Project-Academic%20Prototype-64748B?style=flat-square)

**A four-finger robotic hand controlled by forearm muscle activity or real-time hand tracking.**

[Overview](#overview) · [Control modes](#control-modes) · [Architecture](#system-architecture) · [Getting started](#getting-started) · [Acknowledgements](#acknowledgements)

<!-- Optional: add a photo of your prototype or a demo GIF here, once available.
![Robotic hand demonstration](docs/demo.gif)
-->

## Overview

This project was developed as part of a university course, building upon previous work initiated by **MODJBAFAN Mathieu**.

The main objective is to control an AmazingHand robotic hand using surface electromyography (EMG) signals acquired from the forearm. Muscle activity associated with flexion and extension is processed by a microcontroller and translated into motor commands by a Python application running on a computer.

As an additional objective, an alternative control system based on computer vision was implemented. A webcam tracks the user's hand and estimates finger flexion, allowing the four robotic fingers to be controlled individually without EMG input.

The project focuses on signal processing, embedded systems, communication and robotic control using an existing robotic hand platform.

## Control modes

| Mode | Program | Input | Behaviour |
| --- | --- | --- | --- |
| **01 — Discrete EMG** | [`Pilotage_V1.py`](Pilotage_V1.py) | Two EMG channels | Three predefined hand configurations |
| **02 — Continuous EMG** | [`Pilotage_V2.py`](Pilotage_V2.py) | Two EMG channels | Progressive opening and closing |
| **03 — Computer vision** | [`main.py`](main.py) | Webcam | Individual finger flexion control |

### 01 — Discrete EMG control

The first mode uses calibrated activation thresholds to switch between three hand configurations: **closed**, **neutral** and **spread open**. Flexor activation closes the hand, extensor activation spreads it open, and relaxation returns it to its neutral position.

A state machine manages the transitions. The speed of closing and spreading movements is adjusted according to the intensity of the corresponding muscle activation.

### 02 — Continuous EMG control

The second mode provides a continuous alternative to the three-state controller. Each EMG channel is normalized using its calibrated resting and contraction levels. The difference between flexor and extensor activation determines the direction and rate of movement.

- Flexor dominance progressively closes the hand.
- Extensor dominance progressively opens the hand.
- A dead zone suppresses small commands; the target position remains unchanged when the command is zero.

A continuous hand-position variable ranges from `0.0` (open) to `1.0` (closed). The target position is updated by integrating the muscle command over time, and the servo angles are obtained by linear interpolation. Servo speed also depends on command intensity.

### 03 — Computer vision control

OpenCV captures webcam frames and MediaPipe Hands detects hand landmarks. The program calculates a 2D joint angle for each of the thumb, index, middle and ring fingers and converts it into a flexion percentage between 0 and 100%.

Each flexion value is mapped to the corresponding pair of robotic servomotors. The four fingers can therefore move independently; the little finger is not used.

Two visualization windows show the tracked hand and the estimated flexion of each finger in real time.

## System architecture

```mermaid
flowchart TD
    subgraph EMG[EMG acquisition and processing]
        A[Forearm flexor and extensor EMG] --> B[Two-channel ADC]
        B --> C[Baseline removal and band-pass filtering]
        C --> D[Moving RMS calculation]
    end
    D -->|Wi-Fi / HTTP / JSON| E[PC: EMG control V1 or V2]
    subgraph CV[Computer vision]
        F[Webcam] --> G[MediaPipe hand landmarks]
        G --> H[PC: Finger flexion estimation]
    end
    E --> I[Serial servo interface / rustypot]
    H --> I
    I --> J[8 servomotors / 4 robotic fingers]
```

The EMG acquisition runs on a Wi-Fi-enabled Raspberry Pi Pico using MicroPython. The two EMG controllers run on the computer and retrieve processed signals through HTTP requests. Computer vision is an independent control path and does not require the EMG acquisition board.

### EMG signal processing

[`Acquisition_V4.py`](Acquisition_V4.py) implements the common acquisition and calibration system for both EMG control modes.

| Parameter | Configuration |
| --- | --- |
| EMG channels | 2 — flexion and extension |
| ADC inputs | GPIO 26 and GPIO 27 |
| Nominal sampling frequency | 1,000 Hz per channel |
| Digital filter | Fourth-order Butterworth band-pass, 20–150 Hz |
| Filter implementation | Two cascaded biquad sections |
| RMS window | 50 samples (50 ms at 1 kHz) |
| Communication | Wi-Fi, HTTP and JSON |
| Continuous controller target period | 20 ms (50 Hz target, not a measured update rate) |

The acquisition pipeline removes the DC baseline, applies the digital filter and calculates a moving root mean square (RMS) value. A circular buffer and incremental sum of squares are used to avoid recalculating the entire RMS window for every sample.

At the beginning of each EMG session, an OLED display guides the user through calibration: rest, flexion, extension and return to rest. The calibration estimates the baseline, resting activity, upper resting activity and contraction levels for each channel. These values are used to compute thresholds for the discrete controller and normalize muscle activation for the continuous controller.

## Repository structure

```text
.
├── Acquisition_V4.py   # MicroPython firmware: EMG acquisition, calibration and HTTP server
├── Pilotage_V1.py      # Discrete EMG controller: three hand configurations
├── Pilotage_V2.py      # Continuous EMG controller: progressive hand movement
├── main.py             # Webcam-based individual finger control
└── README.md           # Project documentation
```

## Getting started

### Hardware

- AmazingHand robotic hand with eight SCS0009 servomotors (two per finger).
- Compatible serial servo interface and power supply.
- Computer running Python.
- Wi-Fi-enabled Raspberry Pi Pico, two EMG acquisition channels with suitable electrodes, and an SSD1306 I²C OLED display (EMG modes only).
- Webcam (computer vision mode only).

### 1. Set up the Python environment on the computer

The following example uses Windows PowerShell, consistent with the serial port configuration in the source files. Python 3.11 is a suggested starting point; the exact original dependency versions have not been recorded here.

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
```

For the EMG controllers:

```powershell
python -m pip install numpy requests rustypot
```

For computer vision (in the same environment or a separate one):

```powershell
python -m pip install "numpy<2" "mediapipe==0.10.21" "opencv-contrib-python<4.12" rustypot
```

> The computer vision script uses MediaPipe's legacy Hands API (`mediapipe.python.solutions`). The version above is a compatibility suggestion, not a verified lockfile for this project. Newer MediaPipe releases may not provide that API.

### 2. Configure the robotic hand

Connect the hand to its serial interface and power supply. The three PC control scripts use `COM6` and a baud rate of `1,000,000` by default.

Update the serial port if necessary. Check the servo IDs, finger mapping, center-position offsets and movement limits against the actual hand before running any controller. These values depend on the hardware configuration.

### 3. Prepare the EMG acquisition board

This step is only required for EMG control.

1. Install MicroPython on the Wi-Fi-enabled Pico board.
2. Connect the EMG channels and OLED display according to the wiring configuration in the firmware. The OLED uses I²C bus 0, GPIO 4 (SDA) and GPIO 5 (SCL).
3. Copy `Acquisition_V4.py` and the required `ssd1306.py` MicroPython driver to the board.
4. Configure the Wi-Fi connection in `do_connect()` using your own local credentials. Never commit real credentials to a public repository.
5. Run `Acquisition_V4.py` on the board, for example through a MicroPython-compatible IDE. The board prints its IP address and starts an HTTP server on port 80.
6. Set `self.URL` in both `Pilotage_V1.py` and `Pilotage_V2.py` to the board's IP address, and ensure the computer can reach it over the local network.

### 4. Run a control mode

Run only one control program at a time.

**Discrete EMG control**

```powershell
python Pilotage_V1.py
```

**Continuous EMG control**

```powershell
python Pilotage_V2.py
```

For either EMG mode, follow the calibration instructions on the OLED display before controlling the hand. Press `Ctrl+C` to end the session; the PC program attempts to stop acquisition on the microcontroller.

**Computer vision control**

```powershell
python main.py
```

Place your hand in view of the webcam. The program displays the detected landmarks and finger-flexion estimates while sending motor commands. Press `q` in an OpenCV window to exit.

### HTTP interface

| Endpoint | Function |
| --- | --- |
| `GET /calibrate` | Run EMG calibration and return calibration parameters |
| `GET /run` | Start periodic acquisition |
| `GET /poll` | Retrieve the latest RMS values for both channels |
| `GET /stop` | Stop acquisition and reset processing buffers |
| `GET /off` | Shut down the acquisition server |

The embedded HTTP interface is intended for a trusted local network; it does not implement authentication.

## Limitations and future work

- EMG calibration depends on the user, electrode placement and signal quality.
- The two EMG control modes operate on the hand as a whole; individual finger control is provided by the computer vision mode.
- Camera-based flexion estimation uses 2D landmarks and may be affected by occlusion, perspective and lighting.
- The camera controller does not define a new safe pose when tracking is lost.
- Quantitative validation of response time, accuracy and repeatability would be useful for evaluating the different control strategies.

This is an experimental academic prototype, not a clinically validated prosthetic device. Use appropriately isolated EMG acquisition hardware designed for body-connected measurements, and verify safe movement limits before testing the robotic hand.

## Acknowledgements

- **MODJBAFAN Mathieu** — previous student whose work formed the starting point of this university project.
- **Pollen Robotics and the AmazingHand contributors** — robotic hand platform and reference servo-control examples. See the [AmazingHand repository](https://github.com/pollen-robotics/AmazingHand) and the [AmazingHand Quick Start documentation](https://wiki.seeedstudio.com/hand_amazinghand/).
- **trflorian** — [Hand Tracker](https://github.com/trflorian/hand-tracker), the reference implementation used as a starting point for the computer vision component.
- **MediaPipe, OpenCV, rustypot and MicroPython contributors** — software libraries and tools used in the project.

## License

The license for the original contributions in this repository has not yet been established. Third-party code and materials remain subject to their respective licenses and attribution requirements. See the upstream repositories above for their license information.


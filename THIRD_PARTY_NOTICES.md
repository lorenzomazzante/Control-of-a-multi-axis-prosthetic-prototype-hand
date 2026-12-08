# Third-Party Notices and Acknowledgements

This university project builds upon previous academic work and incorporates or adapts material from the following sources. The Apache License 2.0 in the root of this repository applies to original contributions and any other contributions expressly authorized for release under that license. Third-party material retains its applicable license and copyright notices.

## Previous academic work

The project continues work initiated by **MODJBAFAN Mathieu**. His contribution is gratefully acknowledged. Publication of the previous work has been authorized, as reported by the project maintainer. Any rights granted to downstream users of that work remain subject to the scope of the authorization from its rights holder(s).

## AmazingHand — Pollen Robotics

- Source: https://github.com/pollen-robotics/AmazingHand
- Software license: Apache License 2.0 (see [LICENSE](LICENSE)).
- Mechanical design license: Creative Commons Attribution 4.0 International (CC BY 4.0), https://creativecommons.org/licenses/by/4.0/.
- Relevant project files: `Pilotage_V1.py`, `Pilotage_V2.py`, and `main.py`.

The servo-control routines and configuration are based on the manufacturer's example code and documentation. The control logic has been adapted for threshold-based EMG control, continuous EMG control, and computer-vision-based finger actuation. The mechanical design is credited to the upstream project and is not relicensed by this repository.

## Hand Tracker — Florian Trautweiler

- Source: https://github.com/trflorian/hand-tracker
- Original license: https://github.com/trflorian/hand-tracker/blob/main/LICENSE
- Relevant project file: `main.py`.

The hand-tracking code was adapted to estimate individual finger flexion and command the robotic hand's servomotors. The original MIT copyright and license notice follows.

```text
MIT License

Copyright (c) 2024 Florian Trautweiler

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## External dependencies

This repository uses external libraries, including NumPy, Requests, rustypot, MediaPipe, OpenCV, MicroPython and an SSD1306 display driver. These dependencies remain subject to their respective licenses. Their source code is not included in the four project scripts as standalone library distributions.

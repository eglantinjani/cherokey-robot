# CLODY

Collision-free Labyrinth Obstacle-Dodging sYstem: a DFRobot Cherokey 4WD robot that drives through a zig-zag corridor of cardboard walls without touching them, using a single ultrasonic sensor on a servo.

![Arduino](https://img.shields.io/badge/Arduino-00878F?logo=arduino&logoColor=white)
![C++](https://img.shields.io/badge/C++-00599C?logo=cplusplus&logoColor=white)
![Ultrasonic](https://img.shields.io/badge/Ultrasonic-555555)
![State Machine](https://img.shields.io/badge/State%20Machine-555555)

**Authors:** Eglantin Jani ([@eglantinjani](https://github.com/eglantinjani)), Francesco Danisi

**Period:** November 2026

## Context

Project developed for the **Sensor Network Devices** course.

## Demo

![CLODY on the course, 3x speed](docs/images/demo.gif)

<p>
  <img src="docs/images/robot.jpg" width="45%" alt="CLODY in the cardboard corridor">
</p>

## Features

- The servo sweeps the sensor from 0 to 180° in 5° steps and fills a 37-cell distance map
- Proportional centring between the side walls
- Starts turning towards the open side before reaching the wall ahead
- State machine with three states: forward, stopped, turning
- Never turns towards a wall closer than 12 cm on the front diagonal
- Chooses the side with the median of several readings, so a single lost echo cannot decide it
- Short reverse when both front corners are blocked

## Hardware

- DFRobot Cherokey 4WD platform with four DC motors
- DFRobot RoMeo BLE board with on-board motor driver
- URM37 ultrasonic sensor in PWM mode
- Servo motor for the sensor

## Pinout

| Pin | Function | Component |
|---|---|---|
| D3 | PWM input | URM37 PWM output |
| D10 | Digital output | URM37 trigger |
| D9 | PWM output | Servo |
| D5 | PWM output | M1 speed (right motors) |
| D4 | Digital output | M1 direction |
| D6 | PWM output | M2 speed (left motors) |
| D7 | Digital output | M2 direction |

## Installation

Requirements: Arduino IDE. `sensor_test` also needs the Metro library.

1. Open the sketch in the Arduino IDE.
2. Select the board **Arduino Uno** and the RoMeo BLE serial port.
3. Upload.

## Usage

1. Upload `motor_test` and watch the wheels. If a motor turns the wrong way, change `INVERT_M1`, `INVERT_M2` or `M1_IS_LEFT`.
2. Upload `sensor_test` and check the distances on the serial monitor at 9600 baud.
3. Upload `clody`, place the robot at the start of the corridor and switch it on.

## Documentation

- [clody_presentation.pptx](docs/clody_presentation.pptx): exam presentation
- [clody_video.mp4](docs/clody_video.mp4): test runs on the course

## Versions

| Branch | Content |
|---|---|
| [`main`](../../tree/main) | Final version |
| [`exam`](../../tree/exam) | Version presented at the exam |

## Structure

```
cherokey-robot/
├── clody/clody.ino               # final code
├── motor_test/motor_test.ino     # motor direction test
├── sensor_test/sensor_test.ino   # servo and ultrasonic sensor test
└── docs/
    ├── images/                   # photo and demo
    ├── clody_presentation.pptx   # presentation
    └── clody_video.mp4           # video
```

## License

MIT

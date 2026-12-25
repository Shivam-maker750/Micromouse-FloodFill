# Micromouse – Bluetooth & Autonomous Flood Fill Robot

An ESP32-based mobile robot prototype with Bluetooth manual control and a revised autonomous grid maze-solving algorithm using Flood Fill.

## Features
- Bluetooth manual control: forward, backward, left, right and stop
- Automatic Flood Fill mode
- Front, left and right ultrasonic wall detection
- Dynamic maze mapping and path planning
- TB6612FNG motor control
- Automatic stop at the goal or on Bluetooth disconnect

## Hardware Prototype
![Front view](micromouse-front.jpeg)
![Side view](micromouse-side.jpeg)

## Components
- ESP32
- TB6612FNG motor driver
- Three ultrasonic sensors
- DC geared motors and robot chassis
- Suitable battery and power supply

## Flood Fill Algorithm
1. Detect and store walls in an 8×8 grid.
2. Assign zero cost to the goal cell.
3. Calculate cell distances using breadth-first search.
4. Move toward an accessible lower-cost cell.
5. Recalculate whenever a new wall is detected.
6. Stop when the goal is reached.

## Bluetooth Commands
| Command | Action |
|---|---|
| F | Forward |
| B | Backward |
| L | Left |
| R | Right |
| S | Stop |
| A | Autonomous Flood Fill |

## Project Files
- [ESP32 Firmware](Micromouse_Bluetooth.ino)
- [Flood Fill Planner](FloodFill.h)
- [C++ Simulation Tests](floodfill_test.cpp)

## Simulation Results
![Simulated maze route](micromouse-simulation.png)

The planner passed 200/200 generated maze simulations under ideal sensing and motion. The revised AI-assisted firmware still requires physical calibration and validation. Movement is disabled by default until configured.

## Technologies
ESP32 | Arduino IDE | Embedded C++ | Bluetooth | Flood Fill | Robotics

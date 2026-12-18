# Me-4305-Romi.github.io

# ME 4305 – Autonomous Romi Robot

Mechatronics II | Fall 2026

## Project Portfolio

[View ME 4305 Project Portfolio](https://kjaimes0007.github.io/Me-4305-Romi/)

## Project Overview

The objective of this project is to develop an autonomous
Romi robot capable of navigating a designated game track
using sensor feedback, closed-loop motor control, and
programmed maneuver sequences.

Navigation methods include line following, lane changes,
encoder-based forward and reverse motion, in-place pivot
turns, and bumper-based detection.

## Hardware

- Pololu Romi chassis kit
- STM32 Nucleo-L476RG microcontroller
- Left and right DC motors
- Quadrature encoders
- Infrared reflectance line sensor array
- Inertial measurement unit (IMU)
- Left and right bumper switch assemblies
- Battery power supply

## Program Files

### Entry Point

- `main.py` – Initializes hardware, tasks, shared
  variables, and program execution.

### Task Files

- `taskmotor.py` – Regulates motor speeds using
  closed-loop PI control.
- `taskline.py` – Processes reflectance sensor
  measurements and performs line following.
- `taskimu.py` – Controls heading-based maneuvers,
  pivot turns, lane changes, and encoder-based motion.
- `taskuser.py` – Provides the user interface for
  operation and testing.
- `tasktrack.py` – Coordinates track navigation and
  maneuver sequencing.

### Driver Files

- `motor.py` – Controls motor direction and effort.
- `encoder.py` – Measures wheel rotation and speed.
- `closedloop.py` – Implements closed-loop control.
- `IMU.py` – Provides access to IMU measurements.
- `bumper.py` – Reads bumper switch activation.

### Supporting Files

- `line_calibration.py` – Line sensor calibration.
- `line_calibration.json` – Stored line sensor
  calibration values.
- `imu_calibration.json` – Stored IMU calibration values.
- `sensor_bar_graph.py` – Line sensor testing.
- `imu_test.py` – IMU testing.

## Software Requirements

- MicroPython firmware on the STM32 Nucleo-L476RG
- Required Python modules and hardware drivers
- Line sensor and IMU calibration JSON files
- PuTTY or an equivalent serial terminal for testing

## Startup Instructions

### Computer-Assisted Testing

1. Connect the Nucleo to the computer using USB.
2. Elevate Romi so that the wheels can rotate freely.
3. Turn on Romi.
4. Verify that all required Python files and calibration
   files are available on the microcontroller.
5. Open PuTTY and select the appropriate COM port.
6. Stop any running program using Ctrl+C.
7. Perform a soft reset using Ctrl+D.
8. If the program has not started automatically, run:

   ```python
   import main
   main.main()
   ```

9. Verify that the IMU is detected and initialized.
10. Test the sensors and motors using the user interface.

### Autonomous Track Operation

The intended final operating method is to initiate
the autonomous track sequence using the blue user
button on the Nucleo. Final startup behavior must
be verified before operation.

## Calibration and Configuration

The program loads stored calibration values from
`line_calibration.json` and `imu_calibration.json`.

### Previous Verified Configuration Settings

| Parameter | Value |
|---|---:|
| Encoder ticks per wheel revolution | 1437.1 |
| Wheel radius | 0.035 m |
| Base wheel speed | 2.0 rad/s |
| Line-following gain | 0.02 |
| Motor proportional gain | 0.005 |
| First lane change turn | 45 degrees |
| Second turn heading | 10 degrees |
| Lane change starting distance | 0.5 m |

These settings are from the earlier development
configuration and are subject to final tuning.

## Verification Tests

Before autonomous operation:

1. Confirm that the IR emitters are off at startup.
2. Enable line following and verify emitter activation.
3. Disable line following and verify that the emitters
   turn off.
4. Verify the left and right motor assignments.
5. Verify the corresponding encoder assignments.
6. Test IMU heading measurements and pivot turns.
7. Verify line detection and line reacquisition.
8. Test the left and right bumper sensors.
9. Verify forward and reverse encoder-based motion.
10. Verify transitions between navigation maneuvers.
11. Verify autonomous startup.
12. Confirm that stopping the program disables the
    motors and IR emitters.

## Known Issues and Limitations

During development, inconsistent motion and
jerking were observed. Potential contributing
factors include motor control tuning, sensor
measurements, and task coordination.

Line reacquisition following wall contact, reverse
motion, and pivot turns presented an additional
navigation challenge. Small position and heading
errors could prevent the reflectance sensor array
from detecting the intended line.

Intermittent USB connection issues with the Nucleo
also complicated firmware testing and development.
The underlying cause had not been confirmed.

## Project Status

Lane changing and line following were successfully
demonstrated during preliminary development.

Final track performance, completed maneuvers, and
demonstration results are documented in the project
portfolio.

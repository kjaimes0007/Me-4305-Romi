
# ME 4305 – Autonomous Romi Robot

Mechatronics II | Fall 2026

## Project Portfolio

[View ME 4305 Project Portfolio](https://kjaimes0007.github.io/Me-4305-Romi/)

## Project Overview

The objective of this project was to develop an autonomous
Romi robot capable of navigating a designated game track
using sensor feedback, closed-loop motor control, and
programmed maneuver sequences.

Navigation methods include line following, lane changes,
encoder-based forward and reverse motion, in-place pivot
turns, heading-based navigation, and bumper detection.

## Hardware

- Pololu Romi chassis kit
- STM32 Nucleo-L476RG microcontroller
- Left and right DC motors
- Quadrature encoders
- 13-channel infrared reflectance sensor array
- BNO055 inertial measurement unit (IMU)
- Left and right bumper switch assemblies
- Battery power supply

## Program Files

### Entry Point

- `main.py` – Initializes hardware, calibration values,
  shared variables, tasks, and the cooperative scheduler.

### Task Files

- `taskmotor.py` – Regulates motor speeds using closed-loop
  proportional control during continuous navigation.
  Proportional and PI control modes are available for
  experimental motor testing.
- `taskline.py` – Processes reflectance sensor measurements,
  calculates the line centroid, and generates steering
  corrections and wheel-speed requests.
- `taskimu.py` – Controls heading-based maneuvers, pivot
  turns, lane changes, loop navigation, and encoder-based
  motion.
- `taskuser.py` – Provides the serial user interface for
  operation, parameter adjustment, and maneuver testing.
- `tasktrack.py` – Coordinates track navigation through
  a sequence of states and substates.
- `bump.py` – Monitors bumper switches and communicates
  contact and stop conditions.

### Driver and Control Files

- `motor.py` – Controls motor direction and PWM effort.
- `encoder.py` – Measures wheel position and velocity.
- `closedloop.py` – Implements proportional and PI
  control algorithms.
- `IMU.py` – Provides access to BNO055 measurements
  and calibration functions.
- `observer.py` – Implements a motor state observer
  using motor voltage and encoder position.

### Supporting Files and Dependencies

- `cotask.py` – Cooperative task scheduler.
- `line_calibration.py` – Validates, saves, and loads
  line sensor calibration values.
- `line_calibration.json` – Stored black and white
  reflectance sensor calibration values.
- `imu_calibration.json` – Stored IMU calibration values.

## Software Requirements

- MicroPython firmware compatible with the STM32
  Nucleo-L476RG.
- MicroPython `ulab` library for observer calculations.
- Cooperative scheduler library (`cotask.py`).
- Project Python files and required hardware drivers.
- Line sensor and IMU calibration JSON files.
- PuTTY or an equivalent serial terminal.

## Startup Instructions

### Computer-Assisted Testing

1. Connect the Nucleo to the computer using USB.
2. Elevate Romi so that the wheels can rotate freely
   during initial testing.
3. Turn on Romi.
4. Transfer all required Python modules and calibration
   JSON files to the microcontroller.
5. Open PuTTY and select the appropriate COM port.
6. Stop any running program using Ctrl+C.
7. Perform a soft reset using Ctrl+D.
8. If the program has not started automatically, run:

   ```python
   import main
   main.main()
   ```

9. Verify that the BNO055 is detected and that the
   terminal displays `IMU ready`.
10. Verify motor and sensor operation before placing
    Romi on the track.

### User Interface Commands

| Command | Function |
|---|---|
| H | Display help menu |
| B | Set base wheel speed |
| K | Set motor proportional gain |
| G | Set line-following proportional gain |
| F | Start line following |
| S | Stop movement |
| C | Test lane change |
| M | Test encoder-based motion |
| T | Test in-place pivot turn |
| O | Start loop maneuver |
| P | Test autonomous checkpoint 4 |
| A | Start full autonomous track sequence |
| E | Exit program |

After stopping or exiting the program, restart
the firmware as needed before beginning another trial.

### Autonomous Track Operation

Once the firmware has been initialized and the individual
subsystems have been verified, Romi can be positioned at
the starting checkpoint.

The autonomous navigation sequence can be requested
using the `A` command through the serial interface.
TaskTrack coordinates the planned maneuver sequence
using sensor feedback and completion conditions.

Successful execution of the complete track is dependent
on the final tuning and performance of each maneuver.

## Calibration and Configuration

The firmware loads stored calibration values from
`line_calibration.json` and `imu_calibration.json`
during initialization.

The reflectance sensor calibration contains black and
white ADC measurements for all 13 channels.

Line sensor recalibration can be performed by enabling
the `recalibrate` setting in `main.py` and following
the black and white surface prompts.

IMU calibration values are restored during BNO055
initialization.

### Firmware Configuration Settings

| Parameter | Value |
|---|---:|
| Encoder counts per wheel revolution | 1437.1 |
| Wheel radius | 0.035 m |
| Initial base wheel speed | 2.0 rad/s |
| Initial line-following gain | 0.02 |
| Initial shared motor proportional gain | 0.8 |
| Configured motor supply voltage | 8.651 V |
| Motor PWM frequency | 20 kHz |
| First lane-change heading | -45 degrees |
| Second lane-change heading | -10 degrees |
| Lane-change starting distance | 0.5 m |
| Loop gap crossing distance | 0.2 m |
| Heading tolerance | 5 degrees |
| Steering correction limit | 70% of base speed |

These values represent the firmware configuration.
Controller gains and base speed can be adjusted through
the serial interface during testing.

## Task Scheduling

The firmware uses cooperative multitasking to coordinate
motor control, sensor processing, navigation, and the
user interface.

| Task | Priority | Period |
|---|---:|---:|
| Bumper | 4 | 5 ms |
| User interface | 3 | 20 ms |
| Left motor | 2 | 10 ms |
| Right motor | 2 | 10 ms |
| Line following | 1 | 20 ms |
| IMU control | 1 | 20 ms |
| Track control | 1 | 20 ms |

The motor tasks are scheduled every 10 ms, while
continuous closed-loop motor speed calculations target
a 20 ms update interval.

## Verification Tests

Before autonomous operation:

1. Verify the left and right motor assignments.
2. Verify that each encoder measures its corresponding
   wheel.
3. Confirm that all 13 reflectance sensor channels
   provide valid readings.
4. Confirm that the IMU is detected and initialized.
5. Test line detection and line following.
6. Test lane-changing behavior.
7. Test IMU heading measurements and pivot turns.
8. Verify forward and reverse encoder-based motion.
9. Test the left and right bumper switches.
10. Verify transitions between navigation maneuvers.
11. Verify autonomous sequence initiation.
12. Confirm that stopping or exiting the program
    disables both motors.

## Known Issues and Limitations

During development, achieving smooth and consistent
line following was a recurring challenge. Romi
frequently exhibited side-to-side oscillation while
following the black line.

Adjustments to proportional gains, base wheel speed,
steering correction limits, and filtering were made
to improve steering stability.

Line reacquisition following wall contact, reverse
motion, and pivot turns presented an additional
navigation challenge. Small position and heading
errors could prevent the reflectance sensor array
from detecting the intended line. In addition, low batteries can greatly affect the behavior of the line sensor. Verify that batteries are charged when the line sensing seems inconsistent.

Encoder motion and in-place pivots were smooth. However, they stopped and started agressively, leading to some wheel slip. This wheel slip would accumulate into positional error and the headings would not be precise relative to the initial heading. 

Reliable integration of the individual maneuvers
into a continuous autonomous track sequence remained
a challenge.

## Project Status

Lane changing and line following were successfully
demonstrated during preliminary development.

Experimental results, design decisions, system
diagrams, demonstration videos, and final track
performance are presented in the project portfolio.

[View the complete project portfolio](https://kjaimes0007.github.io/Me-4305-Romi/)

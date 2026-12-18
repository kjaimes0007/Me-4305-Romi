from pyb import Pin, Timer, ADC, I2C, delay
from IMU import BNO055
from time import ticks_ms, ticks_diff
from motor import MotorDriver
from encoder import Encoder
from taskmotor import TaskMotor
from taskuser import TaskUser
from taskline import TaskLine 
from taskimu import TaskIMU
from line_calibration import load_calibration, save_calibration
from math import pi
import cotask

class TaskTrack:
    S0_INIT = 0 
    S1_LANE_CHANGE = 1 
    S2_LINE_FOLLOW_1 = 2
    S3_GARAGE = 3
    S4_BUMP = 4
    S5_LINE_FOLLOW_2 = 5
    S6_CUP = 6
    S7_LINE_FOLLOW_3 = 7
    S8_CIRCLE = 8
    S9_LINE_FOLLOW_4 = 9
    S10_REVERSE = 10
    S11_DONE = 11

    def __init__(self, track_command, 
                  line_enabled, change_lanes,
                  left_velocity, right_velocity, 
                  loop_enabled, imu_task, base_speed, 
                  right_bumper, left_bumper, bump_stop,
                  line_result, stop_on_line_loss,
                  garage_allowed):
        
        self.state = self.S0_INIT
        self.motion = 0
        
        # Shared commands
        self.track_command = track_command
        self.line_enabled = line_enabled
        self.change_lanes = change_lanes
        self.loop_enabled = loop_enabled
        
        # Motor velocity shares
        self.left_velocity = left_velocity
        self.right_velocity = right_velocity
        
        self.imu_task = imu_task
        self.base_speed = base_speed
        
        # Bumpers
        self.right_bumper = right_bumper
        self.left_bumper = left_bumper
        self.bump_stop = bump_stop
        
        # Distance approaching the circle
        self.circle_approach_distance = 0.475
        self.line_result = line_result
        self.stop_on_line_loss = stop_on_line_loss
        self.garage_allowed = garage_allowed

        # heading
        self.start_heading = 0
        self.target_heading = 0

    def stop(self):
        self.imu_task.cancel_loop()
        self.change_lanes.put(0)
        self.line_enabled.put(0)
        
        self.left_velocity.put(0)
        self.right_velocity.put(0)

    def heading_from_start(self, degrees):
        return (
            self.start_heading + degrees * pi / 180 + pi
        ) % (2 * pi) - pi

    def run(self):

        while True:
            
            # Read bumper switches
            right_pressed = any(pin.value() == 0 for pin in self.right_bumper)
            left_pressed = any(pin.value() == 0 for pin in self.left_bumper)
            
            bump_pressed = right_pressed or left_pressed

            # Stop if track command is cleared
            if self.state != self.S0_INIT:
                
                if(self.track_command.get() == 0
                        or self.bump_stop.get() == 1):
                    
                    self.garage_allowed.put(0)
                    self.stop()
                    self.track_command.put(0)
                    self.motion = 0
                    self.state = self.S0_INIT
                    
                    yield self.state
                    continue
               
            # Wait for command
            if self.state == self.S0_INIT:
                if self.bump_stop.get() == 1:
                    self.track_command.put(0)

                # Test the circle only
                elif self.track_command.get() == 2:
                    self.motion = 0
                    self.state = self.S8_CIRCLE
                    print("Starting CP #4 test")

                # Start the full track
                elif self.track_command.get() == 1:

                    # Record Romi's starting direction in radians.
                    self.start_heading = self.imu_task.imu.heading()

                    print(
                        "Starting heading:",
                        self.start_heading * 180 / pi,
                        "degrees"
                    )

                    # Reset values for the new track run.
                    self.garage_allowed.put(0)
                    self.line_result.put(0)
                    self.stop_on_line_loss.put(0)
                    self.motion = 0

                    # Begin line following and request the lane change.
                    self.line_enabled.put(1)
                    self.change_lanes.put(1)

                    self.state = self.S1_LANE_CHANGE
                    print("Starting CP #0-1")
            # CP #0-1: Right lane change
            elif self.state == self.S1_LANE_CHANGE:
            
                if (self.change_lanes.get() == 0
                        and self.line_enabled.get() == 1):
                    self.line_result.put(0)
                    self.stop_on_line_loss.put(1)
                
                    self.state = self.S2_LINE_FOLLOW_1
                    print("Starting CP #1-2")
                
                elif self.change_lanes.get() == 0:
                    self.stop()
                    self.state = self.S11_DONE
                
            # CP #1-2: Line following
            elif self.state == self.S2_LINE_FOLLOW_1:
               
                if self.line_result.get() == 1:
                    self.line_result.put(0)
                    self.stop_on_line_loss.put(0)
                    self.state = self.S3_GARAGE
                    print("line lost, starting garage")

                elif self.line_result.get() == 2:
                    self.stop()
                    self.track_command.put(0)
                    self.state = self.S0_INIT
                    print("Unexpected all black - track stopped")
            # CP #2-3: Garage
            elif self.state == self.S3_GARAGE:
                if self.motion == 0:
                    # Align 90 degrees right of the starting direction.
                    self.target_heading = self.heading_from_start(89)

                    if self.imu_task.turn_to_heading(self.target_heading):
                        self.motion = 1
                        print("Garage: aligning to 90 degrees")

                elif self.motion == 1:
                    # Once aligned, drive 0.15 m while holding that heading.
                    if not self.imu_task.motion_busy:

                        if self.imu_task.encoder_motion(
                                0.105,
                                target_heading=self.target_heading):

                            self.motion = 2
                            print("Garage: driving 0.11 m")

                elif self.motion == 2:
                    # Once the drive finishes, align to 180 degrees
                    # from the starting direction.
                    if not self.imu_task.motion_busy:

                        self.target_heading = self.heading_from_start(178)

                        if self.imu_task.turn_to_heading(self.target_heading):
                            self.motion = 3
                            print("Garage: aligning to 180 degrees")

                elif self.motion == 3:
                    # Once aligned, drive straight until bumper contact.
                    if not self.imu_task.motion_busy:

                        self.garage_allowed.put(1)

                        if bump_pressed:
                            self.stop()
                            self.motion = 0
                            self.state = self.S4_BUMP
                            print("Garage wall detected")

                        else:
                            self.imu_task.imu_enabled.put(1)

                            speed = self.base_speed.get()
                            error = self.imu_task.heading_error(
                                self.target_heading
                            )

                            correction = self.imu_task.heading_kp * error

                            correction = max(
                                -self.imu_task.max_heading_correction,
                                min(self.imu_task.max_heading_correction,
                                    correction)
                            )

                            self.left_velocity.put(speed + correction)
                            self.right_velocity.put(speed - correction)

                        # Wall contact, reverse, and return to the line
            elif self.state == self.S4_BUMP:

                # Keep garage contact allowed until the bumper releases.
                if not bump_pressed:
                    self.garage_allowed.put(0)

                if self.motion == 0:
                    # Reverse 0.02 m (2 cm).
                    if self.imu_task.encoder_motion(-0.02):
                        self.motion = 1
                        print("Garage: reversing 0.02 m")

                elif self.motion == 1:
                    # Once reverse finishes, pivot 90 degrees left.
                    if not self.imu_task.motion_busy:
                        self.target_heading = self.heading_from_start(89)
                        if self.imu_task.turn_to_heading(self.target_heading):
                            self.motion = 2
                            print("Cup: aligning to 90 degrees")
                elif self.motion == 2:
                    # Once the turn finishes, search forward for the line.
                    if not self.imu_task.motion_busy:
                        self.target_heading = self.imu_task.imu.heading()
                        if self.imu_task.encoder_motion(
                                0.27,
                                target_heading=self.target_heading):
                            self.motion = 0
                            self.state = self.S5_LINE_FOLLOW_2


                        # Line follow after garage
            elif self.state == self.S5_LINE_FOLLOW_2:
                self.motion = 0
                self.state = self.S6_CUP
                
            # Cup maneuver
            elif self.state == self.S6_CUP:

                if self.motion == 0:
                    # Align 90 degrees right of the starting direction.
                    self.target_heading = self.heading_from_start(-1)
                    if self.imu_task.turn_to_heading(self.target_heading):
                        self.motion = 1
                        print("Cup: aligning to 0 degrees")


                elif self.motion == 1:
                    if not self.imu_task.motion_busy:
                        self.target_heading = self.imu_task.imu.heading()
                        if self.imu_task.encoder_motion(
                                0.36,
                                target_heading=self.target_heading):
                            self.motion = 2

                elif self.motion == 2:
                    if not self.imu_task.motion_busy:
                        self.target_heading = self.imu_task.imu.heading()
                        if self.imu_task.encoder_motion(
                                -0.36,
                                target_heading=self.target_heading):
                            self.motion = 3

                elif self.motion == 3:
                    if not self.imu_task.motion_busy:
                        self.target_heading = self.heading_from_start(89)
                        if self.imu_task.turn_to_heading(self.target_heading):
                            self.motion = 4

                elif self.motion == 4:
                    if not self.imu_task.motion_busy:
                        if self.imu_task.encoder_motion(0.1):
                            self.motion = 5

                elif self.motion == 5:
                    if not self.imu_task.motion_busy:
                        self.target_heading = self.heading_from_start(179)
                        if self.imu_task.turn_to_heading(self.target_heading):
                            self.motion = 6

                elif self.motion == 6:
                    if not self.imu_task.motion_busy:

                        if self.imu_task.line_detected():
                            self.stop()
                            self.motion = 0

                            self.line_result.put(0)
                            self.stop_on_line_loss.put(0)
                            self.line_enabled.put(1)

                            self.state = self.S7_LINE_FOLLOW_3
                            print("Line found - approaching circle")

                        else:
                            self.imu_task.imu_enabled.put(1)

                            speed = self.base_speed.get()
                            self.left_velocity.put(speed)
                            self.right_velocity.put(speed)
            # Line follow toward circle
            elif self.state == self.S7_LINE_FOLLOW_3:

                if self.motion == 0:
                    self.enc1_start = self.imu_task.encoder1.get_position()
                    self.enc2_start = self.imu_task.encoder2.get_position()
                    self.approach_start_time = ticks_ms()
                    self.motion = 1
                    self.imu_task.loop_exit_heading = None

                elif self.motion == 1:

                    enc1_dis = abs(
                        (self.imu_task.encoder1.get_position()
                         - self.enc1_start)
                        / self.imu_task.ticks_per_rad
                    ) * self.imu_task.wheel_radius

                    enc2_dis = abs(
                        (self.imu_task.encoder2.get_position()
                         - self.enc2_start)
                        / self.imu_task.ticks_per_rad
                    ) * self.imu_task.wheel_radius

                    distance = (enc1_dis + enc2_dis) / 2
                    
                    # Memorize heading while approaching the circle
                    if (distance >= 0.20
                            and self.imu_task.loop_exit_heading is None):

                        self.imu_task.loop_exit_heading = (
                            self.imu_task.imu.heading()
                        )

                        print("Straight approach heading:",
                              self.imu_task.loop_exit_heading*180/pi)

                    if (self.line_enabled.get() == 0
                        or ticks_diff(ticks_ms(),
                              self.approach_start_time) > 20000):

                        self.stop()
                        self.track_command.put(0)
                        self.motion = 0
                        self.state = self.S0_INIT
                        print("Circle approach failed")

                    elif distance >= self.circle_approach_distance:
                        self.motion = 0
                        self.state = self.S8_CIRCLE
                        print("Reached CP #4")

            # CP #4: Loop
            elif self.state == self.S8_CIRCLE:

                if self.motion == 0:

                    self.imu_task.loop_completed = False
                    self.loop_enabled.put(1)
                    self.motion = 1

                elif self.motion == 1:

                    if self.loop_enabled.get() == 0:

                        self.motion = 0

                        if self.imu_task.loop_completed:

                            print("CP #4 completed successfully")

                            if self.track_command.get() == 2:
                                self.track_command.put(0)
                                self.state = self.S0_INIT

                            else:
                                self.line_result.put(0)
                                self.stop_on_line_loss.put(2)
                                self.state = self.S9_LINE_FOLLOW_4

                        else:
                            self.stop()
                            self.track_command.put(0)
                            self.state = self.S0_INIT
                            print("Loop failed - track stopped")

            # CP #5-7: Slalom and curved line !!! THIS STOPS WHEN ALL BLACK NOT ALL WHITE

            elif self.state == self.S9_LINE_FOLLOW_4:
                if self.line_result.get() == 1:
                    print("End of line section")
                    self.line_result.put(0)
                    self.stop_on_line_loss.put(0)
                    self.state = self.S10_REVERSE
            
            # CP #7-8: Reverse
            elif self.state == self.S10_REVERSE:
                if self.motion == 0:
                    if not self.imu_task.motion_busy:
                        self.target_heading = self.heading_from_start(40)
                        if self.imu_task.turn_to_heading(self.target_heading):
                            self.motion = 1

                elif self.motion == 1:
                    if not self.imu_task.motion_busy:
                        self.target_heading = self.imu_task.imu.heading()
                        if self.imu_task.encoder_motion(
                                -0.4,
                                target_heading=self.target_heading):
                            self.motion = 2

                elif self.motion == 2:
                    if not self.imu_task.motion_busy:
                        self.stop()
                        self.motion = 0
                        self.state = self.S11_DONE

            
            #End track
            elif self.state == self.S11_DONE:
            
                self.stop()
                self.track_command.put(0)
                
                print("Track stopped")
                self.state = self.S0_INIT
            
                
            yield self.state




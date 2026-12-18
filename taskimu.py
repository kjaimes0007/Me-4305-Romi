from math import pi # mandi
from time import ticks_ms, ticks_diff
from taskline import (
    read_averages, 
    normalize, 
    #sensors_on,
    #sensors_off
)
    
class TaskIMU:

    S0_WAIT = 0
    S1_TURN_RIGHT = 1 # for change lanes
    S2_TURN_LEFT = 2 # for change lanes
    S3_FIND_LINE = 3 # for change lanes
    S4_PIVOT = 4
    S5_ENCODER_MOTION = 5
    S6_DONE = 6
    S7_LOOP_FOLLOW = 7
    S8_TURN_TO_HEADING = 8

    def __init__(self, imu, line_enabled, imu_enabled, change_lanes,
                 left_velocity, right_velocity, encoder1,
                 encoder2, ticks_per_rad, wheel_radius, base_speed,
                 white, black, loop_enabled, bump_stop):
        
        

        self.imu = imu
        self.start_distance = .5
        self.line_enabled = line_enabled
        self.imu_enabled = imu_enabled
        self.change_lanes = change_lanes
        self.left_velocity = left_velocity
        self.right_velocity = right_velocity
        self.encoder1 = encoder1
        self.encoder2 = encoder2
        self.ticks_per_rad = ticks_per_rad
        self.wheel_radius = wheel_radius
        self.base_speed = base_speed
        self.white = white
        self.black = black
        self.wait_for_dis = False
        self.state = self.S0_WAIT

        # Starting heading
        self.heading_start = 0
        self.target_angle = 0
        self.pivot_direction = None
        
        #Start encoder positions
        self.enc1_start = 0
        self.enc2_start = 0
        self.target_distance = 0
        
        # Lane-change settings
        self.turn_angle = -pi/4
        self.line_angle = -pi/18

        # motion is running
        self.motion_busy = False
        
        # Loop settings
        self.loop_enabled = loop_enabled
        self.bump_stop = bump_stop
        self.loop_active = False
        self.loop_completed = False
        self.loop_heading_start = 0
        self.loop_exit_heading = None
        self.previous_heading = 0
        self.total_rotation = 0
        self.gap_distance = 0.3
        self.loop_start_time = 0
        self.gap_start_time = 0
        self.loop_phase = None
       
     
        self.loop_min_rotation = 320*pi/180
        
        # heading control
        self.target_heading = None
        self.heading_kp = 3
        self.max_heading_correction = 1
        self.heading_tolerance = 5*pi/180



    def set_wheels(self, left, right):
        self.left_velocity.put(left)
        self.right_velocity.put(right)
    
    def line_detected(self):

        readings = read_averages()

        weights = normalize(
            readings,
            self.white,
            self.black,
            min_span=300
        )

        # Check all 13 sensors
        black_count = sum(1 for value in weights if value > 0.5)
        
        #Detect line when at least 2 sensors see black
        return black_count >= 2

    def pivot(self, angle, direction):
        if self.state != self.S0_WAIT or self.wait_for_dis:
            return False
        if angle <= 0 or angle > 180:
            return False
        if direction not in ("l", "r"):
            return False

        self.target_angle = angle*pi/180
        self.heading_start = self.imu.heading()
        self.pivot_direction = direction

        self.motion_busy = True
        self.imu_enabled.put(1)
        self.state = self.S4_PIVOT 
        return True
        
    def encoder_motion(self, distance, target_heading=None):
        if self.state != self.S0_WAIT or self.wait_for_dis:
            return False

        self.target_distance = distance

        self.enc1_start = self.encoder1.get_position()
        self.enc2_start = self.encoder2.get_position()

        # None means no IMU heading correction.
        self.target_heading = target_heading

        self.motion_busy = True
        self.imu_enabled.put(1)
        self.state = self.S5_ENCODER_MOTION

        return True

    def heading_error(self, target):
        current = self.imu.heading()
        return (target - current + pi) % (2 * pi) - pi

    def turn_to_heading(self, target):
        if self.state != self.S0_WAIT or self.wait_for_dis:
            return False

        self.target_heading = target
        self.motion_busy = True
        self.imu_enabled.put(1)
        self.state = self.S8_TURN_TO_HEADING
        return True
    
    def stop(self):

        self.left_velocity.put(0)
        self.right_velocity.put(0) 
        
    def cancel_loop(self):
        self.loop_completed = False
        self.stop()
        self.line_enabled.put(0)
        self.imu_enabled.put(0)
        self.change_lanes.put(0)
        self.loop_enabled.put(0)
        self.loop_active = False
        self.motion_busy = False
        self.wait_for_dis = False
        self.state = self.S0_WAIT

    def run(self):

        while True:
            
            # Cancel loop if stopped or bumper is pressed
            if self.loop_active:

                if (self.bump_stop.get() == 1
                        or self.loop_enabled.get() == 0):

                    self.cancel_loop()

                    yield self.state
                    continue

                if self.state == self.S5_ENCODER_MOTION:
                    if ticks_diff(ticks_ms(),
                                  self.gap_start_time) > 12000:

                        self.cancel_loop()
                        print("Gap crossing timeout")

                        yield self.state
                        continue

            # Start loop maneuver
            if self.loop_enabled.get() == 1 and not self.loop_active:
                self.loop_completed = False

                if self.bump_stop.get() == 1:

                    self.loop_enabled.put(0)

                elif (self.state == self.S0_WAIT
                        and not self.wait_for_dis
                        and self.change_lanes.get() == 0
                        and self.imu_enabled.get() == 0):

                    current_heading = self.imu.heading()

                    # Use the saved straight approach heading
                    if self.loop_exit_heading is not None:
                        self.loop_heading_start = self.loop_exit_heading
                    else:
                        self.loop_heading_start = current_heading

                    self.loop_exit_heading = None
                    self.previous_heading = current_heading
                    self.total_rotation = 0
                    self.loop_debug_time = ticks_ms()

                    print("Loop starting heading:",
                          self.loop_heading_start * 180/pi)

                    self.loop_start_time = ticks_ms()
                    self.loop_active = True
                    self.motion_busy = True
                    self.loop_phase = "follow"
                   

                    self.line_enabled.put(1)

                    self.state = self.S7_LOOP_FOLLOW

                    print("Starting loop")

                else:

                    self.loop_enabled.put(0)
                    print("Another maneuver is active")

            # Cancel lane change when S is pressed
            if self.change_lanes.get() == 0 and self.state in (
                    self.S1_TURN_RIGHT,
                    self.S2_TURN_LEFT,
                    self.S3_FIND_LINE
            ):
                    self.stop()
                    self.imu_enabled.put(0)
                    
                    self.wait_for_dis = False
                    self.state = self.S0_WAIT
                    yield self.state
                    continue
            
            if self.state == self.S0_WAIT:

                if self.change_lanes.get() == 1:

                    if not self.wait_for_dis:
                        self.enc1_start = self.encoder1.get_position()
                        self.enc2_start = self.encoder2.get_position()
                        self.wait_for_dis = True

                    enc1_angle = (
                        self.encoder1.get_position()
                        - self.enc1_start
                    ) / self.ticks_per_rad

                    enc2_angle = (
                        self.encoder2.get_position()
                        - self.enc2_start
                    ) / self.ticks_per_rad

                    enc1_dis = enc1_angle * self.wheel_radius
                    enc2_dis = enc2_angle * self.wheel_radius

                    start_change = (abs(enc1_dis) + abs(enc2_dis)) / 2

                    if start_change >= self.start_distance:
                        self.wait_for_dis = False
                        
                        #Disable line following
                        self.imu_enabled.put(1)
                        self.line_enabled.put(0)
                        self.heading_start = self.imu.heading()
                        self.state = self.S1_TURN_RIGHT
                        print("Starting right turn")

                else:
                    self.wait_for_dis = False

            elif self.state == self.S1_TURN_RIGHT:

                angle = self.imu.relative_heading(
                    self.heading_start
                )

                if angle > self.turn_angle:
                    base_speed = self.base_speed.get()
                    inner = .6*base_speed
                    outer = 1*base_speed

                    self.set_wheels(outer, inner)

               

                else:
 
                    self.state = self.S2_TURN_LEFT
                    print("Starting left turn")

            elif self.state == self.S2_TURN_LEFT:

                angle = self.imu.relative_heading(
                    self.heading_start
                )

                if angle < self.line_angle:
                    base_speed = self.base_speed.get()
                    inner = .6*base_speed
                    outer = 1*base_speed

                    self.set_wheels(inner, outer)

                else:

                    self.stop()
                    self.state = self.S3_FIND_LINE
                    print("IMU: Searching for new line")

            elif self.state == self.S3_FIND_LINE:

                if self.line_detected():
                    self.stop()
                    self.change_lanes.put(0)
                    self.line_enabled.put(1)
                    self.state = self.S6_DONE
                    print("New line detected - line following resumed")

                else:
                    base_speed = self.base_speed.get()
                    self.set_wheels(base_speed, base_speed)

            elif self.state == self.S4_PIVOT:
                angle = self.imu.relative_heading(self.heading_start)
                speed = self.base_speed.get()

                if self.pivot_direction == "l":
                    if angle < self.target_angle:
                        self.set_wheels(-speed, speed)
                    else:
                        self.stop()
                        self.state = self.S6_DONE

                elif self.pivot_direction == "r":
                    if angle > -self.target_angle:
                        self.set_wheels(speed, -speed)
                    else:
                        self.stop()
                        self.state = self.S6_DONE


            elif self.state == self.S5_ENCODER_MOTION:
                enc1_dis = -(
                    (self.encoder1.get_position() - self.enc1_start)
                    / self.ticks_per_rad
                )*self.wheel_radius

                enc2_dis = -(
                    (self.encoder2.get_position() - self.enc2_start)
                    / self.ticks_per_rad
                )*self.wheel_radius

                if self.loop_active:
                    distance_traveled = (abs(enc1_dis) + abs(enc2_dis)) / 2
                else:
                    distance_traveled = (enc1_dis + enc2_dis) / 2

                if self.target_distance >= 0:
                    reached = distance_traveled >= self.target_distance
                else:
                    reached = distance_traveled <= self.target_distance
    
                
                if reached:
                    self.stop()
                    self.state = self.S6_DONE

                else:
                    speed = self.base_speed.get()

                    if self.target_distance < 0:
                        speed = -speed

                    if self.target_heading is None:
                        # Original behavior: same setpoint for both wheels
                        self.set_wheels(speed, speed)

                    else:
                        error = self.heading_error(self.target_heading)

                        correction = self.heading_kp * error

                        # Limit the size of the wheel-speed adjustment
                        correction = max(
                            -self.max_heading_correction,
                            min(self.max_heading_correction, correction)
                        )

                        left_speed = speed + correction
                        right_speed = speed - correction

                        self.set_wheels(left_speed, right_speed)

            
            elif self.state == self.S6_DONE:

                if self.loop_active and self.loop_phase == "align":

                    # Alignment finished. Start the gap-crossing drive.
                    self.state = self.S0_WAIT
                    self.imu_enabled.put(0)
                    self.motion_busy = False

                    if self.encoder_motion(
                            self.gap_distance,
                            target_heading=self.loop_heading_start):

                        self.loop_phase = "cross"
                     
                        self.gap_start_time = ticks_ms()
                        print("Loop aligned - crossing gap")

                    else:
                        self.cancel_loop()
                        print("Gap crossing could not start")

                elif self.loop_active and self.loop_phase == "cross":

                    # Gap crossing finished. Resume line following.
                    self.line_enabled.put(1)
                    self.loop_completed = True
                    self.loop_enabled.put(0)

                    self.loop_active = False
                    self.loop_phase = None

                    self.imu_enabled.put(0)
                    self.wait_for_dis = False
                    self.motion_busy = False
                    self.state = self.S0_WAIT

                    print("Gap crossed - line following resumed")

                else:
                    # Completion of a normal pivot or encoder motion.
                    self.imu_enabled.put(0)
                    self.wait_for_dis = False
                    self.motion_busy = False
                    self.state = self.S0_WAIT

            elif self.state == self.S7_LOOP_FOLLOW:

                heading = self.imu.heading()

                # Accumulate heading change across the -pi / pi wraparound.
                heading_change = (
                    (heading - self.previous_heading + pi)
                    % (2 * pi)
                ) - pi

                self.total_rotation += heading_change
                self.previous_heading = heading

                # Difference from original loop heading
                heading_error = (
                    (heading - self.loop_heading_start + pi)
                    % (2*pi)
                ) - pi

                # Check loop progress
                if ticks_diff(ticks_ms(), self.loop_debug_time) >= 500:
                    print("Rotation:", abs(self.total_rotation)*180/pi)
                    print("Heading error:", heading_error*180/pi)
                    self.loop_debug_time = ticks_ms()

                # Check whether one revolution is nearly complete
                if abs(self.total_rotation) >= self.loop_min_rotation:

                    self.stop()
                    self.line_enabled.put(0)
                    self.loop_phase = "align"

                    # turn_to_heading() accepts requests from S0_WAIT.
                    self.state = self.S0_WAIT

                    if not self.turn_to_heading(self.loop_heading_start):
                        self.cancel_loop()
                        print("Loop alignment could not start")

                elif self.line_enabled.get() == 0:
                    print("Line following disabled")
                    self.cancel_loop()

                elif ticks_diff(ticks_ms(), self.loop_start_time) > 40000:
                    print("Loop timed out")
                    self.cancel_loop()

            elif self.state == self.S8_TURN_TO_HEADING:
                error = self.heading_error(self.target_heading)
                tolerance = self.heading_tolerance

                if self.loop_active:
                    tolerance = 2*pi/180
                    
                if abs(error) <= tolerance:
                    self.stop()
                    self.state = self.S6_DONE

                else:
                    speed = self.base_speed.get()

                    if error > 0:
                        # Increase heading: turn right
                        self.set_wheels(speed, -speed)

                    else:
                        # Decrease heading: turn left
                        self.set_wheels(-speed, speed)

            yield self.state

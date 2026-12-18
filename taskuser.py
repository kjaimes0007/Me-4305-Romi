
from pyb import USB_VCP
from math import pi


class TaskUser:

    S0_INIT = 0
    S1_WAIT_FOR_INPUT = 1
    S2_DUTY_CYCLE = 2
    S3_VELOCITY = 3
    S4_KP = 4
    S5_BASE_SPEED = 5
    S6_KP_LINE = 6
    S7_ENCODER_MOTION = 7
    S8_PIVOT = 8

    def __init__(self, duty_cycle, velocity_setpoint,
                 Kp_command, control_mode, left_command,
                 right_command, exit_command, line_enabled, imu_enabled,
                 base_speed, kp_line, collect_command, change_lanes,
                 imu_task, loop_enabled=None, track_command=None):

        self.state = self.S0_INIT
        self.ser = USB_VCP()

        self.duty_cycle = duty_cycle
        self.velocity_setpoint = velocity_setpoint
        self.Kp_command = Kp_command
        self.control_mode = control_mode
        self.left_command = left_command
        self.right_command = right_command
        self.exit_command = exit_command

        # Line-following shares
        self.line_enabled = line_enabled
        self.imu_enabled = imu_enabled
        self.base_speed = base_speed
        self.kp_line = kp_line
        self.collect_command = collect_command
        self.change_lanes = change_lanes
        self.imu_task = imu_task
        self.loop_enabled = loop_enabled
        self.track_command = track_command

        self.char_buf = []
        self.char_buf2 = []
        self.char_buf3 = []
        self.line_buf = []

        self.digits = set(map(str, range(10)))
        self.term = {"\r", "\n"}

    def print_help(self):

        print("")
        print("Romi Tuning Interface Help Menu")
        print("--------------------------------")
        print("H - Print Help Menu")
        #print("V - Set Velocity (closed-loop)")
        print("B - Set Base Speed (rad/s)")
        print("K - Set K_p (closed-loop)")
        #print("1 - Original P Control")
        #print("2 - Observer P Control")
        #print("3 - Observer PI Control")
        #print("D - Set Duty Cycle Volts (open-loop)")
        #print("L - Run Lab 9 Motor Test")
        #print("R - Run Right Motor Test")
        print("G - Set Line Kp ((rad/s)/mm)")
        print("F - Start Line Following")
        print("S - Stop Line Following")
        print("C - Change Lanes Test")
        print("M - Encoder Motion Test")
        print("T - In-place Pivot Turn Test")
        print("O - Start Loop Maneuver")
        print("P - Test autonomous CP #4")
        print("A - Start full autonomous track")
        print("E - Exit Program")
        print("--------------------------------")
        print("")

    def run(self):

        while True:

            if self.state == self.S0_INIT:

                self.print_help()
                print(">:")
                self.state = self.S1_WAIT_FOR_INPUT

            elif self.state == self.S1_WAIT_FOR_INPUT:

                if self.ser.any():

                    char_in = self.ser.read(1).decode().lower()
                    if self.loop_enabled.get() == 1:
                        if char_in not in ('h', 's', 'e', '\r', '\n'):
                            print("Finish loop or press S")
                            yield self.state
                            continue
                    
                    if char_in == 'h':
                        self.print_help()
                        print(">:")

                    elif char_in == 'b':
                        self.line_buf = []
                        self.state = self.S5_BASE_SPEED
                        print("Enter Base Speed (0 to 10 rad/s)")

                    elif char_in == 'g':
                        self.line_buf = []
                        self.state = self.S6_KP_LINE
                        print("Enter Line Kp (0 to 1)")

                    elif char_in == 'f':
                        self.change_lanes.put(0)
                        self.control_mode.put(1)
                        self.line_enabled.put(1)
                        print("Line Following Started")
                        print(">:")

                    elif char_in == 's':
                        self.loop_enabled.put(0)
                        self.change_lanes.put(0)
                        self.imu_enabled.put(0)
                        self.line_enabled.put(0)
                        self.left_command.put(0)
                        self.right_command.put(0)
                        self.exit_command.put(1)
                        print("Movement Stopped")
                        print(">:")

                    elif char_in == 'c':
                        self.control_mode.put(1)
                        self.line_enabled.put(1)
                        self.change_lanes.put(1)
                        print("Changing Lanes")
                        print(">:")

                    elif char_in == 'm':
                        self.line_buf = []
                        self.state = self.S7_ENCODER_MOTION
                        print("Enter distance (m): ")

                    elif char_in == 't':
                        self.turn_direction = None
                        self.line_buf = []
                        self.state = self.S8_PIVOT
                        print("'l' left or 'r' right")
                    
                    elif char_in == 'a':

                        if (self.line_enabled.get() == 0
                                and self.imu_enabled.get() == 0
                                and self.change_lanes.get() == 0
                                and self.loop_enabled.get() == 0
                                and not self.imu_task.motion_busy):

                            self.control_mode.put(1)
                            self.track_command.put(1)

                            print("Starting full autonomous track")

                        else:
                            print("Stop current maneuver first")

                        print(">:")
                    
                    elif char_in == 'p':

                        if (self.line_enabled.get() == 0
                                and self.imu_enabled.get() == 0
                                and self.change_lanes.get() == 0
                                and self.loop_enabled.get() == 0
                                and not self.imu_task.motion_busy):

                            self.control_mode.put(1)
                            self.track_command.put(2)

                            print("Autonomous CP #4 requested")

                        else:
                            print("Stop current maneuver first")

                        print(">:")
                        
                    elif char_in == 'o':
                        if (self.line_enabled.get() == 0
                            and self.change_lanes.get() == 0):
                            
                            self.control_mode.put(1)
                            self.loop_enabled.put(1)
                            
                            print("Loop maneuver requested")
                        
                        else:
                            print("Stop current maneuver first")
                            
                        print(">:")
                            
                    elif char_in == 'd':
                        self.line_enabled.put(0)
                        self.control_mode.put(0)
                        self.char_buf = []
                        self.state = self.S2_DUTY_CYCLE
                        print("Enter Voltage (-8.6 to 8.6 V)")

                    elif char_in == 'v':
                        self.line_enabled.put(0)
                        self.char_buf2 = []
                        self.state = self.S3_VELOCITY
                        print("Enter Desired Velocity (-26 to 26 rad/s)")

                    elif char_in == 'k':
                        self.char_buf3 = []
                        self.state = self.S4_KP
                        print("Enter Desired K_p (0 to 3)")
                    
                    elif char_in == '1':
                        self.control_mode.put(1)
                        print("Mode: Original P")

                    elif char_in == '2':
                        self.control_mode.put(2)
                        print("Mode: Observer P")

                    elif char_in == '3':
                        self.control_mode.put(3)
                        print("Mode: Observer PI")
                        
                    elif char_in == 'l':
                        self.line_enabled.put(0)
                        self.imu_enabled.put(0)
                        self.left_command.put(1)
                        self.right_command.put(1)
                        print("Lab 9 test")

                    elif char_in == 'r':
                        self.line_enabled.put(0)
                        self.right_command.put(1)
                        print("Motor: RIGHT")

                    elif char_in == 'e':
                        print("Exiting Program")
                        self.loop_enabled.put(0)
                        self.change_lanes.put(0)
                        self.line_enabled.put(0)
                        self.left_command.put(0)
                        self.right_command.put(0)
                        self.exit_command.put(1)

                    elif char_in in self.term:
                        pass

                    else:
                        print("Invalid Command")
                        print(">:")

            elif self.state == self.S2_DUTY_CYCLE:

                if self.ser.any():

                    char_in = self.ser.read(1).decode().lower()

                    if char_in == 'e':
                        self.ser.write("\r\nExiting Program\r\n")
                        self.line_enabled.put(0)
                        self.exit_command.put(1)
                        self.state = self.S1_WAIT_FOR_INPUT

                    elif char_in == 's':
                        self.change_lanes.put(0)
                        self.line_enabled.put(0)
                        self.state = self.S1_WAIT_FOR_INPUT
                        self.ser.write("\r\nLine Following Stopped\r\n>:")

                    elif char_in in self.digits:
                        self.ser.write(char_in)
                        self.char_buf.append(char_in)

                    elif char_in == "-" and len(self.char_buf) == 0:
                        self.ser.write(char_in)
                        self.char_buf.append(char_in)

                    elif char_in == "." and "." not in self.char_buf:
                        self.ser.write(char_in)
                        self.char_buf.append(char_in)

                    elif char_in == "\x7f" and len(self.char_buf) > 0:
                        self.ser.write(char_in)
                        self.char_buf.pop()

                    elif char_in in self.term:

                        if len(self.char_buf) == 0:
                            self.ser.write("\r\nValue not changed\r\n")
                            print(">:")
                            self.state = self.S1_WAIT_FOR_INPUT

                        else:
                            try:
                                volts = float("".join(self.char_buf))
                                duty = volts*100/8.651
                                if -8.6 <= volts <= 8.6:
                                    self.duty_cycle.put(duty)
                                    self.ser.write(
                                        f"\r\nVoltage set to {volts}\r\n"
                                    )
                                    print(">:")
                                    self.char_buf = []
                                    self.state = self.S1_WAIT_FOR_INPUT

                                else:
                                    self.ser.write(
                                        "\r\nMust be between -8.6 and 8.6\r\n"
                                    )
                                    self.char_buf = []

                            except ValueError:
                                self.ser.write("\r\nInvalid voltage\r\n")
                                self.char_buf = []

            elif self.state == self.S3_VELOCITY:

                if self.ser.any():

                    char_in = self.ser.read(1).decode().lower()

                    if char_in == 'e':
                        self.ser.write("\r\nExiting Program\r\n")
                        self.line_enabled.put(0)
                        self.exit_command.put(1)
                        self.state = self.S1_WAIT_FOR_INPUT

                    elif char_in == 's':
                        self.change_lanes.put(0)
                        self.line_enabled.put(0)
                        self.state = self.S1_WAIT_FOR_INPUT
                        self.ser.write("\r\nLine Following Stopped\r\n>:")

                    elif char_in in self.digits:
                        self.ser.write(char_in)
                        self.char_buf2.append(char_in)

                    elif char_in == "-" and len(self.char_buf2) == 0:
                        self.ser.write(char_in)
                        self.char_buf2.append(char_in)

                    elif char_in == "." and "." not in self.char_buf2:
                        self.ser.write(char_in)
                        self.char_buf2.append(char_in)

                    elif char_in == "\x7f" and len(self.char_buf2) > 0:
                        self.ser.write(char_in)
                        self.char_buf2.pop()

                    elif char_in in self.term:

                        if len(self.char_buf2) == 0:
                            self.ser.write("\r\nValue not changed\r\n")
                            self.ser.write(">:")
                            self.state = self.S1_WAIT_FOR_INPUT

                        else:
                            try:
                                velrad = float("".join(self.char_buf2))
                                if -26 <= velrad <= 26:
                                    self.velocity_setpoint.put(velrad)
                                    self.ser.write(
                                        f"\r\nVelocity Setpoint set to {velrad}\r\n"
                                    )
                                    self.ser.write(">:")
                                    self.char_buf2 = []
                                    self.state = self.S1_WAIT_FOR_INPUT

                                else:
                                    self.ser.write(
                                        "\r\nMust be between --26 and 26\r\n"
                                    )
                                    self.char_buf2 = []

                            except ValueError:
                                self.ser.write(
                                    "\r\nInvalid Velocity Setpoint\r\n"
                                )
                                
                                self.char_buf2 = []

            elif self.state == self.S4_KP:

                if self.ser.any():

                    char_in = self.ser.read(1).decode().lower()

                    if char_in == 'e':
                        self.ser.write("\r\nExiting Program\r\n")
                        self.line_enabled.put(0)
                        self.exit_command.put(1)
                        self.state = self.S1_WAIT_FOR_INPUT

                    elif char_in == 's':
                        self.change_lanes.put(0)
                        self.line_enabled.put(0)
                        self.state = self.S1_WAIT_FOR_INPUT
                        self.ser.write("\r\nLine Following Stopped\r\n>:")

                    elif char_in in self.digits:
                        self.ser.write(char_in)
                        self.char_buf3.append(char_in)

                    elif char_in == "." and "." not in self.char_buf3:
                        self.ser.write(char_in)
                        self.char_buf3.append(char_in)

                    elif char_in == "\x7f" and len(self.char_buf3) > 0:
                        self.ser.write(char_in)
                        self.char_buf3.pop()

                    elif char_in in self.term:

                        if len(self.char_buf3) == 0:
                            self.ser.write("\r\nValue not changed\r\n")
                            self.ser.write(">:")
                            self.state = self.S1_WAIT_FOR_INPUT

                        else:
                            try:
                                Kp = float("".join(self.char_buf3))

                                if 0 <= Kp <= 3:
                                    self.Kp_command.put(Kp)
                                    self.ser.write(
                                        f"\r\nKp set to {Kp}\r\n"
                                    )
                                    self.ser.write(">:")
                                    self.char_buf3 = []
                                    self.state = self.S1_WAIT_FOR_INPUT

                                else:
                                    self.ser.write(
                                        "\r\nMust be between 0 and 3\r\n"
                                    )
                                    self.char_buf3 = []

                            except ValueError:
                                self.ser.write(
                                    "\r\nInvalid K_p Command\r\n"
                                )
                                self.char_buf3 = []

            elif self.state in (self.S5_BASE_SPEED, self.S6_KP_LINE):

                if self.ser.any():

                    char_in = self.ser.read(1).decode().lower()

                    if char_in == 's':
                        self.change_lanes.put(0)
                        self.line_enabled.put(0)
                        self.line_buf = []
                        self.state = self.S1_WAIT_FOR_INPUT
                        print("\r\nLine Following Stopped\r\n>:")

                    elif char_in == 'e':
                        self.line_enabled.put(0)
                        self.exit_command.put(1)
                        self.line_buf = []
                        self.state = self.S1_WAIT_FOR_INPUT
                        print("\r\nExiting Program")

                    elif char_in in self.digits:
                        self.line_buf.append(char_in)
                        self.ser.write(char_in)

                    elif char_in == '.' and '.' not in self.line_buf:
                        self.line_buf.append(char_in)
                        self.ser.write(char_in)

                    elif char_in in ('\x7f', '\b') and self.line_buf:
                        self.line_buf.pop()
                        self.ser.write('\b \b')

                    elif char_in in self.term:

                        try:
                            value = float(''.join(self.line_buf))

                            if self.state == self.S5_BASE_SPEED:

                                if not 0 <= value <= 10:
                                    raise ValueError

                                self.base_speed.put(value)
                                print("\r\nBase Speed set to", value, "rad/s")

                            else:

                                if not 0 <= value <= 1:
                                    raise ValueError

                                self.kp_line.put(value)
                                print("\r\nLine Kp set to", value)

                        except ValueError:
                            print("\r\nInvalid value; setting unchanged")

                        self.line_buf = []
                        self.state = self.S1_WAIT_FOR_INPUT
                        print(">:")

            elif self.state == self.S7_ENCODER_MOTION:
                if self.ser.any():
                    char_in = self.ser.read(1).decode().lower()

                    if char_in == 's':
                        self.line_buf = []
                        self.state = self.S1_WAIT_FOR_INPUT
                        print("\r\nEncoder Motion cancelled")
                        print(">:")

                    elif char_in == 'e':
                        self.line_buf = []
                        self.line_enabled.put(0)
                        self.imu_enabled.put(0)
                        self.exit_command.put(1)
                        self.state = self.S1_WAIT_FOR_INPUT
                        print("\r\nExiting Program")

                    elif char_in in self.digits:
                        self.line_buf.append(char_in)
                        self.ser.write(char_in)

                    elif char_in == '.' and '.' not in self.line_buf:
                        self.line_buf.append(char_in)
                        self.ser.write(char_in)

                    elif char_in == '-' and len(self.line_buf) == 0:
                        self.line_buf.append(char_in)
                        self.ser.write(char_in)

                    elif char_in in ('\x7f', '\b') and self.line_buf:
                        self.line_buf.pop()
                        self.ser.write('\b \b')

                    elif char_in in self.term:
                        try:
                            distance = float(''.join(self.line_buf))
                            if self.imu_task.encoder_motion(distance):
                                self.control_mode.put(1)
                                self.line_enabled.put(0)
                                print("\r\nEncoder motion started:", distance, "m")

                            else:
                                print("\r\nTaskIMU busy, motion not started")

                        except ValueError:
                            print("\r\nInvalid distance")

                        self.line_buf = []
                        self.state = self.S1_WAIT_FOR_INPUT
                        print(">:")


            elif self.state == self.S8_PIVOT:
                if self.ser.any():
                    char_in = self.ser.read(1).decode().lower()

                    if char_in == 's':
                        self.line_buf = []
                        self.state = self.S1_WAIT_FOR_INPUT
                        print("\r\nTurn cancelled")
                        print(">:")

                    elif self.turn_direction is None:
                        if char_in in ('l','r'):
                            self.turn_direction = char_in
                            print("direction:", char_in.upper())
                            print("enter angle (0-180 degrees)")
                            
                        elif char_in in self.term:
                            pass
                        else:
                            print("enter L or R, S to cancel")

                    elif char_in in self.digits:
                        self.line_buf.append(char_in)
                        self.ser.write(char_in)

                    elif char_in == '.' and '.' not in self.line_buf:
                        self.line_buf.append(char_in)
                        self.ser.write(char_in)

                    elif char_in in ('\x7f', '\b') and self.line_buf:
                        self.line_buf.pop()
                        self.ser.write('\b \b')

                    elif char_in in self.term:
                        if self.line_buf:
                            try:
                                degrees = float(''.join(self.line_buf))

                                if 0 < degrees <= 180:

                                    if self.imu_task.pivot(degrees, self.turn_direction):
                                        self.control_mode.put(1)
                                        self.line_enabled.put(0)
                                        print("\r\Turn motion started:", degrees, "degrees")

                                    else:
                                        print("\r\nTaskIMU busy, motion not started")

                                else:
                                    print("\r\nAngle must be between 0 and 180")

                            except ValueError:
                                print("\r\nInvalid angle")

                            self.line_buf = []
                            self.state = self.S1_WAIT_FOR_INPUT
                            print(">:")
            yield self.state

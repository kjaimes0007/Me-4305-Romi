
from time import ticks_ms, ticks_diff, ticks_add
from closedloop import ClosedLoop, PIController
from array import array


class TaskMotor:
    S0_INIT = 0
    S1_START_TRIAL = 1
    S2_COLLECT_DATA = 2
    S3_DATA_BUF = 3
    S4_STOP = 4
    S5_LINE_FOLLOW = 5

    def __init__(self, motor, encoder, observer, duty_cycle, inputs,
                 control_mode, velocity_setpoint, Kp_command,
                 ticks_per_rad, motor_name="Motor", abort_command=None,
                 line_enabled=None, line_velocity=None, imu_enabled=None,
                 record_data=True, bump_stop=None):

        self.motor = motor
        self.encoder = encoder
        self.observer = observer
        self.duty_cycle = duty_cycle
        self.inputs = inputs
        self.control_mode = control_mode
        self.velocity_setpoint = velocity_setpoint
        self.Kp_command = Kp_command
        self.ticks_per_rad = ticks_per_rad
        self.motor_name = motor_name
        self.abort_command = abort_command
        self.record_data = record_data
        self.bump_stop = bump_stop

        # Lab 0x06 line-following shares
        self.line_enabled = line_enabled
        self.line_velocity = line_velocity
        self.last_line_sample = 0

        #Lab 0x07
        self.imu_enabled = imu_enabled

        self.state = self.S0_INIT

        # Test timing
        self.sample_time = 20
        self.trial_time = 1000
        self.start_time = 0
        self.last_sample_time = 0

        self.wait = 1000
        self.stop = 0

        # Measured battery voltage
        self.supply_voltage = 8.651

        # Proportional controller
        self.controller = ClosedLoop(
            Kp=0.0005,
            Vmin=-self.supply_voltage,
            Vmax=self.supply_voltage
        )

        # Discrete PI controller
        self.pi_controller = PIController(
            Kp=0.1875,
            Ki_s=0.075,
            Vmin=-self.supply_voltage,
            Vmax=self.supply_voltage
        )

        # Values held constant during each trial
        self.active_mode = 0
        self.active_setpoint = 0
        self.active_kp = 0.01
        self.active_effort = 0

        # Data buffers for Lab 0x05 motor trials
        self.max_sample = 110
        self.sample_index = 0
        self.send_index = 0

        self.time_array = array('I', [0] * self.max_sample)
        self.setpoint_array = array('f', [0.0] * self.max_sample)
        self.velocity_array = array('f', [0.0] * self.max_sample)
        self.voltage_array = array('f', [0.0] * self.max_sample)
        self.estimated_vel_array = array('f', [0.0] * self.max_sample)

    def run(self):

        while True:

            # Bump stop
            if self.bump_stop is not None:
                if self.bump_stop.get() == 1:
                    self.motor.set_effort(0)
                    self.motor.disable()
                    yield self.state
                    continue

            current = ticks_ms()

            if self.state == self.S0_INIT:

                self.motor.set_effort(0)
                self.motor.disable()
                self.encoder.zero()

                self.state = self.S1_START_TRIAL

            elif self.state == self.S1_START_TRIAL:

                # Start continuous line following if requested
                if (self.line_enabled is not None and self.line_enabled.get() == 1) or \
                    (self.imu_enabled is not None and self.imu_enabled.get() == 1):

                    self.observer.reset(-self.encoder.get_position()/self.ticks_per_rad)
                    self.controller.Kp = self.Kp_command.get()

                    self.motor.set_effort(0)
                    self.motor.enable()

                    self.last_line_sample = current
                    self.state = self.S5_LINE_FOLLOW

                # Otherwise run the original motor test
                elif self.inputs.get() == 1:

                    self.sample_index = 0
                    self.send_index = 0
                    self.inputs.put(0)

                    # Save settings for this trial
                    self.active_mode = self.control_mode.get()
                    self.active_setpoint = self.velocity_setpoint.get()
                    self.active_kp = self.Kp_command.get()
                    self.active_effort = self.duty_cycle.get()

                    # Update proportional gain
                    self.controller.Kp = self.active_kp
                    self.pi_controller.Kp = self.active_kp

                    # Reset controller, encoder and observer
                    self.pi_controller.reset()
                    self.encoder.zero()
                    self.observer.reset(0)

                    # Print test information
                    print("Start Trial")
                    print("Motor: {}".format(self.motor_name))

                    if self.active_mode == 1:
                        print("Control: Original P")

                    elif self.active_mode == 2:
                        print("Control: Observer P")

                    elif self.active_mode == 3:
                        print("Control: Observer PI")
                        print("Ki_s: {}".format(self.pi_controller.Ki_s))

                    else:
                        print("Control: Open Loop")

                    print("Setpoint: {}".format(
                        self.active_setpoint))
                    print("Kp: {}".format(self.active_kp))
                    print("Motor period (ms): {}".format(
                        self.sample_time))
                    print("Duration (ms): {}".format(
                        self.trial_time))
                    print("Battery voltage (V): {}".format(
                        self.supply_voltage))
                    print("Voltage limits (V): {}, {}".format(
                        -self.supply_voltage,
                        self.supply_voltage))

                    print(
                        "time (ms),"
                        "Setpoint (rad/s),"
                        "Velocity (rad/s),"
                        "Voltage (V),"
                        "Estimated Velocity (rad/s)"
                    )

                    # Begin trial
                    self.motor.enable()

                    if self.active_mode in (1, 2, 3):
                        self.motor.set_effort(0)
                    else:
                        self.motor.set_effort(
                            self.active_effort)

                    self.start_time = current
                    self.last_sample_time = current
                    self.state = self.S2_COLLECT_DATA

            elif self.state == self.S2_COLLECT_DATA:

                # Stop immediately if an abort is requested
                if (self.abort_command is not None
                        and self.abort_command.get() == 1):

                    self.motor.set_effort(0)
                    self.motor.disable()
                    print("Trial Aborted")
                    self.state = self.S1_START_TRIAL

                # Stop when trial duration is reached
                elif ticks_diff(
                        current, self.start_time
                        ) >= self.trial_time:

                    self.motor.set_effort(0)
                    self.motor.disable()
                    self.stop = current
                    if self.record_data:
                        self.state = self.S3_DATA_BUF
                    else:
                        self.state = self.S4_STOP

                # Collect encoder measurements
                elif ticks_diff(
                        current, self.last_sample_time
                        ) >= self.sample_time:

                    self.encoder.update()
                    trial_time = ticks_diff(
                        current, self.start_time)

                    position_rad = -self.encoder.get_position()/self.ticks_per_rad
                    velocity = -self.encoder.get_velocity()/self.ticks_per_rad # rad/s
                    yhat = self.observer.output()
                    estimated_vel = yhat[0,0]

                    # Original proportional control
                    if self.active_mode == 1:

                        voltage = self.controller.update(
                            self.active_setpoint,
                            velocity
                        )

                    # Proportional control with observer feedback
                    elif self.active_mode == 2:

                        voltage = self.controller.update(
                            self.active_setpoint,
                            estimated_vel
                        )

                    # Discrete PI with observer feedback
                    elif self.active_mode == 3:

                        voltage = self.pi_controller.update(
                            self.active_setpoint,
                            estimated_vel
                        )

                    # Open-loop control
                    else:

                        voltage = (
                            self.active_effort / 100
                        ) * self.supply_voltage

                    voltage = max(-self.supply_voltage, min(self.supply_voltage, voltage))
                    effort = (voltage/self.supply_voltage)* 100
                    self.motor.set_effort(effort)

                    # Store measurements
                    if self.sample_index < self.max_sample:

                        index = self.sample_index

                        self.time_array[index] = trial_time
                        self.setpoint_array[index] = self.active_setpoint
                        self.velocity_array[index] = velocity
                        self.voltage_array[index] = voltage
                        self.estimated_vel_array[index] = estimated_vel

                        self.observer.update(voltage, position_rad)
                        self.sample_index += 1
                        self.last_sample_time = ticks_add(
                            self.last_sample_time, self.sample_time
                        )

                    else:

                        self.motor.set_effort(0)
                        self.motor.disable()
                        print("Trial Failed: Buffer Full")
                        self.state = self.S1_START_TRIAL

            elif self.state == self.S3_DATA_BUF:

                if self.send_index < self.sample_index:

                    index = self.send_index

                    print("{},{},{},{},{}".format(
                        self.time_array[index],
                        self.setpoint_array[index],
                        self.velocity_array[index],
                        self.voltage_array[index],
                        self.estimated_vel_array[index]
                    ))

                    self.send_index += 1

                else:

                    print("Trial Complete")
                    self.stop = current
                    self.state = self.S4_STOP

            elif self.state == self.S4_STOP:

                self.motor.set_effort(0)
                self.motor.disable()

                if ticks_diff(
                        current, self.stop
                        ) >= self.wait:

                    self.state = self.S1_START_TRIAL

            # ------------------------------------------
            # Lab 0x06: Continuous line-following control
            # ------------------------------------------

            elif self.state == self.S5_LINE_FOLLOW:

                # Stop if line following is disabled
                if ((self.line_enabled is None or self.line_enabled.get() == 0) and (self.imu_enabled is None or self.imu_enabled.get() == 0)) or (self.abort_command is not None and self.abort_command.get() == 1):

                    self.motor.set_effort(0)
                    self.motor.disable()

                    self.state = self.S1_START_TRIAL

                # Update closed-loop speed control every 20 ms
                elif ticks_diff(
                        current, self.last_line_sample
                        ) >= self.sample_time:

                    self.encoder.update()
                    position_rad = -self.encoder.get_position()/self.ticks_per_rad
                    velocity = -self.encoder.get_velocity()/self.ticks_per_rad

                    yhat = self.observer.output()
                    estimated_vel = yhat[0,0]
                    # Read the latest wheel-speed setpoint
                    setpoint = self.line_velocity.get()

                    # Update proportional gain
                    self.controller.Kp = self.Kp_command.get()

                    # Calculate motor voltage
                    voltage = self.controller.update(
                        setpoint,
                        velocity
                    )

                    voltage = max(
                        -self.supply_voltage,
                        min(self.supply_voltage, voltage)
                    )

                    # Convert voltage to duty cycle
                    effort = (
                        voltage / self.supply_voltage
                    ) * 100

                    self.motor.set_effort(effort)
                    self.observer.update(voltage, position_rad)
                    self.last_line_sample = current

            yield self.state

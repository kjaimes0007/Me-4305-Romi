from pyb import Pin, Timer, ADC, I2C, delay
from IMU import BNO055
from tasktrack import TaskTrack
from motor import MotorDriver
from encoder import Encoder
from observer import Observer
from taskmotor import TaskMotor
from taskuser import TaskUser
from taskline import TaskLine #, sensors_on, sensors_off
from taskimu import TaskIMU
from line_calibration import load_calibration, save_calibration
from bump import TaskBump
import cotask


# Timer 2 for both motor PWM signals
tim2 = Timer(2, freq=20_000)

# Timer 3 for Encoder 1
tim3 = Timer(3, period=0xFFFF, prescaler=0)

# Timer 1 for Encoder 2
tim1 = Timer(1, period=0xFFFF, prescaler=0)


# Create Motor 1
motor1 = MotorDriver(
    Pin.cpu.B3, Pin.cpu.B6, Pin.cpu.C5, tim2, 2
)
# Create Motor 2
motor2 = MotorDriver(
    Pin.cpu.A15, Pin.cpu.C6, Pin.cpu.C8, tim2, 1
)

# Create Encoder 1
encoder1 = Encoder(tim1, Pin.cpu.A8, Pin.cpu.A9)

# Create Encoder 2
encoder2 = Encoder(tim3, Pin.cpu.B4, Pin.cpu.B5)

# Create Observer 1
observer1 = Observer()

# Create Observer 2
observer2 = Observer()

# Line Sensor
sensor = [
    ADC(Pin.cpu.B1),
    ADC(Pin.cpu.C4),
    ADC(Pin.cpu.A6),
    ADC(Pin.cpu.A5),
    ADC(Pin.cpu.C0),
    ADC(Pin.cpu.A7),
    ADC(Pin.cpu.C1),
    ADC(Pin.cpu.B0),
    ADC(Pin.cpu.C3),
    ADC(Pin.cpu.A4),
    ADC(Pin.cpu.A1),
    ADC(Pin.cpu.A0),
    ADC(Pin.cpu.C2),
]

# Right bumper switches
bmp0 = Pin(Pin.cpu.B12, Pin.IN, Pin.PULL_UP)
bmp1 = Pin(Pin.cpu.B11, Pin.IN, Pin.PULL_UP)
bmp2 = Pin(Pin.cpu.B2, Pin.IN, Pin.PULL_UP)

# Left bumper switches
bmp3 = Pin(Pin.cpu.B15, Pin.IN, Pin.PULL_UP)
bmp4 = Pin(Pin.cpu.B14, Pin.IN, Pin.PULL_UP)
bmp5 = Pin(Pin.cpu.B13, Pin.IN, Pin.PULL_UP)

right_bumper = (bmp0, bmp1, bmp2)
left_bumper = (bmp3, bmp4, bmp5)

# nucleo blue button
start_button = Pin(Pin.cpu.C13, Pin.IN)

class TaskShare:
    def __init__(self, initial_value=0):
        self.value = initial_value

    def put(self, new_value):
        self.value = new_value

    def get(self):
        return self.value

def read_values():
        return [adc.read() for adc in sensor]

def main():
    # Start with IR emitters off
    #sensors_off()
    
    # keep motors off during calibration
    motor1.set_effort(0)
    motor2.set_effort(0)
    motor1.disable()
    motor2.disable()

    channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]
    min_span = 300
    recalibrate = False

    def get_averages(sample=100):
        totals = [0]*13

        for _ in range(sample):
            readings = read_values()
            for index, reading in enumerate(readings):
                totals[index] = totals[index] + reading

        return [total//sample for total in totals]

    if recalibrate:
        # sensors_on()

        input("Place sensors over Black, then hit ENTER")
        black_averages = get_averages()

        input("Place sensors over White, then hit ENTER")
        white_averages = get_averages()

        # sensors_off()

        calibration = {
            "channels": channels,
            "black": black_averages,
            "white": white_averages,
        }

        save_calibration(
            "line_calibration.json",
            calibration,
            channels,
            min_span
        )

    calibration = load_calibration(
        "line_calibration.json",
        channels,
        min_span
    )

    white = calibration["white"]
    black = calibration["black"]
    
    # Shared values for motor control
    duty_cycle = TaskShare(0)
    velocity_setpoint = TaskShare(0)
    
    # Separate velocity setpoints for line following
    left_velocity = TaskShare(0)
    right_velocity = TaskShare(0)
    control_mode = TaskShare(1)
    Kp_command = TaskShare(0.8)

    # Shared motor commands
    left_command = TaskShare(0)
    right_command = TaskShare(0)
    exit_command = TaskShare(0)
    bump_stop = TaskShare(0)
    
    # Shared commands for line following
    line_enabled = TaskShare(0)
    imu_enabled = TaskShare(0)
    change_lanes = TaskShare(0)
    loop_enabled = TaskShare(0)
    track_command = TaskShare(0)
    
    base_speed = TaskShare(2.0)
    kp_line = TaskShare(0.02)
    collect_command = TaskShare(0)

    line_result = TaskShare(0)
    stop_on_line_loss = TaskShare(0)
    garage_allowed = TaskShare(0)
    
    # Initialize I2C1
    i2c = I2C(1, I2C.CONTROLLER, baudrate=100000)

    # Check IMU connection
    print("I2C devices:", i2c.scan())

    if 0x28 not in i2c.scan():
        raise RuntimeError("BNO055 not detected")

    # Initialize IMU
    imu = BNO055(i2c)
    imu.initialize()

    # Restore saved calibration
    imu.load_calibration("imu_calibration.json")

    print("IMU ready")

     # Encoder conversion
    # Replace with measured encoder ticks per wheel revolution
    TICKS_PER_WHEEL_REV = 1437.1

    ticks_per_rad = TICKS_PER_WHEEL_REV / (2 * 3.14159265)
    
    #Romie wheel radius in meter
    wheel_radius = 0.035  

    previous_button = start_button.value()
  
    # Create left motor task
    left_motor_task = TaskMotor(
        motor1,
        encoder1,
        observer1,
        duty_cycle,
        left_command,
        control_mode,
        velocity_setpoint,
        Kp_command,
        ticks_per_rad,
        motor_name="Left Motor",
        abort_command=exit_command,   
        line_enabled=line_enabled,
        line_velocity=left_velocity,
        imu_enabled=imu_enabled,
        record_data=True,
        bump_stop = bump_stop
    )

    # Create right motor task
    right_motor_task = TaskMotor(
        motor2,
        encoder2,
        observer2,
        duty_cycle,
        right_command,
        control_mode,
        velocity_setpoint,
        Kp_command,
        ticks_per_rad,
        motor_name="Right Motor",
        abort_command=exit_command,
        line_enabled=line_enabled,
        line_velocity=right_velocity,
        imu_enabled=imu_enabled,
        record_data=False,
        bump_stop = bump_stop
    )
    
   
    
    # Create line-following task
    line_task = TaskLine(
        left_velocity,
        right_velocity,
        white,
        black,
        line_enabled,
        base_speed,
        kp_line,
        ticks_per_rad,
        imu_enabled=imu_enabled,
        loop_enabled = loop_enabled,
        line_result=line_result,
        stop_on_line_loss=stop_on_line_loss,
    )

    # Lab 0x07 IMU controller
    imu_task = TaskIMU(
        imu, 
        line_enabled,
        imu_enabled,
        change_lanes,
        left_velocity, 
        right_velocity, 
        encoder1,
        encoder2, 
        ticks_per_rad, 
        wheel_radius, 
        base_speed,
        white, 
        black,
        loop_enabled=loop_enabled,
        bump_stop=bump_stop,
    )
    
    track_task = TaskTrack(
        track_command,
        line_enabled,
        change_lanes,
        left_velocity,
        right_velocity,
        loop_enabled,
        imu_task,
        base_speed,
        right_bumper,
        left_bumper,
        bump_stop,
        line_result,
        stop_on_line_loss,
        garage_allowed,
    )
      
    # Create user interface task
    user_task = TaskUser(
        duty_cycle,
        velocity_setpoint,
        Kp_command,
        control_mode,
        left_command,
        right_command,
        exit_command,
        line_enabled,
        imu_enabled,
        base_speed,
        kp_line,
        collect_command,
        change_lanes,
        imu_task,
        loop_enabled=loop_enabled,
        track_command = track_command
    )
    
    # Create bumper task
    bump_task = TaskBump(
        right_bumper,
        left_bumper,
        bump_stop,
        garage_allowed,
        track_command,
    )
    
    # Create left motor cotask
    left_task = cotask.Task(
        left_motor_task.run(),
        name="Left Motor Task",
        priority=2,
        period=10,
        profile=False
    )

    # Create right motor cotask
    right_task = cotask.Task(
        right_motor_task.run(),
        name="Right Motor Task",
        priority=2,
        period=10,
        profile=True
    )
   

    # Create user cotask
    user_interface_task = cotask.Task(
        user_task.run(),
        name="User Task",
        priority=3,
        period=20,
        profile=True
    )
    
    # Create line-following cotask
    line_follow_task = cotask.Task(
        line_task.run(),
        name="Line Following Task",
        priority=1,
        period=20,
        profile=True
        )

    imu_control_task = cotask.Task(
        imu_task.run(),
        name="IMU Control Task",
        priority=1,
        period=20,
        profile=True
    ) 
    
    track_control_task = cotask.Task(
        track_task.run(),
        name="Track Task",
        priority=1,
        period=20,
        profile=True
    )
    
    # Create bumper cotask
    bumper_control_task = cotask.Task(
        bump_task.run(),
        name = "Bumper Task",
        priority = 4,
        period = 5,
        profile = True
    )
    
    # Add tasks to scheduler
    cotask.task_list.append(bumper_control_task)
    cotask.task_list.append(left_task)
    cotask.task_list.append(right_task)
    cotask.task_list.append(user_interface_task)
    cotask.task_list.append(line_follow_task)
    cotask.task_list.append(imu_control_task)
    cotask.task_list.append(track_control_task)

    # Run scheduler
    try:
        while exit_command.get() == 0:
            button_now = start_button.value()
            if previous_button == 1 and button_now == 0:

                # Only start when no track is already requested
                # and the bumper stop is not active.
                if track_command.get() == 0 and bump_stop.get() == 0:
                    base_speed.put(6)
                    kp_line.put(.5)
                    track_command.put(1)
                    print("Blue button: starting track")

            previous_button = button_now

            if loop_enabled.get() == 1 or track_command.get() !=0:
                if user_task.ser.any():
                    char_in = user_task.ser.read(1).decode().lower()
                    
                    if char_in in ('s', 'e'):
                        loop_enabled.put(0)
                        line_enabled.put(0)
                        imu_enabled.put(0)
                        change_lanes.put(0)
                        exit_command.put(1)
                        break
                    
            cotask.task_list.pri_sched()

    except KeyboardInterrupt:
        print("Program interrupted")

    finally:
        # Stop both motors safely
        motor1.set_effort(0)
        motor1.disable()

        motor2.set_effort(0)
        motor2.disable()
        
        # Turn off IR emitters
        #sensors_off()

        print("Motors stopped")

    #print(cotask.task_list.profile())


if __name__ == '__main__':
    main()

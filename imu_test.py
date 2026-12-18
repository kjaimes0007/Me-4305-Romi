
from pyb import Pin, I2C
from time import sleep_ms
from IMU import BNO055

# Release IMU reset
reset = Pin(Pin.cpu.C9, Pin.OUT_PP)
reset.high()

sleep_ms(700)

# Configure I2C pins first
scl = Pin(Pin.cpu.B8, Pin.AF_OD, alt=4)
sda = Pin(Pin.cpu.B9, Pin.AF_OD, alt=4)

# Initialize I2C
i2c = I2C(1, I2C.CONTROLLER, baudrate=100000)

sleep_ms(100)

print("I2C devices:", i2c.scan())

sleep_ms(100)

# Create and initialize IMU
imu = BNO055(i2c)
imu.initialize()

print("Rotate Romi left and right by hand")

for i in range(30):

    heading = imu.heading()
    yaw = imu.yaw_rate()

    print(
        "Heading: {:.3f} rad | Yaw rate: {:.3f} rad/s"
        .format(heading, yaw)
    )

    sleep_ms(200)



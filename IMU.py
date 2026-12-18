
from micropython import const
from struct import unpack_from
from math import pi
from pyb import delay


class BNO055:

    DEV_ADDR = const(0x28)

    CHIP_ID = const(0x00)
    PAGE_ID = const(0x07)
    GYRO_Z = const(0x18)
    EUL_HEADING = const(0x1A)
    CALIB_STAT = const(0x35)
    UNIT_SEL = const(0x3B)
    OPR_MODE = const(0x3D)
    PWR_MODE = const(0x3E)

    CONFIG_MODE = const(0x00)
    IMUPLUS_MODE = const(0x08)

    CAL_PROF_START = const(0x55)
    CAL_PROFILE_LEN = const(22)

    def __init__(self, i2c):
        self.i2c = i2c
        self.buf = bytearray(2)

    def read_byte(self, register):
        return self.i2c.mem_read(
            1, self.DEV_ADDR, register
        )[0]

    def write_byte(self, register, value):
        self.i2c.mem_write(
            bytes([value]),
            self.DEV_ADDR,
            register
        )

    def read_signed16(self, register):
        data = self.i2c.mem_read(
            2, self.DEV_ADDR, register
        )
        return unpack_from("<h", data)[0]

    def initialize(self):

        chip_id = self.read_byte(self.CHIP_ID)

        if chip_id != 0xA0:
            raise RuntimeError("BNO055 not detected")

        # Enter configuration mode
        self.write_byte(self.OPR_MODE, self.CONFIG_MODE)
        delay(25)

        # Select register page 0
        self.write_byte(self.PAGE_ID, 0)
        delay(5)

        # Normal power mode
        self.write_byte(self.PWR_MODE, 0)
        delay(10)

        # Degrees and degrees/second
        self.write_byte(self.UNIT_SEL, 0x00)

        # Enable IMUPLUS fusion mode
        self.write_byte(self.OPR_MODE, self.IMUPLUS_MODE)
        delay(30)

        print("BNO055 initialized")

    def heading(self):
        raw = self.read_signed16(self.EUL_HEADING)
        return raw / 16.0 * pi / 180.0

    def yaw_rate(self):
        raw = self.read_signed16(self.GYRO_Z)
        return raw / 16.0 * pi / 180.0
    
    def load_calibration(self, filename="imu_calibration.json"):
        import json

        with open(filename, "r") as f:
            data = json.load(f)

        if isinstance(data, dict):
            if data.get("mode") != "IMUPLUS":
                raise ValueError("Incorrect IMU calibration mode")

            if data.get("mounting") != "flat_underneath_romi":
                raise ValueError("Incorrect IMU mounting configuration")

            profile = data.get("profile")
        else:
            # Also accepts your original 22-byte list
            profile = data

        if not isinstance(profile, list) or len(profile) != 22:
            raise ValueError("Invalid IMU calibration profile")

        if any(type(x) is not int or x < 0 or x > 255
               for x in profile):
            raise ValueError("Invalid calibration byte")

        self.write_byte(self.OPR_MODE, self.CONFIG_MODE)
        delay(25)

        try:
            self.i2c.mem_write(
                bytes(profile),
                self.DEV_ADDR,
                self.CAL_PROF_START
            )
        finally:
            self.write_byte(self.OPR_MODE, self.IMUPLUS_MODE)
            delay(30)

        print("IMU calibration loaded")
        
    def save_calibration(self, filename="imu_calibration.json"):
        import json

        system, gyro, accel, mag = self.calibration_status()

        if gyro != 3 or accel != 3:
            raise RuntimeError("Calibrate gyro and accelerometer first")

        self.write_byte(self.OPR_MODE, self.CONFIG_MODE)
        delay(25)

        try:
            profile = list(
                self.i2c.mem_read(
                    self.CAL_PROFILE_LEN,
                    self.DEV_ADDR,
                    self.CAL_PROF_START
                )
            )
        finally:
            self.write_byte(self.OPR_MODE, self.IMUPLUS_MODE)
            delay(30)

        data = {
            "mode": "IMUPLUS",
            "mounting": "flat_underneath_romi",
            "profile": profile
        }

        with open(filename, "w") as f:
            json.dump(data, f)

        print("IMU calibration saved")

    def calibration_status(self):
        status = self.read_byte(self.CALIB_STAT)

        system = (status >> 6) & 3
        gyro = (status >> 4) & 3
        accel = (status >> 2) & 3
        mag = status & 3

        return system, gyro, accel, mag

    def relative_heading(self, heading_start):
        heading = self.heading()

        return (
            (heading_start - heading + pi)
            % (2 * pi)
        ) - pi

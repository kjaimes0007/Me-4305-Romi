from pyb import Pin, Timer
from time import ticks_us, ticks_diff
from math import pi

class Encoder:

    def __init__(self, tim, chA_pin, chB_pin):
        self.tim = tim
        self.chA_pin = chA_pin
        self.chB_pin = chB_pin

        self.chA = self.tim.channel(1, Timer.ENC_AB, pin=self.chA_pin)
        self.chB = self.tim.channel(2, Timer.ENC_AB, pin=self.chB_pin)

        self.prev_count = self.tim.counter()
        self.period = self.tim.period()
        self.prev_time = ticks_us()
        self.position = 0
        self.delta = 0
        self.dt = 0
        
        


    def update(self):
        self.count = self.tim.counter()
        self.delta = self.count - self.prev_count
        self.time = ticks_us()
        self.dt = ticks_diff(self.time, self.prev_time)

        if self.delta > self.period/2:
            self.delta = self.delta - (self.period + 1)
        elif self.delta < -self.period/2:
            self.delta = self.delta + (self.period + 1)
        
        self.position = self.position + self.delta
        self.prev_count = self.count
        self.prev_time = self.time

    def get_position(self):
        return self.position

    def get_position_rad(self):
        return self.position*(2*pi/1437.1)

    def get_velocity(self):
        if self.dt == 0:
            return 0
        return self.delta/(self.dt/1000000)

    def get_velocity_rad(self):
        return self.get_velocity()*(2*pi/1437.1)
    
    def zero(self):
        self.position = 0
        self.prev_count = self.tim.counter()
        self.prev_time = ticks_us()
        self.delta = 0
        self.dt = 0


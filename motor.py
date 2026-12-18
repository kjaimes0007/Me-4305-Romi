from pyb import Pin, Timer

class MotorDriver:

    def __init__(self, pwm_pin: Pin, dir_pin: Pin,
                 nslp_pin: Pin, tim: Timer, chan: int):

        # Store a copy of each input parameter as an attribute
        self._dir_pin = Pin(dir_pin, mode=Pin.OUT_PP)
        self._nslp_pin = Pin(nslp_pin, mode=Pin.OUT_PP)
        self._pwm_chan = tim.channel(chan,
                                     pin=pwm_pin,
                                     mode=Timer.PWM,
                                     pulse_width_percent=0)
                                          
    def enable(self):
        #Set effort to zero so the motor does not move when enabled
        self._pwm_chan.pulse_width_percent(0)
        
        #Enables the motor driver
        self._nslp_pin.high()
    
    def disable(self):
        #Disables the motor driver
        self._nslp_pin.low()
        
    def set_effort(self, effort: float):
        #Set the motor effort between -100 to 100 percent
        if effort > 100:
            effort = 100
            
        elif effort < -100:
            effort = -100
        
        #Positive effort moves the motor forward
        if effort > 0:
            self._dir_pin.low()
            self._pwm_chan.pulse_width_percent(effort)
            
        #Negative effort moves the motor backwards
        elif effort < 0:
            self._dir_pin.high()
            self._pwm_chan.pulse_width_percent(-effort)
            
        else:
            self._pwm_chan.pulse_width_percent(0)

# Code in the following block will run when this file is run as a script, but not when used as a module in other files.
if __name__ == "__main__":
    
    # Both motors use Timer 2 but use different channels
    pwm_tim = Timer(2, freq=20_000)


    # Enable both motor drivers
    motor1.enable()
    motor2.enable()

    # Test the motors
    motor1.set_effort(42)
    motor2.set_effort(-42)
import pyb
#from pyb import Pin

# IR emitter power control
#ir1 = pyb.Pin(pyb.Pin.cpu.A10, pyb.Pin.OUT_PP)
#ir2 = pyb.Pin(pyb.Pin.cpu.B10, pyb.Pin.OUT_PP)

#def sensors_on():
#    ir1.high()
#    ir2.high()

#def sensors_off():
#    ir1.low()
#    ir2.low()
    
# Start with emitters OFF
#sensors_off()

# --------------------------------------------------
# Sensor setup
# --------------------------------------------------

# ADC pins for the 13 line sensors
adc1 = pyb.ADC(pyb.Pin.cpu.B1)
adc2 = pyb.ADC(pyb.Pin.cpu.C4)
adc3 = pyb.ADC(pyb.Pin.cpu.A6)
adc4 = pyb.ADC(pyb.Pin.cpu.A5)
adc5 = pyb.ADC(pyb.Pin.cpu.C0)
adc6 = pyb.ADC(pyb.Pin.cpu.A7)
adc7 = pyb.ADC(pyb.Pin.cpu.C1)
adc8 = pyb.ADC(pyb.Pin.cpu.B0)
adc9 = pyb.ADC(pyb.Pin.cpu.C3)
adc10 = pyb.ADC(pyb.Pin.cpu.A4)
adc11 = pyb.ADC(pyb.Pin.cpu.A1)
adc12 = pyb.ADC(pyb.Pin.cpu.A0)
adc13 = pyb.ADC(pyb.Pin.cpu.C2)

# Group ADC objects together
adcs = (adc1, adc2, adc3, adc4, adc5,
        adc6, adc7, adc8, adc9, adc10,
        adc11, adc12, adc13)

# Sampling timer (5,000 samples per second)
# timer = pyb.Timer(4, freq=5000)


# --------------------------------------------------
# Read sensor averages
# --------------------------------------------------

def read_averages(samples=10):
    # Collect 10 readings from each sensor
    totals = [0] * 13

    for _ in range(samples):
        for index, adc in enumerate(adcs):
            totals[index] += adc.read()

    return [total / samples for total in totals]


# --------------------------------------------------
# Normalize sensor readings
# --------------------------------------------------

def normalize(readings, white, black, min_span=50):
    weights = []

    for i in range(13):
        span = black[i] - white[i]

        # Check calibration values
        if span < min_span:
            raise ValueError("Invalid calibration")

        # Normalize each sensor reading
        value = (readings[i] - white[i]) / span

        # Keep values between 0 and 1
        value = max(0.0, min(1.0, value))

        weights.append(value)

    return weights
        
        


# --------------------------------------------------
# Calculate line centroid
# --------------------------------------------------

def calculate_centroid(weights):

    # Sensor positions in millimeters
    # Reverse if sensor 1 is on Romi's left
    positions = [24, 20, 16, 12, 8, 4, 0,
                 -4, -8, -12, -16, -20, -24]

    total_weight = sum(weights)

    # No line detected
    if total_weight < .03:
        return None

    weighted_sum = 0

    for i in range(13):
        weighted_sum += positions[i] * weights[i]

    return weighted_sum / total_weight


# --------------------------------------------------
# Line-following task
# --------------------------------------------------
class TaskLine:

    S0_INIT = 0
    S1_WAIT = 1
    S2_FOLLOW_LINE = 2
    S3_DONE = 3

    def __init__(self, left_velocity,
                 right_velocity, white, black, 
                 line_enabled, base_speed, 
                 kp_line, ticks_per_rad,
                 imu_enabled=None, loop_enabled=None,
                 line_result=None, stop_on_line_loss=None):

        self.state = self.S0_INIT

        self.left_velocity = left_velocity
        self.right_velocity = right_velocity

        self.white = white
        self.black = black

        # Shared commands from TaskUser
        self.line_enabled = line_enabled
        self.base_speed = base_speed
        self.kp_line = kp_line
        self.imu_enabled = imu_enabled
        self.loop_enabled = loop_enabled
        self.line_result = line_result
        self.stop_on_line_loss = stop_on_line_loss
        
        # Convert rad/s to encoder ticks/s
        self.ticks_per_rad = ticks_per_rad

        self.centroid = None
        self.last_centroid = 0.0
        self.lost_count = 0
        self.filtered_correction = 0.0
        self.debug_time = pyb.millis()
        # Data collection
        self.time_data = []
        self.centroid_data = []
        self.start_time = None
        self.max_samples = 100
       

    def stop(self):
        self.filtered_correction = 0.0
        self.left_velocity.put(0)
        self.right_velocity.put(0)

    def run(self):

        while True:

            if self.state == self.S0_INIT:

                self.stop()
                self.state = self.S1_WAIT

            elif self.state == self.S1_WAIT:

                if self.line_enabled.get() == 1:
                    self.lost_count = 0
                    self.last_centroid = 0.0
                    self.filtered_correction = 0.0
                    self.state = self.S2_FOLLOW_LINE

            elif self.state == self.S2_FOLLOW_LINE:
                if self.line_enabled.get() == 0:
                    
                   # IMU controls emitters during lane changes
                    if self.imu_enabled is None or self.imu_enabled.get() == 0:
                       # sensors_off()
                        self.stop()
                        
                    self.state = self.S1_WAIT

                else:

                    try:
                        readings = read_averages()
                        
                        weights = normalize(
                            readings,
                            self.white,
                            self.black,
                            min_span=300
                        )

                        average_weight = sum(weights)/len(weights)
                        all_black = average_weight > .8
                        steering_weights = weights
                        
                        if pyb.elapsed_millis(self.debug_time) >= 500:
                           
                            self.debug_time = pyb.millis()
                        
                        if self.loop_enabled is not None:
                            if self.loop_enabled.get() == 1:
                                all_black = False

                        if all_black:
                            print ("All black detected")
                            self.stop()
                            self.line_result.put(2)
                            # Disable line following after detecting all black
                            self.line_enabled.put(0)
                            
                            # Turn off IR emitters
                            #sensors_off()
                            
                            self.state = self.S1_WAIT

                        else:
                            self.centroid = calculate_centroid(steering_weights)
                            
                            if self.loop_enabled.get() == 1:
                                if pyb.elapsed_millis(self.debug_time) >= 500:
                                    self.debug_time = pyb.millis()
                            
                            # Record centroid while following the line
                            if self.start_time is None:
                                self.start_time = pyb.millis()

                            if len(self.time_data) < self.max_samples:
                                elapsed = pyb.elapsed_millis(self.start_time)
                                self.time_data.append(elapsed)
                                self.centroid_data.append(self.centroid)
    
                            if self.centroid is None:
                                self.lost_count += 1
                                mode = self.stop_on_line_loss.get()
                                
                                # Slalom recovery
                                if mode == 2 and self.lost_count < 30:
                                    speed = 0.5 * self.base_speed.get()
                                    
                                    # Steer toward the last known line position
                                    if self.last_centroid > 2:
                                        correction = 0.7 * speed

                                    elif self.last_centroid < -2:
                                        correction = -0.7 * speed

                                    else:
                                        correction = 0

                                    self.left_velocity.put(speed - correction)
                                    self.right_velocity.put(speed + correction)

                                else:

                                    limit = 30 if mode == 2 else 10

                                    if self.lost_count >= limit:

                                        self.stop()

                                        if mode in (1, 2):
                                            self.line_result.put(1)
                                            self.line_enabled.put(0)
                                            self.state = self.S1_WAIT
                                            print("Line lost")
                            else:
                                self.lost_count = 0
                                self.last_centroid = self.centroid
                                base = self.base_speed.get()
                                kp = self.kp_line.get()
                               
                                # Calculate desired steering correction
                                correction = kp*self.centroid
                                
                                # Limit excessive steering
                                max_correction = 0.7*base
                                correction = max(-max_correction, 
                                                 min(max_correction, correction))
                                
                                # Smooth steering correction
                                self.filtered_correction = (
                                    0.7*self.filtered_correction
                                    + 0.3*correction
                                )
                                
                                # Calculate wheel speeds
                                left_rad = base - self.filtered_correction
                                right_rad = base + self.filtered_correction

                                # Update motor setpoints in rad/s
                                self.left_velocity.put(left_rad)
                                self.right_velocity.put(right_rad)


                    except Exception:

                        self.stop()
                        #sensors_off()
                        self.line_enabled.put(0)
                        self.state = self.S1_WAIT
                        raise

            elif self.state == self.S3_DONE:
                self.stop()

                if self.line_enabled.get() == 0:
                    self.state = self.S1_WAIT

            yield self.state
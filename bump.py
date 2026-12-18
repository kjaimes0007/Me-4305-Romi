
class TaskBump:
    def __init__(self, right_bumper, left_bumper, 
                 bump_stop, garage_allowed, track_command):
        self.right_bumper = right_bumper
        self.left_bumper = left_bumper
        self.bump_stop = bump_stop
        self.garage_allowed = garage_allowed
        self.track_command = track_command
        # Temporary stop for testing
        self.testing_mode = True
        
    def run(self):
        
        while True:
            
            # Normal bumper contact
            right_pressed = any(pin.value() == 0 for pin in self.right_bumper)
            left_pressed = any(pin.value() == 0 for pin in self.left_bumper)
            
            # Emergency stop detection
            right_stop = all(pin.value() == 0 for pin in self.right_bumper)
            left_stop = all(pin.value() == 0 for pin in self.left_bumper)
            
            if (self.track_command.get() != 0
                    and self.garage_allowed.get() == 0):
                if right_stop or left_stop:
                    if self.bump_stop.get() == 0:
                        self.bump_stop.put(1)
                        print("Emergency stop activated.")
            
            # Temporary stop during testing
                elif right_pressed or left_pressed:
                
                    if self.bump_stop.get() == 0:
                        self.bump_stop.put(1)
                        print("Bumper hit! Romi stopped.")
                    
            yield 0
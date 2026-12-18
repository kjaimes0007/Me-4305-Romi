class ClosedLoop:

    def __init__(self, Kp, Vmin, Vmax):
        self.Kp = Kp
        self.Vmin = Vmin
        self.Vmax = Vmax

    def update(self, setpoint, measurement):
        # Calculate the velocity error
        error = setpoint - measurement

        # Calculate the requested motor voltage
        voltage = self.Kp * error

        # Limit the voltage
        if voltage > self.Vmax:
            voltage = self.Vmax

        elif voltage < self.Vmin:
            voltage = self.Vmin

        return voltage


class PIController:

    def __init__(self, Kp, Ki_s, Vmin, Vmax):
        self.Kp = Kp
        self.Ki_s = Ki_s
        self.Vmin = Vmin
        self.Vmax = Vmax
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def update(self, setpoint, measurement):

        # Calculate velocity error
        error = setpoint - measurement

        # Calculate requested voltage
        Vreq = self.Kp * error + self.integral

        # Limit the voltage
        Vlim = max(self.Vmin, min(self.Vmax, Vreq))

        # Calculate saturation residual
        residual = Vreq - Vlim

        # Anti-windup
        if error * residual <= 0:
            self.integral += self.Ki_s * error

        return Vlim


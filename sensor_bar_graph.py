# Standalone Lab 0x06 sensor test for PuTTY. Run with motors disabled and with
# the cooperative scheduler stopped. Delay and printing loops are allowed here.
# Edit main() to construct YOUR driver and bind read_values to its ADC-reading
# method. It must return 13 raw readings or averages using the same acquisition
# method/configuration as calibration and line following. No driver API is fixed.

from pyb import USB_VCP, delay, ADC, Pin
from line_calibration import load_calibration

def make_frame(values, channels, centroid, full_scale=4095, width=36):
    if len(values) != 13 or len(channels) != 13:
        raise ValueError("Expected all 13 channel readings")
    if centroid is None:
        centroid_text = "No Line Detected"
    else:
        centroid_text = "{:.2f} mm".format(centroid)
        
    lines = ["Romi ADC readings (0-4095); q to quit", "Centroid: "+ centroid_text, "Ch  Reading  Bar"]
    for channel, value, in zip(channels, values):
        size = int(width * min(full_scale, max(0, value)) / full_scale)
        lines.append("{:2d}  {:7.1f}  |{}{}|".format(
            channel, value, "#" * size, " " * (width - size)))
    # Cursor home and clear each row; fixed-width bars replace the old frame.
    frame = "\x1b[H"
    for row in lines:
        frame += "\x1b[2K" + row + "\r\n"
    return frame


def plot_adc(read_values, channels, white, black, refresh_ms=100):
    vcp = USB_VCP()
    vcp.write("\x1b[2J\x1b[H")  # Clear screen once; home cursor on each refresh.
    try:
        while True:
            if vcp.any():
                command = vcp.read()
                if command and (b"q" in command or b"Q" in command):
                    break
            values = read_values()
            weights = normalize(values, white, black, min_span=300)
            centroid = calculate_centroid(weights)
            vcp.write(make_frame(values, channels, centroid))   
            delay(refresh_ms)  # Display refresh rate, not ADC sample frequency.
    except KeyboardInterrupt:
        pass
    finally:
        vcp.write("\r\nSensor display stopped.\r\n")


def main():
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
    # STUDENT ADAPTER: import and construct your driver here with all 13 pins.
    # For example, if your own object is named sensor and its method read_raw:
    # read_values = sensor.read_raw  # Bind the method; do not call it here.
    def read_values():
        return [adc.read() for adc in sensor]
    channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]
    min_span = 300
    calibration = load_calibration(
        "line_calibration.json",
        channels,
        min_span,
    )
    white = calibration["white"]
    black = calibration["black"]
    plot_adc(read_values, channels, white, black)


# --------------------------------------------------
# Normalize sensor readings
# --------------------------------------------------

def normalize(readings, white, black, min_span=50):
    weights = []

    for i in range(13):
        span = black[i] - white[i]

        # Check calibration values
        if span <= min_span:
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
    positions = [-24, -20, -16, -12, -8, -4, 0,
                 4, 8, 12, 16, 20, 24]

    total_weight = sum(weights)

    # No line detected
    if total_weight == 0:
        return None

    weighted_sum = 0

    for i in range(13):
        weighted_sum += positions[i] * weights[i]

    return weighted_sum / total_weight



if __name__ == "__main__":
    main()


"""Collect one serial dataset, save it as CSV, and create a plot.

This is starter code rather than a complete Lab 0x04 solution. It shows a
robust pattern for one command and one dataset. Students will need to adapt the
command sequence, expected messages, and test loop to match their firmware.
"""

from datetime import datetime
from time import monotonic

from matplotlib import pyplot
from serial import Serial, SerialException


# Serial-port settings. Change SERIAL_PORT to the VCP assigned by the computer.
SERIAL_PORT = "COM3"
BAUDRATE = 115_200
SERIAL_TIMEOUT = 0.25

# This example requests one left-motor dataset using the required Lab 0x04 menu.
# Single-character commands are sent as soon as they are chosen; they do not
# need a line ending. Students will extend this into the duty-cycle and
# two-motor command sequence. A multicharacter numeric value does need the line
# ending expected by the firmware so that it knows when entry is complete.
START_COMMAND = "l"
NUMERIC_LINE_ENDING = "\r"
LEFT_TESTS = [
    ("Step4_P_Original_V2", "l", 2, 0.8, "1"),
    ("Step4_P_Original_V10", "l", 10, 0.8, "1"),
    ("Step5_P_Observer_V2", "l", 2, 0.8, "2"),
    ("Step5_P_Observer_V10", "l", 10, 0.8, "2"),
    ("Step6_PI_Observer_V2", "l", 2, 0.1875, "3"),
    ("Step6_PI_Observer_V10", "l", 10, 0.1875, "3"),
]


# The firmware should print this marker on its own line after the last data row.
# Using an explicit marker is more reliable than assuming that a quiet serial
# port means the dataset is complete.
END_MARKER = "Trial Complete"

# Stop waiting and report an error instead of hanging forever if the firmware
# does not respond or stops transmitting partway through a dataset.
#
# monotonic() returns a steadily increasing time in seconds. Its starting value
# is arbitrary, so it is not used as a date or time of day. Subtracting an old
# reading from a new reading gives the elapsed time without being affected if
# the computer's clock is adjusted while the program is running.
FIRST_RESPONSE_TIMEOUT = 30.0
BETWEEN_LINES_TIMEOUT = 5.0


def cleaned_fields(line):
    """Return stripped comma-separated fields after removing a comment."""
    content = line.split("#", 1)[0].strip()
    if not content:
        return []

    fields = []
    for field in content.split(","):
        fields.append(field.strip())

    return fields

def wait_for_text(ser, expected_text, timeout=10.0):
    """Print incoming serial lines until expected_text is received."""
    waiting_since = monotonic()

    while True:
        raw_line = ser.readline()

        if not raw_line:
            if monotonic() - waiting_since >= timeout:
                raise TimeoutError(
                    f"Did not receive {expected_text!r} within {timeout} seconds."
                )
            continue

        line = raw_line.decode("utf-8", errors="replace").strip()
        print(f"Romi: {line}")

        if expected_text.lower() in line.lower():
            return

def collect_dataset(ser):
    """Read one headed numeric dataset, ending at END_MARKER.

    Status and prompt lines before the CSV header are displayed and ignored.
    After the header is found, malformed rows are reported and skipped rather
    than terminating the whole collection.
    """
    headers = None
    columns = None
    serial_line_number = 0
    # Save one reading from the monotonic clock. Later readings are compared
    # with this one to determine how many seconds have elapsed.
    waiting_since = monotonic()

    while True:
        raw_line = ser.readline()

        # readline() returns b"" when its short serial timeout expires. Keep
        # polling until the longer application timeout has also expired.
        if not raw_line:
            timeout = (FIRST_RESPONSE_TIMEOUT if headers is None
                       else BETWEEN_LINES_TIMEOUT)
            if monotonic() - waiting_since >= timeout:
                if headers is None:
                    raise TimeoutError("No CSV header was received.")
                raise TimeoutError("Serial data stopped before the end marker.")
            continue

        waiting_since = monotonic()
        serial_line_number += 1
        line = raw_line.decode("utf-8", errors="replace").strip()

        if line == END_MARKER:
            break

        fields = cleaned_fields(line)
        if not fields:
            continue

        # The first comma-separated line is treated as the CSV header. Lines
        # printed before it may contain prompts, acknowledgements, or metadata.
        if headers is None:
            if not line.startswith("time (ms),"):
                print(f"Serial message: {line}")
                continue

            headers = fields
            columns = []
            for header in headers:
                columns.append([])
            print(f"CSV header received: {', '.join(headers)}")
            continue

        # Ignore extra fields, as in HW 0, but reject rows that do not contain
        # enough values for every named column.
        if len(fields) < len(headers):
            print(f"Rejected serial line {serial_line_number}: "
                  f"expected {len(headers)} values, received {len(fields)}")
            continue

        try:
            values = []
            for field in fields[:len(headers)]:
                values.append(float(field))
        except ValueError:
            print(f"Rejected serial line {serial_line_number}: "
                  "one or more fields are not numeric")
            continue

        for column, value in zip(columns, values):
            column.append(value)

    if headers is None:
        raise ValueError("The end marker arrived before a CSV header.")
    if not columns[0]:
        raise ValueError("The dataset did not contain any valid numeric rows.")

    return headers, columns


def save_csv(filename, headers, columns):
    """Save the collected columns using the received header labels."""
    with open(filename, "w", encoding="utf-8", newline="") as csv_file:
        csv_file.write(",".join(headers) + "\n")
        for row in zip(*columns):
            formatted_values = []
            for value in row:
                formatted_values.append(f"{value:.12g}")
            csv_file.write(",".join(formatted_values) + "\n")


def save_plot(filename, headers, columns, run_name):
    """Plot every response column against the first collected column."""
    figure, axes = pyplot.subplots(2,1,sharex=True)
    
    time_ms = columns[headers.index("time (ms)")]
    time = [value/1000 for value in time_ms]

    setpoint = columns[headers.index("Setpoint (rad/s)")]
    velocity = columns[headers.index("Velocity (rad/s)")]
    voltage = columns[headers.index("Voltage (V)")]

    axes[0].plot(time, setpoint, label="Setpoint")
    axes[0].plot(time, velocity, label="Measured Velocity")
    axes[0].set_ylabel("Velocity (rad/s)")
    axes[0].legend()
    axes[0].grid(True)

    axes[1].plot(time, voltage, label="Voltage")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Voltage (V)")
    axes[1].grid(True)
    
    figure.suptitle(run_name.replace("_"," "))
    figure.tight_layout()
    figure.savefig(filename, dpi=200)
    pyplot.close(figure)


def main():
    """Collect, save, and plot one response from the configured serial port."""
    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
  
    
    print(f"Opening {SERIAL_PORT} at {BAUDRATE} baud")
    try:
        # The context manager closes the port even if collection raises an
        # exception or the user interrupts the program.
        with Serial(SERIAL_PORT,
                    baudrate=BAUDRATE,
                    timeout=SERIAL_TIMEOUT) as ser:
            print("Discarding any unread serial data")
            ser.reset_input_buffer()

            print("Checking communication with the Romi")
            ser.write(b"h")
            ser.flush()
            wait_for_text(ser, "Romi Tuning Interface Help Menu")

            for run_name, motor_command, setpoint, kp, mode in LEFT_TESTS:
                csv_filename = f"{timestamp}_{run_name}.csv"
                plot_filename = f"{timestamp}_{run_name}.png"
                
                print(f"Configuring {run_name}")
                ser.write(b"v")
                ser.flush()

                wait_for_text(ser, "Enter Desired Velocity")

                setpoint_text = f"{setpoint:g}{NUMERIC_LINE_ENDING}"
                print(f"Sending Velocity Setpoint: {setpoint_text!r}")
                ser.write(setpoint_text.encode("utf-8"))
                ser.flush()

                # 4. Do not send l/r until firmware has finished reading the number
                wait_for_text(ser, "Velocity Setpoint set to")

                # 5. Start one motor test
                ser.write(b"k")
                ser.flush()
                wait_for_text(ser, "Enter Desired K_p")

                kp_text = f"{kp:g}{NUMERIC_LINE_ENDING}"
                print(f"Sending Kp: {kp_text!r}")
                ser.write(kp_text.encode("utf-8"))
                ser.flush()
                wait_for_text(ser, "Kp set to")
                ser.write(mode.encode("utf-8"))
                ser.flush()
                wait_for_text(ser, "Mode:")

                input("Position Romi and press Enter to start the test.")
                print(f"Motor Test: {motor_command!r}")
                ser.write(motor_command.encode("utf-8"))
                ser.flush()

            
                print("Waiting for left-motor CSV header and data")
                headers, columns = collect_dataset(ser)

                save_csv(csv_filename, headers, columns)
                with open(f"{timestamp}_{run_name}_config.txt", "w") as f:
                    f.write(f"Motor: Left\n")
                    f.write(f"Control mode: {mode}\n")
                    f.write(f"Setpoint: {setpoint} rad/s\n")
                    f.write(f"Kp: {kp}\n")
                    f.write(f"Ki_s: {0.075 if mode == '3' else 0}\n")
                    f.write("Sample period: 20 ms\n")
                    f.write("Trial duration: 1000 ms\n")
                    f.write("Battery reference: 8.651 V\n")
                    f.write("Voltage limits: -8.651 to 8.651 V\n")
                    f.write("Encoder: 1437.1 ticks/revolution\n")
                save_plot(plot_filename, headers, columns, run_name)

                print(f"Saved {len(columns[0])} left-motor rows to {csv_filename}")
                print(f"Saved left-motor plot to {plot_filename}")

            # Set the right-motor duty cycle
            
    except SerialException as error:
        
        raise SystemExit(f"Serial-port error: {error}") from error


if __name__ == "__main__":
    main()

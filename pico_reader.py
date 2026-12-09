# pico_reader.py - runs on the Raspberry Pi
# Polls the Pico's encoder counts and prints them only when they change.
import time
import serial
from config import PICO_PORT

PORT = PICO_PORT
POLL_INTERVAL = 0.05  # seconds between GET requests


def get_counts(ser):
    """Send GET and parse 'L:<n> R:<n>'. Returns (left, right) or None."""
    ser.write(b"GET\n")
    line = ser.readline().decode(errors="ignore").strip()
    if not line.startswith("L:"):
        return None
    try:
        left_part, right_part = line.split()
        return int(left_part[2:]), int(right_part[2:])
    except ValueError:
        return None


def main():
    with serial.Serial(PORT, 115200, timeout=1) as ser:
        ser.write(b"RESET\n")
        time.sleep(0.1)
        ser.reset_input_buffer()  # discard banner / leftover output

        last = None
        while True:
            counts = get_counts(ser)
            if counts is not None and counts != last:
                print("Left: {}  Right: {}".format(*counts))
                last = counts
            time.sleep(POLL_INTERVAL)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass

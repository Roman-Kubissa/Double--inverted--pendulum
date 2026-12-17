import argparse
import time

import serial

from controller import RUNNING, latest_state


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyACM0")
    args = parser.parse_args()

    with serial.Serial(args.port, timeout=0) as port:
        port.reset_input_buffer()
        port.write(b"r\n")
        mode, buffer = None, b""
        while mode != RUNNING:
            time.sleep(0.01)
            mode, _, buffer = latest_state(port, buffer)
        for accel in [3.0] * 15 + [-3.0] * 15:
            port.write(f"{accel}\n".encode())
            time.sleep(0.01)
        port.write(b"s\n")


if __name__ == "__main__":
    main()

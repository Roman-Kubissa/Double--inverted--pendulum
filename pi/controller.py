import argparse
import time

import numpy as np
import serial

from nmpc import NMPC, STEP

RUNNING = 1


def latest_state(port, buffer):
    buffer += port.read(port.in_waiting)
    *lines, buffer = buffer.split(b"\n")
    for line in reversed(lines):
        fields = line.split(b",")
        if len(fields) == 7:
            try:
                return int(fields[0]), np.array([float(v) for v in fields[1:]]), buffer
            except ValueError:
                pass
    return None, None, buffer


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyACM0")
    args = parser.parse_args()

    controller = NMPC()
    with serial.Serial(args.port, timeout=0) as port:
        port.reset_input_buffer()
        port.write(b"r\n")
        buffer, accel, started = b"", 0.0, False
        tick = time.perf_counter()
        try:
            while True:
                port.write(f"{accel:.4f}\n".encode())
                mode, state, buffer = latest_state(port, buffer)
                if mode == RUNNING:
                    started = True
                    accel = controller(state)
                elif mode is not None and started:
                    print("Teensy stopped")
                    break
                tick += STEP
                time.sleep(max(0.0, tick - time.perf_counter()))
        except KeyboardInterrupt:
            pass
        finally:
            port.write(b"s\n")


if __name__ == "__main__":
    main()

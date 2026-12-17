"""
Interactive Serial CLI for the 5-DOF Arduino Robotic Arm.

Usage:
    python tools/arm_serial_cli.py --port COM4
    python tools/arm_serial_cli.py --port /dev/ttyACM0 --baud 115200
"""

import argparse
import sys
import time

try:
    import serial
except ImportError:
    print("Missing dependency: pyserial. Install with: pip install pyserial")
    sys.exit(1)


def main() -> None:
    parser = argparse.ArgumentParser(description="Control the 5-DOF Arduino robotic arm over Serial.")
    parser.add_argument("--port", required=True, help="Serial port (e.g., COM4 or /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    args = parser.parse_args()

    print(f"Connecting to {args.port} at {args.baud} baud...")
    with serial.Serial(args.port, args.baud, timeout=1) as ser:
        time.sleep(2.0)  # Wait for Arduino reset on serial open
        while ser.in_waiting:
            print(ser.readline().decode("utf-8", errors="ignore").strip())

        print("Enter commands: SET b,s,e,w,g | HOME | SAVE | PLAY | STOP | CLEAR | STATUS | QUIT")
        while True:
            try:
                cmd = input("> ").strip()
            except (EOFError, KeyboardInterrupt):
                print("\nExiting.")
                break
            if not cmd:
                continue
            if cmd.upper() in ("QUIT", "EXIT"):
                break
            ser.write((cmd + "\n").encode("utf-8"))
            time.sleep(0.15)
            while ser.in_waiting:
                print(ser.readline().decode("utf-8", errors="ignore").strip())


if __name__ == "__main__":
    main()

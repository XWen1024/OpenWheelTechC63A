#!/usr/bin/env python3
"""
OpenWheelTechC63A — Non-Blocking CLI Console Client (USART1)

Always clears DTR=False, RTS=False BEFORE opening the port so CH9102 auto-ISP
never resets your C63A board when connecting!

Examples:
  python tools/owt_cli.py --port COM4 "selftest"
  python tools/owt_cli.py --port COM4 "status --json"
  python tools/owt_cli.py --port COM4            # Interactive REPL
"""

import argparse
import sys
import time
import serial


def open_cli_port(port: str, baud: int) -> serial.Serial:
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.bytesize = serial.EIGHTBITS
    ser.parity = serial.PARITY_NONE
    ser.stopbits = serial.STOPBITS_ONE
    ser.timeout = 0.08
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def run_once(ser: serial.Serial, cmd: str, wait_s: float) -> None:
    ser.reset_input_buffer()
    ser.write((cmd.strip() + "\r\n").encode("utf-8"))
    ser.flush()
    deadline = time.monotonic() + wait_s
    last_rx = time.monotonic()
    out = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read(1024)
        if chunk:
            out.extend(chunk)
            last_rx = time.monotonic()
        elif out and (time.monotonic() - last_rx) > 0.15:
            break
    sys.stdout.write(out.decode("utf-8", errors="replace"))
    sys.stdout.flush()


def run_repl(ser: serial.Serial) -> None:
    print(f"Connected to OpenWheelTechC63A CLI on {ser.port} @ {ser.baudrate} bps (Ctrl+C or 'quit' to exit)")
    # Drain any boot banner
    time.sleep(0.15)
    banner = ser.read(4096)
    if banner:
        sys.stdout.write(banner.decode("utf-8", errors="replace"))
    while True:
        try:
            line = input("owt> ")
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if line.strip().lower() in ("quit", "exit"):
            break
        if not line.strip():
            continue
        run_once(ser, line, 1.2)


def main() -> int:
    ap = argparse.ArgumentParser(description="OpenWheelTechC63A CLI Client")
    ap.add_argument("--port", required=True, help="Serial port (e.g. COM4 or /dev/ttyACM0)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--wait", type=float, default=0.8, help="Max wait seconds per command")
    ap.add_argument("commands", nargs="*", help="Commands to execute (omit for interactive REPL)")
    args = ap.parse_args()

    ser = open_cli_port(args.port, args.baud)
    try:
        if args.commands:
            for c in args.commands:
                run_once(ser, c, args.wait)
        else:
            run_repl(ser)
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

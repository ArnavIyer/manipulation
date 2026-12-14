"""Ping GELLO servos without enabling torque, changing settings, or moving.

Uses the raw Dynamixel SDK, bypassing GELLO's fake-driver fallback and port
repair/process-killing helpers. Run with gello_software/.venv/bin/python.
"""

import argparse
import sys
from pathlib import Path


DEFAULT_PORT = (
    "/dev/serial/by-id/"
    "usb-FTDI_USB__-__Serial_Converter_FTAKRMGP-if00-port0"
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument("--baudrate", type=int, default=57600)
    parser.add_argument("--ids", nargs="+", type=int, default=list(range(1, 8)))
    args = parser.parse_args()
    if args.baudrate <= 0 or any(i < 0 or i > 252 for i in args.ids):
        parser.error("Use a positive baud rate and servo IDs between 0 and 252.")
    if not Path(args.port).exists():
        print(
            f"Serial device unavailable: {args.port}\n"
            "USB enumeration alone does not confirm servo communication. "
            "This session may hide /dev devices; run from a Jetson host terminal.",
            file=sys.stderr,
        )
        return 2

    from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler

    port = PortHandler(args.port)
    packet = PacketHandler(2.0)
    failures = 0
    try:
        if not port.openPort():
            raise RuntimeError("Could not open serial port")
        if not port.setBaudRate(args.baudrate):
            raise RuntimeError("Could not set host serial baud rate")
        print(f"Protocol 2.0, {args.baudrate} baud, {args.port}")
        for servo_id in args.ids:
            model, result, error = packet.ping(port, servo_id)
            if result != COMM_SUCCESS:
                failures += 1
                print(f"ID {servo_id}: FAIL: {packet.getTxRxResult(result)}")
            elif error:
                failures += 1
                print(f"ID {servo_id}: model={model}, ERROR: {packet.getRxPacketError(error)}")
            else:
                print(f"ID {servo_id}: OK, model={model}")
        print(f"{len(args.ids) - failures}/{len(args.ids)} IDs replied without errors")
        return 1 if failures else 0
    except (OSError, RuntimeError) as exc:
        print(f"Probe failed: {exc}", file=sys.stderr)
        return 2
    finally:
        port.closePort()


if __name__ == "__main__":
    sys.exit(main())

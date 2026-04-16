#!/usr/bin/env python3
"""
bulk_ts_host.py — Host-side tool for ESP32-P4 bulk MPEG-TS vendor USB interface.

VID:PID 0x303A:0x4020
  EP 0x01 OUT  — command byte
  EP 0x81 IN   — MPEG-TS stream / stats response

Usage:
  bulk_ts_host.py play             # pipe to ffplay
  bulk_ts_host.py save FILE.ts     # save to file
  bulk_ts_host.py info             # print firmware stats line
  bulk_ts_host.py stop             # halt streaming

Recommended playback:
  bulk_ts_host.py play | ffplay -fflags nobuffer -flags low_delay -f mpegts -i -
"""

import argparse
import signal
import sys
import time

try:
    import usb.core
    import usb.util
except ImportError:
    print("ERROR: pyusb not installed. Run: pip install pyusb", file=sys.stderr)
    sys.exit(1)

CMD_PLAY = 0x50   # 'P'
CMD_STOP = 0x58   # 'X'
CMD_STATS = 0x3F  # '?'

READ_SIZE = 65024   # firmware DMA transfer size
READ_TIMEOUT_MS = 2000
STATS_TIMEOUT_MS = 1000

EP_OUT = 0x01
EP_IN = 0x81
INTERFACE = 0

UDEV_HINT = (
    "Permission denied. Create a udev rule to fix this:\n"
    "  echo 'SUBSYSTEM==\"usb\", ATTRS{idVendor}==\"303a\", "
    'ATTRS{idProduct}=="4000", MODE="0666"'
    "' | sudo tee /etc/udev/rules.d/99-esp32p4-bulk.rules\n"
    "  sudo udevadm control --reload-rules && sudo udevadm trigger"
)


def open_device(vid, pid):
    dev = usb.core.find(idVendor=vid, idProduct=pid)
    if dev is None:
        print(
            f"ERROR: Device {vid:#06x}:{pid:#06x} not found.\n"
            "Troubleshooting:\n"
            "  - Is the USB cable plugged into the bulk port (not the serial port)?\n"
            "  - Did the firmware boot successfully?\n"
            "  - Check: lsusb | grep 303a",
            file=sys.stderr,
        )
        sys.exit(1)

    try:
        dev.set_configuration()
    except usb.core.USBError as e:
        if e.errno == 13:  # EACCES
            print(UDEV_HINT, file=sys.stderr)
            sys.exit(1)
        # Already configured is fine; ignore other errors here.

    # Detach kernel driver if active (Linux).
    kernel_claimed = False
    try:
        if dev.is_kernel_driver_active(INTERFACE):
            dev.detach_kernel_driver(INTERFACE)
            kernel_claimed = True
    except (usb.core.USBError, NotImplementedError):
        pass

    try:
        usb.util.claim_interface(dev, INTERFACE)
    except usb.core.USBError as e:
        if e.errno == 13:
            print(UDEV_HINT, file=sys.stderr)
            sys.exit(1)
        raise

    return dev, kernel_claimed


def release_device(dev, kernel_claimed):
    try:
        usb.util.release_interface(dev, INTERFACE)
    except usb.core.USBError:
        pass
    if kernel_claimed:
        try:
            dev.attach_kernel_driver(INTERFACE)
        except usb.core.USBError:
            pass


def send_cmd(dev, cmd_byte):
    dev.write(EP_OUT, bytes([cmd_byte]))


def cmd_info(dev):
    send_cmd(dev, CMD_STATS)
    try:
        data = dev.read(EP_IN, READ_SIZE, timeout=STATS_TIMEOUT_MS)
        print(bytes(data).decode("ascii", errors="replace").strip())
    except usb.core.USBError as e:
        if e.errno == 110:
            print("(timeout — is firmware responding?)", file=sys.stderr)
            sys.exit(2)
        raise


def cmd_stop(dev):
    send_cmd(dev, CMD_STOP)


def cmd_play(dev):
    """Stream MPEG-TS bytes to stdout."""
    send_cmd(dev, CMD_PLAY)

    stop_requested = [False]

    def _sigint(sig, frame):
        stop_requested[0] = True

    signal.signal(signal.SIGINT, _sigint)

    try:
        while not stop_requested[0]:
            try:
                data = dev.read(EP_IN, READ_SIZE, timeout=READ_TIMEOUT_MS)
                try:
                    sys.stdout.buffer.write(bytes(data))
                    sys.stdout.buffer.flush()
                except BrokenPipeError:
                    # ffplay closed — exit cleanly.
                    break
            except usb.core.USBError as e:
                if e.errno == 110:  # ETIMEDOUT
                    print(
                        "(timeout — is firmware in play mode?)", file=sys.stderr
                    )
                    continue
                if e.errno == 19:  # ENODEV
                    print("Device unplugged.", file=sys.stderr)
                    sys.exit(2)
                raise
    finally:
        send_cmd(dev, CMD_STOP)


def cmd_save(dev, filepath):
    """Stream MPEG-TS bytes to a file, printing progress to stderr."""
    send_cmd(dev, CMD_PLAY)

    stop_requested = [False]

    def _sigint(sig, frame):
        stop_requested[0] = True

    signal.signal(signal.SIGINT, _sigint)

    total_bytes = 0
    last_report_time = time.monotonic()
    last_report_bytes = 0

    try:
        with open(filepath, "wb") as f:
            while not stop_requested[0]:
                try:
                    data = dev.read(EP_IN, READ_SIZE, timeout=READ_TIMEOUT_MS)
                    raw = bytes(data)
                    f.write(raw)
                    total_bytes += len(raw)

                    now = time.monotonic()
                    elapsed = now - last_report_time
                    if elapsed >= 1.0:
                        delta = total_bytes - last_report_bytes
                        mbps = (delta / elapsed) / 1e6
                        total_mb = total_bytes / 1e6
                        print(
                            f"\rWrote {total_mb:.2f} MB at {mbps:.2f} MB/s",
                            end="",
                            file=sys.stderr,
                        )
                        last_report_time = now
                        last_report_bytes = total_bytes

                except usb.core.USBError as e:
                    if e.errno == 110:
                        print(
                            "\n(timeout — is firmware in play mode?)",
                            file=sys.stderr,
                        )
                        continue
                    if e.errno == 19:
                        print("\nDevice unplugged.", file=sys.stderr)
                        sys.exit(2)
                    raise
    finally:
        send_cmd(dev, CMD_STOP)
        total_mb = total_bytes / 1e6
        print(f"\nSaved {total_mb:.2f} MB to {filepath}", file=sys.stderr)


def build_parser(default_vid=0x303A, default_pid=0x4020):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Recommended playback:\n"
            "  %(prog)s play | "
            "ffplay -fflags nobuffer -flags low_delay -f mpegts -i -"
        ),
    )
    parser.add_argument(
        "--vid",
        type=lambda x: int(x, 0),
        default=default_vid,
        help=f"USB vendor ID (default: {default_vid:#06x})",
    )
    parser.add_argument(
        "--pid",
        type=lambda x: int(x, 0),
        default=default_pid,
        help=f"USB product ID (default: {default_pid:#06x})",
    )

    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("play", help="Stream MPEG-TS to stdout (pipe to ffplay)")
    save_p = sub.add_parser("save", help="Stream MPEG-TS to a file")
    save_p.add_argument("file", metavar="FILE.ts", help="Output filename")
    sub.add_parser("info", help="Request firmware stats and print them")
    sub.add_parser("stop", help="Send stop command to firmware")

    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()

    dev, kernel_claimed = open_device(args.vid, args.pid)
    try:
        if args.command == "play":
            cmd_play(dev)
        elif args.command == "save":
            cmd_save(dev, args.file)
        elif args.command == "info":
            cmd_info(dev)
        elif args.command == "stop":
            cmd_stop(dev)
    except usb.core.USBError as e:
        if e.errno == 13:
            print(UDEV_HINT, file=sys.stderr)
            sys.exit(1)
        print(f"Fatal USB error: {e}", file=sys.stderr)
        sys.exit(2)
    finally:
        release_device(dev, kernel_claimed)

    sys.exit(0)


if __name__ == "__main__":
    main()

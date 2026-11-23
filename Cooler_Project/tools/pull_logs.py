#!/usr/bin/env python3
"""Copy the cooler's logs to this PC over USB, verify them, and build the report.

    ~/.platformio/penv/Scripts/python.exe tools/pull_logs.py
    ~/.platformio/penv/Scripts/python.exe tools/pull_logs.py --port COM5

This only reads logs from the device. It never erases them.
"""
import argparse
import datetime as dt
import re
import sys
import time
import zlib
from pathlib import Path

import serial
from serial.tools import list_ports

from build_report import build

NAME_RE = re.compile(r"^/?([se]\d{5}(?:_\d{2})?\.csv)$")
USB_UART_IDS = {(0x10C4, 0xEA60), (0x1A86, 0x7523), (0x0403, 0x6001)}


def find_port():
    ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) in USB_UART_IDS]
    if len(ports) == 1:
        return ports[0]
    sys.exit(f"Could not pick a serial port automatically (found {ports}). Use --port COMx.")


def read_line(ser, deadline):
    buf = bytearray()
    while time.time() < deadline:
        chunk = ser.read(1)
        if not chunk:
            continue
        if chunk == b"\n":
            return buf.rstrip(b"\r").decode("utf-8", "replace")
        buf += chunk
    return None


def read_exact(ser, size):
    data = bytearray()
    last_progress = time.time()
    while len(data) < size:
        chunk = ser.read(min(4096, size - len(data)))
        if chunk:
            data += chunk
            last_progress = time.time()
        elif time.time() - last_progress > 10:
            raise IOError(f"transfer stalled at {len(data)}/{size} bytes")
    return bytes(data)


def wait_for_begin(ser):
    # The board may reboot when the port opens, and ignores commands while booting.
    for _ in range(8):
        ser.reset_input_buffer()
        ser.write(b"LOG DUMP\n")
        ser.flush()
        deadline = time.time() + 6
        while time.time() < deadline:
            line = read_line(ser, deadline)
            if line is None:
                break
            if line.startswith("@@DUMP_ERROR"):
                raise IOError(line)
            match = re.match(r"^@@DUMP_BEGIN (\d+)$", line)
            if match:
                return int(match.group(1))
    raise IOError("device did not answer LOG DUMP. Is the logging firmware flashed?")


def dump_once(ser):
    count = wait_for_begin(ser)
    files = {}
    while True:
        line = read_line(ser, time.time() + 15)
        if line is None:
            raise IOError("timed out waiting for the next file")
        if line == "@@DUMP_END":
            break
        match = re.match(r"^@@FILE (\S+) (\d+)$", line)
        if not match:
            continue
        name_match = NAME_RE.match(match.group(1))
        if not name_match:
            raise IOError(f"unexpected file name {match.group(1)!r}")
        name, size = name_match.group(1), int(match.group(2))
        data = read_exact(ser, size)
        print(f"  {name}: {size:,} bytes")
        end = None
        deadline = time.time() + 5
        while end is None or not end.startswith("@@END"):
            end = read_line(ser, deadline)
            if end is None:
                raise IOError(f"missing end marker for {name}")
        expected = int(end.split()[-1], 16)
        if zlib.crc32(data) & 0xFFFFFFFF != expected:
            raise IOError(f"checksum mismatch for {name}")
        files[name] = data
    if len(files) != count:
        raise IOError(f"expected {count} files, received {len(files)}")
    return files


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. COM5 (default: auto-detect)")
    ap.add_argument("--out", type=Path, help="output folder (default: run_logs/<timestamp>)")
    args = ap.parse_args()

    project = Path(__file__).resolve().parent.parent
    out = args.out or project / "run_logs" / dt.datetime.now().strftime("%Y-%m-%d_%H%M%S")
    port = args.port or find_port()

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, 115200, 0.2
    ser.dtr = False  # avoid resetting the board when the port opens
    ser.rts = False
    ser.open()
    print(f"Reading logs from {port}...")
    try:
        for attempt in range(1, 4):
            try:
                files = dump_once(ser)
                break
            except IOError as err:
                print(f"  Attempt {attempt} failed: {err}")
                if attempt == 3:
                    sys.exit("Could not read the logs. They are still safe on the device.")
                time.sleep(2)
    finally:
        ser.close()

    raw = out / "raw"
    raw.mkdir(parents=True, exist_ok=True)
    for name, data in files.items():
        (raw / name).write_bytes(data)
    print(f"Saved and verified {len(files)} files in {raw}")
    report = build(raw, out)
    print(f"Report: {report}")


if __name__ == "__main__":
    main()

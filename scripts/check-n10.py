#!/usr/bin/env python3
"""Exercise the N10 bridge with synthetic packets on a private pseudo-terminal."""
import argparse
import contextlib
import json
import os
from pathlib import Path
import pty
import select
import shutil
import struct
import subprocess
import tempfile
import termios
import time

ROOT = Path(__file__).resolve().parents[1]
CALIBRATION = ROOT / "config/lidar-calibration.json"


def packet(start):
    data = bytearray(struct.pack(">5BH", 0xA5, 0x5A, 58, 0, 0, start * 100))
    for offset in range(16):
        data.extend(struct.pack(">HB", 1420 + (start + offset) % 360, 17))
    data.extend(struct.pack(">H", (start + 15) * 100))
    data.append(sum(data) & 255)
    return data


def scan(bridge, mode):
    with contextlib.ExitStack() as cleanup:
        directory = Path(cleanup.enter_context(tempfile.TemporaryDirectory()))
        binary = directory / "vehicle-bridge"
        shutil.copy2(bridge, binary)
        master, slave = pty.openpty()
        cleanup.callback(os.close, master)
        cleanup.callback(os.close, slave)
        cmd = [binary, "lidar", "--device", os.ttyname(slave), "--execute"]
        if mode == "sibling":
            shutil.copy2(CALIBRATION, directory / CALIBRATION.name)
        elif mode == "explicit":
            cmd += ["--lidar-calibration", CALIBRATION]
        process = cleanup.enter_context(subprocess.Popen(
            cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE))
        cleanup.callback(process.kill)
        until = time.monotonic() + 3
        while termios.tcgetattr(slave)[4:6] != [termios.B230400] * 2:
            if process.poll() is not None:
                raise RuntimeError(process.stderr.read().decode())
            if time.monotonic() >= until:
                raise TimeoutError("Bridge did not configure 230400 baud")
            time.sleep(0.01)
        for _ in range(3):
            for start in range(0, 360, 15):
                frame = packet(start)
                for part in (frame[:11], frame[11:]):
                    if os.write(master, part) != len(part):
                        raise IOError("Short pseudo-terminal write")
                time.sleep(0.0015)
        if not select.select([process.stdout], [], [], 3)[0]:
            raise TimeoutError("No full revolution")
        return json.loads(process.stdout.readline())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    target = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target"))
    parser.add_argument("--bridge", type=Path, default=target / "release/vehicle-bridge")
    args = parser.parse_args()
    calibration = json.loads(CALIBRATION.read_bytes())
    for mode in ("embedded", "sibling", "explicit"):
        row = scan(args.bridge, mode)
        if row["calibration"] != calibration or row["coverage"] != 1:
            raise ValueError(f"{mode} calibration or coverage mismatch")
        for i in range(360):
            raw = (1420 + i) / 1000
            j = (i + calibration["clockwise_yaw_bins"]) % 360
            expected = raw + calibration["range_offset_m"]
            if abs(row["raw_ranges"][i] - raw) > 1e-8 or abs(row["ranges"][j] - expected) > 1e-8:
                raise ValueError(f"{mode} mismatch at {i} -> {j}")
        print(f"{mode}: 230400 baud, 58-byte frames, 360/360 bins verified")


if __name__ == "__main__":
    main()

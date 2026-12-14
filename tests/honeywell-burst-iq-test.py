#!/usr/bin/env python3
"""Check Hometronic decoding across blocks and preserve real repeats."""

from collections import Counter
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile


SAMPLE_RATE = 1_000_000
BLOCK_SAMPLES = 131_072
SAMPLES_PER_BIT = SAMPLE_RATE / 38_400
TONES = (199_000, 338_000)
ID = bytes.fromhex("040001")


def serial_bits(wire):
    return "".join("0" + f"{byte:08b}"[::-1] + "1" for byte in wire)


def message(code, payload):
    frame = bytes([0x18]) + ID + ID + bytes.fromhex(code) + bytes([len(payload)]) + payload
    frame += bytes([-sum(frame) & 255])
    encoded = "".join("01" if bit == "1" else "10" for byte in frame for bit in f"{byte:08b}")
    symbols = bytes(int(encoded[i:i + 8], 2) for i in range(0, len(encoded), 8))
    return bytes.fromhex("55ff00335553") + symbols + bytes.fromhex("3555")


def modulate(wire):
    bits = serial_bits(wire)
    wave = [
        bytes((round(127.5 + 95 * math.cos(math.tau * i / 1000)),
               round(127.5 + 95 * math.sin(math.tau * i / 1000))))
        for i in range(1000)
    ]
    phase = 0
    iq = bytearray()
    for i, bit in enumerate(bits):
        for _ in range(round(i * SAMPLES_PER_BIT), round((i + 1) * SAMPLES_PER_BIT)):
            iq.extend(wave[phase])
            phase = (phase + TONES[int(bit)] // 1000) % 1000
    return iq


def check_capture(capture, iq, expected):
    capture.write_bytes(iq)
    command = [
        sys.argv[1], "-c", "/dev/null", "-R", "0", "-R", "185",
        "-Y", "hybrid", "-Y", "honeywellsoft", "-F", "json", "-r", str(capture),
    ]
    output = subprocess.run(command, check=True, capture_output=True, text=True, timeout=20)
    records = [json.loads(line) for line in output.stdout.splitlines() if line.startswith("{")]
    seen = Counter(record["Command"] for record in records
                   if record.get("ids") == "040001 040001" and record["csum_residue"] == "00")
    if seen != expected:
        raise SystemExit(f"Expected {dict(expected)}, got {dict(seen)}")


def main():
    quiet = b"\x80\x80"
    sync = message("1f09", bytes.fromhex("ff0776"))
    setpoints = b"".join(bytes([zone, 7, 208]) for zone in range(16))
    temperatures = b"".join(bytes([zone, 7, 198]) for zone in range(16))
    signal = modulate(sync + message("2309", setpoints) + message("30c9", temperatures))
    with tempfile.TemporaryDirectory() as directory:
        capture = Path(directory) / "hometronic_868M_1000k.cu8"
        # The first burst starts 72 ms before a block boundary, outside a
        # 65,536-sample overlap. Preserve both transmissions of each frame.
        check_capture(capture, quiet * (BLOCK_SAMPLES - 72_000) + signal
                      + quiet * 20_000 + signal + quiet * 50_000,
                      Counter({"1f09": 2, "2309": 2, "30c9": 2}))
        # These transmissions can land in one native FSK package but in
        # different PCM segments. Their on-air positions are still distinct.
        short = modulate(sync)
        check_capture(capture, quiet * 4_000 + short + quiet * 6_000 + short
                      + quiet * 55_000, Counter({"1f09": 2}))


if __name__ == "__main__":
    main()

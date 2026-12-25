#!/usr/bin/env python3
"""Copy a file from the SD card of an OpenEarable over USB serial (needs pyserial).

  earable_dump.py /smoke_test.wav [output.wav]
  earable_dump.py --ls [/Recordings]
"""
import os, sys, time, zlib

import serial
from earable_usb import find_ports


def main():
    args = sys.argv[1:]
    if not args or args[0] in ("-h", "--help"):
        sys.exit(__doc__)
    ports = find_ports()
    if not ports:
        sys.exit("no OpenEarable found on USB")
    with serial.Serial(ports[0], 115200, timeout=3) as s:
        time.sleep(0.2)
        s.reset_input_buffer()
        if args[0] == "--ls":
            s.write(f"ls {args[1] if len(args) > 1 else '/'}\n".encode())
            while True:
                line = s.readline().decode(errors="replace").rstrip()
                print(line or "no answer")
                if not line or line.startswith(("OK", "ERR")):
                    return
        s.write(f"dump {args[0]}\n".encode())
        while True:
            line = s.readline().decode(errors="replace").strip()
            if line.startswith("DUMP "):
                break
            if not line or line.startswith("ERR"):
                sys.exit(line or "no answer")
        size = int(line.split()[1])
        start = time.time()
        data = bytearray()
        while len(data) < size:
            chunk = s.read(min(65536, size - len(data)))
            if not chunk:
                sys.exit(f"stopped after {len(data)} of {size} bytes")
            data += chunk
        elapsed = max(time.time() - start, 1e-3)
        line = s.readline().decode(errors="replace").strip()
        if line != f"CRC {zlib.crc32(data):X}":
            sys.exit(f"CRC mismatch: device '{line}', received {zlib.crc32(data):X}")
    out = args[1] if len(args) > 1 else os.path.basename(args[0])
    with open(out, "wb") as f:
        f.write(data)
    print(f"{out}: {size} bytes, {size / elapsed / 1000:.0f} kB/s, CRC ok")


if __name__ == "__main__":
    main()

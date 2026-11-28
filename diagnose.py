#!/usr/bin/env python3
"""Checks what the IWR6843ISK is actually doing. Close the radar app first."""
import time
import serial

PORTS = ['/dev/ttyUSB0', '/dev/ttyUSB1']
MAGIC = b'\x02\x01\x04\x03\x06\x05\x08\x07'

print("=== 1. Does either port answer commands at 115200? ===")
for p in PORTS:
    try:
        with serial.Serial(p, 115200, timeout=0.5) as s:
            s.reset_input_buffer()
            s.write(b'\n')
            time.sleep(0.3)
            s.write(b'version\n')
            time.sleep(1.0)
            r = s.read(s.in_waiting or 1).decode(errors='replace').strip()
            print(f"{p}: {repr(r[:400]) if r else 'NO RESPONSE'}")
    except Exception as e:
        print(f"{p}: cannot open -> {e}")

print("\n=== 2. Is any data streaming at 921600? (5 seconds each) ===")
for p in PORTS:
    try:
        with serial.Serial(p, 921600, timeout=0.2) as s:
            s.reset_input_buffer()
            buf = b''
            t = time.time()
            while time.time() - t < 5:
                buf += s.read(4096)
            print(f"{p}: {len(buf)} bytes, radar frames found: {buf.count(MAGIC)}")
    except Exception as e:
        print(f"{p}: cannot open -> {e}")

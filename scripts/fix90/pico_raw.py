#!/usr/bin/env python3
"""Talk to the fix90 firmware over its CDC port with pyserial only (no fix90 import).

    python3 pico_raw.py [-p PORT] [-w SECONDS] [--raw] CMD [CMD ...]

Every command ends with "ok" or "err <reason>"; each reply is printed under ">> CMD".
CMD '' just listens.  --raw keeps reading for -w seconds instead of stopping at ok/err.
DTR must stay asserted (pyserial default): with DTR cleared the firmware did not answer.
"""
import sys
import time

import serial


def main(argv):
    raw, wait, port, cmds = False, 0.8, "/dev/ttyACM0", []
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--raw":
            raw = True
        elif a == "-w":
            i += 1
            wait = float(argv[i])
        elif a == "-p":
            i += 1
            port = argv[i]
        else:
            cmds.append(a)
        i += 1
    s = serial.Serial(port, 115200, timeout=0.2)
    time.sleep(0.15)
    s.reset_input_buffer()
    for c in cmds:
        if c != "":
            s.write((c + "\n").encode("ascii"))
        t0 = time.time()
        lines = []
        while time.time() - t0 < wait:
            chunk = s.readline()
            if not chunk:
                if not raw and lines:
                    break
                continue
            t0 = time.time()
            lines.append(chunk.decode("ascii", "replace").rstrip())
            if not raw and (lines[-1] == "ok" or lines[-1].startswith("err")):
                break
        print(">> " + (c if c else "<listen>"))
        for line in lines:
            print("   " + line)
    s.close()


if __name__ == "__main__":
    main(sys.argv[1:])

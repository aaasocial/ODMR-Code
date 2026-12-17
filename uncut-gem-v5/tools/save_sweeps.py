#!/usr/bin/env python3
"""Save Uncut Gem sweep tables from the ESP32 to a CSV file on this computer.

Usage:
    python3 save_sweeps.py /dev/cu.usbserial-0001
    python3 save_sweeps.py /dev/cu.usbserial-0001 my_run.csv

Needs pyserial:   pip3 install pyserial
Close the Arduino Serial Monitor and Serial Plotter first; only one program
can use the port at a time. Stop with Ctrl-C.

Opening the port restarts the ESP32, so expect a wait while it calibrates.
The script switches the sketch to table mode by itself.
"""
import csv
import sys
import time


def parse_line(line):
    """Return ('sweep', n), ('row', freq_GHz, mV), ('plot',) or None."""
    line = line.strip()
    if line.startswith("# sweep"):
        try:
            return ("sweep", int(line.split()[2]))
        except (IndexError, ValueError):
            return None
    if line.startswith("signal:") or line.startswith("screen:"):
        return ("plot",)
    parts = line.split(",")
    if len(parts) == 2:
        try:
            return ("row", float(parts[0]), int(parts[1]))
        except ValueError:
            return None
    return None


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    import serial  # imported here so the parser can be tested without it

    port = sys.argv[1]
    out_name = sys.argv[2] if len(sys.argv) > 2 else time.strftime("sweeps_%Y%m%d_%H%M%S.csv")
    sweep = 0
    rows = 0
    last_switch = 0.0
    with serial.Serial(port, 115200, timeout=5) as ser, open(out_name, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["sweep", "freq_GHz", "photodiode_mV"])
        print("Saving to", out_name, "- waiting for the ESP32 (Ctrl-C to stop)")
        try:
            while True:
                item = parse_line(ser.readline().decode("ascii", "ignore"))
                if item is None:
                    continue
                if item[0] == "plot":
                    # Sketch is in picture mode: ask it for tables instead.
                    if time.time() - last_switch > 2:
                        ser.write(b"t")
                        last_switch = time.time()
                elif item[0] == "sweep":
                    sweep = item[1]
                    print("sweep", sweep, "- rows saved so far:", rows)
                elif item[0] == "row":
                    writer.writerow([sweep, "%.5f" % item[1], item[2]])
                    rows += 1
                    f.flush()
        except KeyboardInterrupt:
            print("\nStopped.", rows, "rows saved to", out_name)


if __name__ == "__main__":
    main()

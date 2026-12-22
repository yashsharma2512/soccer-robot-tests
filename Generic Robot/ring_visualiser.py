#!/usr/bin/env python3
"""Show IRRingTest data. Run with the serial port as the argument."""
import argparse
import math
import queue
import threading
import tkinter as tk
import serial

parser = argparse.ArgumentParser(description="Visualise the soccer robot IR ring")
parser.add_argument("port", help="Serial port, e.g. /dev/ttyUSB0")
args = parser.parse_args()
events = queue.Queue()
link = serial.Serial(args.port, 115200, timeout=0.2)
root = tk.Tk()
root.title("IR ring")
canvas = tk.Canvas(root, width=640, height=640, background="#f4f6f5")
canvas.pack()
status = tk.StringVar(value="Keep the ball away during calibration")
tk.Label(root, textvariable=status).pack()
tk.Button(root, text="Calibrate with ball away", command=lambda: link.write(b"k")).pack(pady=8)

def reader():
    try:
        while link.is_open:
            line = link.readline().decode("ascii", errors="replace").strip()
            if line:
                events.put(line)
    except (serial.SerialException, OSError) as exc:
        events.put("Serial disconnected: " + str(exc))

threading.Thread(target=reader, daemon=True).start()

def draw(line):
    fields = line.split(",")
    if fields[0] != "RING":
        status.set(line)
        return
    try:
        detected, angle = int(fields[1]), float(fields[2])
        sensors = [tuple(map(int, value.split(":"))) for value in fields[3:]]
        if detected not in (0, 1) or not math.isfinite(angle) or not 3 <= len(sensors) <= 16 or any(len(s) != 3 or min(s) < 0 for s in sensors):
            raise ValueError("Invalid frame")
    except (ValueError, IndexError):
        status.set("Invalid sensor frame")
        return
    canvas.delete("all")
    cx, cy, radius = 320, 310, 200
    canvas.create_oval(cx-radius, cy-radius, cx+radius, cy+radius, outline="#93a9a0", width=3)
    canvas.create_text(cx, 45, text="FRONT", font=("Arial", 14, "bold"))
    peak = max(1, *(sensor[2] for sensor in sensors))
    for i, (pin, raw, signal) in enumerate(sensors):
        theta = 2 * math.pi * i / len(sensors)
        x, y = cx + radius * math.sin(theta), cy - radius * math.cos(theta)
        size = 12 + 15 * signal / peak if signal else 12
        canvas.create_oval(x-size, y-size, x+size, y+size, fill="#ee7e37" if signal else "#b5c5bd", outline="")
        lx, ly = cx + (radius+58)*math.sin(theta), cy - (radius+58)*math.cos(theta)
        canvas.create_text(lx, ly, text=f"A{pin}\n{raw} / {signal}", font=("Arial", 10))
    if detected:
        theta = math.radians(angle)
        canvas.create_line(cx, cy, cx+160*math.sin(theta), cy-160*math.cos(theta), arrow=tk.LAST, width=5, fill="#e36c24")
    canvas.create_text(cx, cy+65, text=f"Ball {angle:.0f}°" if detected else "No ball", font=("Arial", 16, "bold"))
    status.set("raw / corrected signal   •   0° front, positive clockwise")

def poll():
    while True:
        try:
            draw(events.get_nowait())
        except queue.Empty:
            break
    root.after(50, poll)

def close():
    link.close()
    root.destroy()

root.protocol("WM_DELETE_WINDOW", close)
root.after(50, poll)
root.mainloop()

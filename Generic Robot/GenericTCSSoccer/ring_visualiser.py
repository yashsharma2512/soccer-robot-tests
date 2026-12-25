#!/usr/bin/env python3
"""Show IRRingTest data, with a selectable serial port."""
import argparse
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk
import serial
from serial.tools import list_ports

parser = argparse.ArgumentParser(description="Visualise the soccer robot IR ring")
parser.add_argument("port", nargs="?", help="Optional serial port")
args = parser.parse_args()
events = queue.Queue()
link = None
connection_id = 0
# Signal threshold matches the default IR_ACQUIRE_COUNTS in RobotConfig.h.
# Change this if you change that threshold in the IR test.
ESTIMATE_THRESHOLD = 24
ESTIMATE_HOLD_SECONDS = 0.25
last_estimate_time = 0.0
last_estimate_angle = 0.0
root = tk.Tk()
root.title("IR ring")
controls = tk.Frame(root)
controls.pack(pady=8)
tk.Label(controls, text="Serial port").pack(side=tk.LEFT)
port = tk.StringVar(value=args.port or "")
ports = ttk.Combobox(controls, textvariable=port, width=35)
ports.pack(side=tk.LEFT, padx=5)
canvas = tk.Canvas(root, width=640, height=640, background="#f4f6f5")
canvas.pack()
status = tk.StringVar(value="Select a port and connect. Keep the ball away during calibration.")
tk.Label(root, textvariable=status).pack()
def refresh_ports():
    available = [item.device for item in list_ports.comports()]
    ports["values"] = available
    if not port.get() and available:
        port.set(available[0])

def disconnect():
    global link, connection_id, last_estimate_time
    last_estimate_time = 0.0
    connection_id += 1
    if link is not None:
        link.close()
        link = None

def reader(connection, session):
    try:
        while connection.is_open:
            line = connection.readline().decode("ascii", errors="replace").strip()
            if line:
                events.put((session, "line", line))
    except (serial.SerialException, OSError) as exc:
        events.put((session, "error", str(exc)))

def connect():
    global link, connection_id
    selected = port.get().strip()
    if not selected:
        status.set("Choose or enter a serial port first.")
        return
    disconnect()
    canvas.delete("all")
    try:
        link = serial.Serial(selected, 115200, timeout=0.2)
    except (serial.SerialException, OSError, ValueError) as exc:
        status.set("Could not open port: " + str(exc))
        return
    status.set("Connected. Keep the ball away during calibration.")
    threading.Thread(target=reader, args=(link, connection_id), daemon=True).start()

def calibrate():
    if link is None or not link.is_open:
        status.set("Connect a serial port first.")
        return
    try:
        link.write(b"k")
        status.set("Calibrating. Keep the ball away.")
    except (serial.SerialException, OSError) as exc:
        disconnect()
        status.set("Serial disconnected: " + str(exc))

tk.Button(controls, text="Refresh", command=refresh_ports).pack(side=tk.LEFT)
tk.Button(controls, text="Connect", command=connect).pack(side=tk.LEFT, padx=5)
tk.Button(root, text="Calibrate with ball away", command=calibrate).pack(pady=8)
refresh_ports()

def draw(line):
    global last_estimate_time, last_estimate_angle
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
    now = time.monotonic()
    strongest_signal = max(sensor[2] for sensor in sensors)
    if detected or strongest_signal >= ESTIMATE_THRESHOLD:
        last_estimate_time = now
        last_estimate_angle = angle
    estimated = last_estimate_time > 0 and now - last_estimate_time <= ESTIMATE_HOLD_SECONDS
    if detected or estimated:
        display_angle = angle if detected else last_estimate_angle
        theta = math.radians(display_angle)
        color = "#e36c24" if detected else "#bc8421"
        canvas.create_line(cx, cy, cx+160*math.sin(theta), cy-160*math.cos(theta), arrow=tk.LAST, width=5, fill=color)
        label = f"Ball {display_angle:.0f}°" if detected else f"Estimate {display_angle:.0f}° (not confirmed)"
    else:
        label = "No ball"
    canvas.create_text(cx, cy+65, text=label, font=("Arial", 16, "bold"))
    status.set("raw / corrected signal   •   0° front, positive clockwise")

def poll():
    while True:
        try:
            session, kind, message = events.get_nowait()
            if session != connection_id:
                continue
            if kind == "error":
                disconnect()
                status.set("Serial disconnected: " + message)
            else:
                draw(message)
        except queue.Empty:
            break
    root.after(50, poll)

def close():
    disconnect()
    root.destroy()

root.protocol("WM_DELETE_WINDOW", close)
root.after(50, poll)
root.mainloop()

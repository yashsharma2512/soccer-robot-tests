#!/usr/bin/env python3
"""Show the six front IR receivers from IRFrontTest or espring."""

import argparse
from dataclasses import dataclass
import math
import time
import tkinter as tk
from tkinter import ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    raise SystemExit("Install pyserial first: python -m pip install pyserial")


POSITIONS = ("Far right", "Right", "Centre right", "Centre left", "Left", "Far left")


@dataclass(frozen=True)
class Sensor:
    pin: int
    raw: int
    signal: int
    ambient: int


@dataclass(frozen=True)
class Frame:
    detected: bool
    angle: float
    state: str
    acquire: int
    keep: int
    sensors: tuple[Sensor, ...]


def parse_frame(line):
    if not line.startswith("IRFRONT,"):
        return None
    fields = line.split(",")
    if len(fields) != 12:
        raise ValueError("Expected six sensor readings")
    detected = int(fields[1])
    angle = float(fields[2])
    acquire, keep = int(fields[4]), int(fields[5])
    sensors = []
    for field in fields[6:]:
        values = tuple(map(int, field.split(":")))
        if len(values) != 4:
            raise ValueError("Incomplete sensor reading")
        pin, raw, signal, ambient = values
        if not 0 <= pin <= 39 or any(not 0 <= value <= 4095 for value in values[1:]):
            raise ValueError("Sensor reading outside the ESP32 ADC range")
        sensors.append(Sensor(pin, raw, signal, ambient))
    if (
        detected not in (0, 1)
        or not math.isfinite(angle)
        or not -90 <= angle <= 90
        or not 0 < keep <= acquire <= 4095
        or len({sensor.pin for sensor in sensors}) != 6
        or not fields[3]
        or len(fields[3]) > 32
    ):
        raise ValueError("Invalid IR status")
    return Frame(bool(detected), angle, fields[3], acquire, keep, tuple(sensors))


class IRVisualiser:
    def __init__(self, root, initial_port=""):
        self.root = root
        self.link = None
        self.buffer = bytearray()
        self.frame = None
        self.last_frame_time = 0
        self.poll_id = None
        root.title("ESPRing — Front IR visualiser")
        root.minsize(760, 500)

        body = ttk.Frame(root, padding=14)
        body.pack(fill=tk.BOTH, expand=True)
        controls = ttk.Frame(body)
        controls.pack(fill=tk.X)
        ttk.Label(controls, text="COM port").pack(side=tk.LEFT)
        self.port = tk.StringVar(value=initial_port)
        self.ports = ttk.Combobox(controls, textvariable=self.port, width=25)
        self.ports.pack(side=tk.LEFT, padx=8)
        ttk.Button(controls, text="Refresh", command=self.refresh_ports).pack(side=tk.LEFT)
        self.connect_button = ttk.Button(controls, text="Connect", command=self.connect)
        self.connect_button.pack(side=tk.LEFT, padx=8)
        self.disconnect_button = ttk.Button(
            controls, text="Disconnect", command=self.disconnect, state=tk.DISABLED
        )
        self.disconnect_button.pack(side=tk.LEFT)

        actions = ttk.Frame(body)
        actions.pack(fill=tk.X, pady=(12, 8))
        self.stop_button = ttk.Button(
            actions, text="Stop motors", command=lambda: self.send_command("s"), state=tk.DISABLED
        )
        self.stop_button.pack(side=tk.LEFT)
        self.calibrate_button = ttk.Button(
            actions,
            text="Calibrate IR ambient — ball away",
            command=lambda: self.send_command("k"),
            state=tk.DISABLED,
        )
        self.calibrate_button.pack(side=tk.LEFT, padx=8)
        self.readout = tk.StringVar(value="Waiting for sensor data")
        ttk.Label(body, textvariable=self.readout, font=("Arial", 13, "bold")).pack(anchor=tk.W)
        self.details = tk.StringVar(value="Far right to far left · GPIO33, 32, 35, 34, SN, SP")
        ttk.Label(body, textvariable=self.details).pack(anchor=tk.W, pady=(4, 8))

        self.canvas = tk.Canvas(body, width=950, height=350, background="#f4f6f5", highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<Configure>", lambda event: self.draw())
        self.status = tk.StringVar(value="Choose or type a COM port, then Connect. Close Arduino Serial Monitor first.")
        ttk.Label(body, textvariable=self.status, wraplength=900).pack(anchor=tk.W, pady=(10, 4))
        self.device_message = tk.StringVar(value="IRFrontTest keeps motors stopped. With soccer firmware, lift the wheels for inspection.")
        ttk.Label(body, textvariable=self.device_message, wraplength=900).pack(anchor=tk.W)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.refresh_ports()
        self.draw()
        self.poll_id = root.after(50, self.poll)

    def refresh_ports(self):
        try:
            devices = sorted(item.device for item in list_ports.comports())
            self.ports["values"] = devices
            if not self.port.get() and devices:
                self.port.set(devices[0])
        except (serial.SerialException, OSError) as exc:
            self.status.set("Could not list ports: " + str(exc))

    def disconnect(self, message="Disconnected"):
        if self.link is not None:
            try:
                self.link.close()
            except (serial.SerialException, OSError):
                pass
        self.link = None
        self.buffer.clear()
        self.frame = None
        self.last_frame_time = 0
        self.ports.configure(state=tk.NORMAL)
        self.connect_button.configure(state=tk.NORMAL)
        self.disconnect_button.configure(state=tk.DISABLED)
        self.stop_button.configure(state=tk.DISABLED)
        self.calibrate_button.configure(state=tk.DISABLED)
        self.readout.set("Waiting for sensor data")
        self.details.set("Far right to far left · GPIO33, 32, 35, 34, SN, SP")
        self.status.set(message)
        self.draw()

    def connect(self):
        selected = self.port.get().strip()
        if not selected:
            self.status.set("Choose or type a COM port first.")
            return
        self.disconnect()
        connection = None
        try:
            connection = serial.Serial(baudrate=115200, timeout=0, write_timeout=0.2)
            # ESP32 auto-reset circuitry uses DTR and RTS.
            connection.dtr = False
            connection.rts = False
            connection.port = selected
            connection.open()
        except (serial.SerialException, OSError, ValueError) as exc:
            if connection is not None:
                connection.close()
            self.status.set("Could not open port. Close Serial Monitor and retry. " + str(exc))
            return
        self.link = connection
        self.ports.configure(state=tk.DISABLED)
        self.connect_button.configure(state=tk.DISABLED)
        self.disconnect_button.configure(state=tk.NORMAL)
        self.stop_button.configure(state=tk.NORMAL)
        self.calibrate_button.configure(state=tk.NORMAL)
        self.status.set(f"Connected to {selected} at 115200 baud. Waiting for ESPRing data.")
        self.device_message.set("Opening the port may reset the board. Keep the ball away during startup.")

    def send_command(self, command):
        if self.link is None:
            self.status.set("Connect a COM port first.")
            return
        try:
            data = (command + "\n").encode("ascii")
            if self.link.write(data) != len(data):
                raise serial.SerialTimeoutException("Incomplete command write")
        except (serial.SerialException, OSError) as exc:
            self.disconnect("Serial connection lost: " + str(exc))
            return
        self.device_message.set(
            "Capturing ambient light. Keep the ball away. Motors are stopped."
            if command == "k" else "Stop requested. Motors are stopped."
        )

    def poll(self):
        latest = None
        if self.link is not None:
            try:
                self.buffer.extend(self.link.read(min(self.link.in_waiting, 8192)))
                lines = self.buffer.split(b"\n")
                self.buffer = bytearray(lines.pop())
                for line in lines:
                    text = line.decode("ascii", errors="replace").strip()
                    if not text:
                        continue
                    try:
                        frame = parse_frame(text)
                    except ValueError as exc:
                        self.device_message.set("Invalid IR frame: " + str(exc))
                        continue
                    if frame is None:
                        self.device_message.set(text[:240])
                    else:
                        latest = frame
                if len(self.buffer) > 16384:
                    self.buffer.clear()
                    self.device_message.set("Discarded an oversized serial line.")
            except (serial.SerialException, OSError) as exc:
                self.disconnect("Serial connection lost: " + str(exc))
        if latest is not None:
            self.frame = latest
            self.last_frame_time = time.monotonic()
        if self.frame is not None:
            fresh = time.monotonic() - self.last_frame_time <= 1.0
            frame = self.frame
            ball = f"Ball {frame.angle:+.1f}°" if frame.detected else "No ball"
            self.readout.set(f"{ball}   ·   {frame.state}" if fresh else "No fresh IR data")
            self.details.set(
                f"Peak signal {max(sensor.signal for sensor in frame.sensors)} counts"
                f"   ·   Acquire {frame.acquire}   ·   Keep {frame.keep}"
                "   ·   Positive bearing = right"
            )
            self.status.set(
                f"Live on {self.port.get()} at 115200 baud"
                if fresh else "No IR frame for over 1 second. Check the connection and upload IRFrontTest or espring."
            )
            self.draw()
        self.poll_id = self.root.after(50, self.poll)

    def draw(self):
        canvas = self.canvas
        canvas.delete("all")
        width = max(760, canvas.winfo_width())
        height = max(350, canvas.winfo_height())
        if self.frame is None:
            canvas.create_text(
                width / 2, height / 2,
                text="Connect your ESP32 to view the six front sensors",
                font=("Arial", 14), fill="#53675e"
            )
            return
        frame = self.frame
        fresh = time.monotonic() - self.last_frame_time <= 1.0
        margin = 50
        canvas.create_line(margin, 50, width - margin, 50, fill="#9bb0a4", width=2)
        canvas.create_text(margin, 20, text="LEFT", anchor=tk.W)
        canvas.create_text(width / 2, 20, text="FRONT", font=("Arial", 11, "bold"))
        canvas.create_text(width - margin, 20, text="RIGHT", anchor=tk.E)
        if fresh and frame.detected:
            x = width / 2 + frame.angle / 90 * (width / 2 - margin)
            canvas.create_oval(x - 8, 42, x + 8, 58, fill="#df792e", outline="")

        peak = max(sensor.signal for sensor in frame.sensors)
        scale = max(4 * frame.acquire, peak, 1)
        strongest = max(range(6), key=lambda index: frame.sensors[index].signal)
        bar_bottom = height - 95
        bar_height = max(60, bar_bottom - 140)
        column = (width - 2 * margin) / 6
        for display_index, sensor_index in enumerate(reversed(range(6))):
            sensor = frame.sensors[sensor_index]
            x = margin + column * (display_index + 0.5)
            pin = {36: "SP / GPIO36", 39: "SN / GPIO39"}.get(sensor.pin, f"GPIO{sensor.pin}")
            active = fresh and frame.detected and sensor_index == strongest
            color = "#df792e" if active else "#67a38b" if fresh else "#b7c0ba"
            canvas.create_text(x, 88, text=f"{sensor_index + 1} · {POSITIONS[sensor_index]}", font=("Arial", 10, "bold"))
            canvas.create_text(x, 110, text=pin, fill="#53675e")
            half_width = min(30, column / 3)
            canvas.create_rectangle(x - half_width, bar_bottom - bar_height, x + half_width, bar_bottom, fill="#e2e9e4", outline="")
            canvas.create_rectangle(x - half_width, bar_bottom - sensor.signal / scale * bar_height, x + half_width, bar_bottom, fill=color, outline="")
            canvas.create_text(x, bar_bottom + 17, text=f"Signal {sensor.signal}", font=("Arial", 10, "bold"))
            canvas.create_text(x, bar_bottom + 38, text=f"Raw {sensor.raw}")
            canvas.create_text(x, bar_bottom + 59, text=f"Ambient {sensor.ambient}", fill="#53675e")
        canvas.create_text(width / 2, height - 12, text=f"Signal bar scale 0–{scale} counts", fill="#53675e")

    def close(self):
        if self.poll_id is not None:
            self.root.after_cancel(self.poll_id)
        self.disconnect()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", default="", help="Optional initial COM port")
    args = parser.parse_args()
    root = tk.Tk()
    IRVisualiser(root, args.port)
    root.mainloop()


if __name__ == "__main__":
    main()

import threading
import time
import hid
import numpy as np
from pose import Pose
import tkinter as tk
from collections import deque

from valve_indexed import IndexController


BG = "#0c1320"
CARD = "#162235"
GRID = "#2a3b52"
WHITE = "#eff5ff"
MUTED = "#a4b6ce"
MINT, BLUE, GOLD = "#50e3bd", "#76b5ff", "#ffc578"


class Monitor(IndexController):
    def __init__(self):
        super().__init__()
        self.imu = self.read_calibration()
        self.pose = Pose(self.imu)
        self.raw = {}
        self.state = None
        self.samples = deque(maxlen=500)

    def read_raw(self, interface=2, timeout_ms=100):
        if interface != 0 and interface not in self.handles:
            handle = hid.device()
            handle.open_path(self.paths[interface])
            handle.set_nonblocking(True)
            self.handles[interface] = handle
        data = super().read_raw(interface, timeout_ms)
        if data:
            self.raw[interface] = data
        return data


class Dashboard:
    def __init__(self, root):
        self.root = root
        root.title("Valve Index  /  Controller monitor")
        root.resizable(False, False)
        self.canvas = tk.Canvas(root, width=1264, height=650, bg=BG, highlightthickness=0)
        self.canvas.pack()
        self.controller = None
        self.message = "Looking for USB controller"
        self.stop = threading.Event()
        self.reset = threading.Event()
        self.snap = tk.BooleanVar(value=True)
        self.snap_radius = 0.05
        tk.Checkbutton(root, text="Snap near origin (up to 5 cm)", variable=self.snap,
                       command=self.toggle_snap, bg=CARD, fg=WHITE, selectcolor=GRID,
                       activebackground=CARD, activeforeground=MINT, anchor="w").place(
                           x=952, y=548, width=276, height=28)
        tk.Button(root, text="Reset pose  (R)", command=self.reset.set, bg=GRID, fg=WHITE,
                  relief="flat").place(x=952, y=584, width=276, height=32)
        root.bind("<r>", lambda event: self.reset.set())
        self.worker = threading.Thread(target=self.collect, daemon=True)
        self.worker.start()
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.draw()

    def toggle_snap(self):
        self.snap_radius = 0.05 if self.snap.get() else 0

    def close(self):
        self.stop.set()
        self.worker.join(0.3)
        self.root.destroy()

    def collect(self):
        while not self.stop.is_set():
            try:
                with Monitor() as device:
                    self.controller = device
                    last_report = time.monotonic()
                    while not self.stop.is_set():
                        if self.reset.is_set():
                            device.pose = Pose(device.imu)
                            self.reset.clear()
                        device.pose.snap_radius = self.snap_radius
                        samples = device.read_imu(10)
                        state = device.read(0)
                        if samples or state:
                            last_report = time.monotonic()
                        elif time.monotonic() - last_report > 2:
                            break

                        for sample in samples:
                            device.pose.update(sample)
                        device.samples.extend(samples)
                        if state:
                            device.state = state
                        if 1 in device.paths:
                            device.read_raw(1, 0)
            except (OSError, KeyError) as error:
                self.message = str(error) if isinstance(error, OSError) else f"Missing USB interface {error}"
                self.controller = None
                self.stop.wait(1)

    def label(self, x, y, text, color=WHITE, size=13, anchor="w", font="Segoe UI"):
        self.canvas.create_text(x, y, text=text, fill=color, anchor=anchor,
                                font=(font, -size, "bold" if size >= 15 else "normal"))

    def box(self, x, y, w, h, color=CARD):
        self.canvas.create_rectangle(x, y, x+w, y+h, fill=color, outline="")

    def plot(self, x, title, samples, key, limit):
        self.box(x, 316, 442, 185)
        self.label(x+16, 337, title, size=16)
        values = [s[key] for s in samples]
        peak = max((abs(v) for row in values for v in row), default=0)
        while peak > limit:
            limit *= 2
        self.label(x+426, 337, f"±{limit} counts", MUTED, anchor="e")
        for y in (361, 414, 467):
            self.box(x+16, y, 410, 1, GRID)
        for i, color in enumerate((MINT, BLUE, GOLD)):
            value = values[-1][i] if values else "—"
            self.label(x+16+i*140, 483, f"{'XYZ'[i]}  {value}", color, font="Consolas")
            if len(values) > 1:
                points = [(x+426-(len(values)-1-j)*410/499, 414-row[i]*53/limit)
                          for j, row in enumerate(values)]
                self.canvas.create_line(points, fill=color, width=2)

    def draw_pose(self, device):
        self.box(936, 56, 308, 577)
        self.label(952, 79, "3D motion", size=17)
        self.label(1228, 79, "Factory IMU" if device and device.imu else "Nominal IMU", GOLD, anchor="e")
        pose = device.pose if device else None
        if not pose or not pose.ready:
            self.label(1090, 246, "Hold still for one second" if device and device.samples else "Waiting for IMU", anchor="center")
            return

        self.label(1090, 111, "At rest" if pose.resting else "Moving", MINT if pose.resting else BLUE, anchor="center")
        pos, rotation = pose.position, pose.rotation
        view = np.array([[0.866, 0, -0.5], [0.25, -0.866, 0.433]])
        scale = 85 / max(0.22, np.linalg.norm(pos))
        origin = np.array([1090, 243])
        center = origin + scale * (view @ pos)
        for i in range(-3, 4):
            for a, b in [([i, 0, -3], [i, 0, 3]), ([-3, 0, i], [3, 0, i])]:
                self.canvas.create_line(*(origin+32*(view @ a)), *(origin+32*(view @ b)), fill=GRID)
        self.canvas.create_line(*origin, *center, fill=WHITE, dash=(3, 4))

        def project(points):
            return center + np.array(points) @ rotation.T @ view.T

        # Fixed-size controller glyph with a grip, top plate and tracking arc.
        for points, width, color in [
            ([(0, -40, 0), (0, 24, 0)], 21, "#56708f"),
            ([(-13, 24, 0), (13, 24, 0), (8, 24, -22), (-8, 24, -22), (-13, 24, 0)], 7, WHITE),
            ([(0, -38, 0), (30, -32, 0), (41, 8, 0), (28, 32, 0), (10, 24, 0)], 6, BLUE)
        ]:
            self.canvas.create_line(*project(points).ravel(), fill=color, width=width,
                                    smooth=len(points) > 2, capstyle="round")
        self.label(952, 411, "Relative position", size=15)
        self.label(1228, 411, "cm", MUTED, anchor="e")
        for i, color in enumerate((MINT, BLUE, GOLD)):
            end = project([48*np.eye(3)[i]])[0]
            self.canvas.create_line(*center, *end, fill=color, width=3, arrow="last")
            self.label(952+i*96, 441, f"{'XYZ'[i]} {100*pos[i]:+.1f}", color, font="Consolas")
        self.label(952, 476, "Rotation relative to start", size=15)
        angles = np.degrees([np.arctan2(rotation[2, 1], rotation[2, 2]),
                             np.arcsin(np.clip(-rotation[2, 0], -1, 1)),
                             np.arctan2(rotation[1, 0], rotation[0, 0])])
        for i, name in enumerate(["Roll", "Pitch", "Yaw"]):
            self.label(952+i*96, 504, f"{name} {angles[i]:.0f}°", font="Consolas")
        message = "Snapped to estimated origin" if pose.snapped else "Pause briefly to correct drift"
        self.label(952, 533, message, GOLD)

    def draw(self):
        self.canvas.delete("all")
        device = self.controller
        state = device.state if device and device.state else {}
        samples = device.samples.copy() if device else []
        self.label(20, 28, "Valve Index", size=23)
        self.label(164, 30, "USB" if device else "OFFLINE", MUTED)
        if not device:
            self.label(920, 28, self.message[:72], GOLD, 15, "e")
        elif not samples and not state:
            self.label(600, 28, "No data yet. Press System to wake.", GOLD, 15, "e")
        else:
            self.label(920, 28, device.serial, MINT, 15, "e")
            if not samples:
                self.label(300, 28, "Waiting for motion data", GOLD)
        battery = device.battery if device else None
        if battery:
            status = "Charging" if battery["charging"] else "Battery"
            self.label(660, 29, f'{status}  {battery["percent"]}%', GOLD)

        self.box(20, 56, 348, 244)
        self.label(36, 78, "Analogue inputs", size=16)
        self.label(352, 78, "0 – 255", MUTED, anchor="e")
        fields = ["trigger", "grip_force", "trackpad_force", "index", "middle", "ring", "pinky"]
        for i, key in enumerate(fields):
            y = 108+i*26
            value = (state if i < 3 else state.get("proximity", {})).get(key)
            name = key.replace("_", " ").capitalize()
            self.label(36, y, name if i < 3 else name+" prox.")
            self.box(150, y-4, 160, 8, GRID)
            self.box(150, y-4, (value or 0)*160/255, 8, MINT if i < 3 else BLUE)
            self.label(352, y, value if value is not None else "—", anchor="e", font="Consolas")

        self.box(384, 56, 264, 244)
        self.label(400, 78, "Controls", size=16)
        for x, title in [(527, "Touch"), (602, "Press")]:
            self.label(x, 79, title, MUTED, anchor="center")
        for i, key in enumerate(["a", "b", "trigger", "stick", "trackpad"]):
            y = 117+i*37
            self.label(400, y, key.upper() if i < 2 else key.capitalize())
            press = key if i < 2 else key+"_click"
            for x, field, color in [(527, key+"_touch", BLUE), (602, press, MINT)]:
                if field in state:
                    self.box(x-26, y-7, 52, 14, color if state[field] else GRID)
                else:
                    self.label(x, y, "—", MUTED, anchor="center")

        self.box(664, 56, 256, 244)
        title = "Trackpad" if state.get("trackpad_touch") else "Thumbstick"
        self.label(680, 78, title if state else "Position", size=16)
        self.canvas.create_oval(714, 104, 870, 260, outline=GRID, width=2)
        self.box(714, 182, 156, 1, GRID)
        self.box(792, 104, 1, 156, GRID)
        if state:
            x, y = state["xy"]
            self.label(792, 280, f"X {x:6}   Y {y:6}", anchor="center", font="Consolas")
            u, v = 792+x*78/32768, 182-y*78/32768
            self.canvas.create_oval(u-6, v-6, u+6, v+6, fill=MINT, outline="")

        self.plot(20, "Accelerometer", samples, "accel", 4096)
        self.plot(478, "Gyroscope", samples, "gyro", 512)
        self.box(20, 517, 900, 116)
        imu = samples[-1] if samples else {}
        self.label(36, 536, "Latest HID reports", size=15)
        if state:
            info = f'Input {state["sequence"]}   Buttons {state["buttons"]:08X}   Touch {state["touch"]:02X}'
            self.label(206, 536, info, MUTED, font="Consolas")
        if imu:
            self.label(904, 536, f'IMU {imu["sequence"]}   Ticks {imu["ticks"]}', MUTED, anchor="e", font="Consolas")
        names = ["IMU", "Optical", "Input"]
        for i, name in enumerate(names):
            data = device.raw.get(i) if device else None
            self.label(36, 563+24*i, name, MUTED)
            self.label(108, 563+24*i, data.hex() if data else "Waiting", WHITE, 11, font="Consolas")
        self.draw_pose(device)
        self.root.after(33, self.draw)


if __name__ == "__main__":
    root = tk.Tk()
    Dashboard(root)
    root.mainloop()




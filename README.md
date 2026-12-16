# Valve Indexed

Direct USB access to the wired Valve Index controller (28de:2300). Tested on Windows with Python 3.11. Install with `python -m pip install -e .` and run `python -m valve_indexed` for JSON lines. Stop with Ctrl+C.

On Windows, use the project interpreter for both setup and launch. The `hid` import comes from `hidapi`. Installing the separate `hid` package can cause a missing DLL error.

```powershell
.\.venv\Scripts\python.exe -m pip install -e .
.\.venv\Scripts\python.exe gui.py
```

```python
from valve_indexed import IndexController

with IndexController() as controller:
    while True:
        state = controller.read()
        if state:
            print(state["trigger"], state["grip_force"], state["proximity"])
```

Use `devices()` to list serial numbers and HID paths. Pass a serial to `IndexController(serial)` to select one.

- `read(timeout_ms=100)` returns a dictionary or None on timeout. Reports can slow down at rest. time_ns is host monotonic time at decoding. sequence wraps at 256.
- a, b, stick_click, trigger_click and the touch fields are booleans. buttons and touch preserve the masks.
- trigger, grip_force, trackpad_force and finger proximity are raw bytes (0â€“255). Proximity is not a joint angle.
- xy is a signed 16-bit pair. The reader assigns it to trackpad when the pad touch bit is set and stick otherwise. Simultaneous use is ambiguous. The other field is None.
- battery is None until a status report arrives, then contains percent and charging.
- `read_imu()` returns a list of new samples, possibly empty. accel and gyro are uncalibrated XYZ counts. ticks is the wrapping 32-bit device timestamp. Poll continuously to avoid losing samples. For simultaneous acquisition use a separate loop per interface.
- `read_raw(interface, timeout_ms=100)` returns bytes or empty bytes on timeout. Interfaces 0, 1 and 2 carry IMU, optical and controller data respectively. Raw reads consume reports.

No SteamVR runtime is required. This reader does not compute tracked pose or skeletal animation.

Protocol reference: [libsurvive Vive driver](https://github.com/cntools/libsurvive/blob/master/src/driver_vive.c). Wired input masks were checked against USB captures.

## Live dashboard

Run `python gui.py` from this folder. The Tkinter window refreshes about 30 times per second and retries when disconnected. Blue indicates touch and green indicates press. The motion plots show the last 500 samples with independent vertical scales. The bottom panel shows the latest raw report per interface in hex. Optical stays on Waiting until a report arrives.

## 3D motion

Hold the handset still for one second at startup or after pressing R. The glyph starts upright by convention. Its axes and position are relative to the initial sensor frame. The dashed line joins the origin to the current estimate. The view automatically zooms out for larger movements.

The tracker uses factory calibration when available and estimates gravity and gyro bias during startup. It integrates motion from the onboard IMU only. For short moves it includes the last 30 samples before motion detection and corrects displacement using zero velocity at both ends. After turns it also estimates a changing gravity error from the two endpoints. From three to four seconds it blends into the damped live estimate. Position and yaw drift remain possible. Slow or constant-speed motion can be missed.

### Returning to the starting point

Press R while stationary at your starting point. Hold still for one second, move, then pause for about half a second at each destination. Snap near origin is enabled by default. At a detected stop the GUI zeros an estimated distance below both 5 cm and 20% of the peak distance since the last snap or reset. It labels the correction. This can also zero an intentional nearby stop. Uncheck it before moving to see the unsnapped estimate, or use Pose(imu, snap_radius=0) in Python. Disabling it does not undo a previous snap.

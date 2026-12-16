# Valve Indexed

A Python library and live dashboard for a Valve Index controller connected over USB. It reads HID reports directly, so SteamVR is optional.

![Live dashboard showing finger proximity, buttons, thumbstick position, motion sensors, raw HID reports and the controller at rest](dashboard.png)

## Quick start

Use Python 3.9 or newer with Tkinter. Tested on Windows with Python 3.11.

From the repository directory, run these commands in PowerShell.

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -e .
python gui.py
```

The install pulls in NumPy and `hidapi`. The separate package named `hid` conflicts with `hidapi`.

Connect the controller with a USB data cable and press the System button to wake it. Hold it still for one second while the dashboard calibrates. To stream input reports as JSON lines in the terminal, run `python -m valve_indexed`. Press Ctrl+C to stop.

## Dashboard

- **Controls** show touch in blue and presses in green. The thumbstick and trackpad share one pair of coordinates. Touching the trackpad switches the display to it.
- **Analogue inputs** show trigger travel, grip force, trackpad force and four finger proximity readings on a 0–255 scale. Proximity measures sensor response, not joint angles.
- **Motion plots** show the last 500 accelerometer and gyroscope samples in raw counts.
- **HID reports** show the latest packet from each interface in hexadecimal. A panel shows *Waiting* until its first packet arrives. Battery level and charging status appear when the controller sends a status report.

### 3D motion

Press **R** or click **Reset pose** while stationary to set the origin. The dashboard uses the onboard accelerometer and gyroscope to estimate relative position in centimetres and rotation in degrees. It reads factory calibration when available and falls back to nominal sensor ranges.

Position and yaw can drift. Pause briefly after a movement to let the tracker correct its velocity estimate. **Snap near origin** rounds a stopped position to zero when the estimated distance is below both 5 cm and 20% of the peak distance since the last reset or snap. Turn it off to see small offsets near the starting point.

## Python API

```python
from valve_indexed import IndexController

with IndexController() as controller:
    while True:
        state = controller.read()
        if state is not None:
            print(state["trigger"], state["grip_force"], state["proximity"])
```

Use `devices()` from `valve_indexed` to list connected controllers by serial number. Pass a serial to `IndexController(serial)` to select one.

| Method | Returns |
| --- | --- |
| `read()` | Input dictionary, or `None` on timeout |
| `read_imu()` | List of new samples with `accel`, `gyro`, `ticks` and `sequence` |
| `read_calibration()` | Factory IMU settings, or `None` if unavailable |
| `read_raw(interface)` | Report bytes from IMU (0), optical (1) or controls (2). Raw reads consume the report. |

Run the tests with `python -m unittest`.

## Reference

The USB protocol and IMU calibration code draw on the [libsurvive Vive driver](https://github.com/collabora/libsurvive/blob/44b1e2f0cb95e5697bc0b86f58fd8520a813b713/src/driver_vive.c).

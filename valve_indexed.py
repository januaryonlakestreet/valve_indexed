import json
import struct
import time
import zlib

import hid


def devices():
    paths = {}
    for device in hid.enumerate(0x28de, 0x2300):
        serial = device["serial_number"]
        paths.setdefault(serial, {})[device["interface_number"]] = device["path"]
    return paths


class IndexController:
    def __init__(self, serial=None):
        paths = devices()
        if serial is None:
            serial = next(iter(paths), None)
        if serial not in paths:
            raise OSError("No matching wired Valve Index controller")
        self.serial = serial
        self.paths = paths[serial]
        self.handles = {}
        self.last_ticks = None
        self.battery = None
        self.streaming = False

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def close(self):
        for handle in self.handles.values():
            handle.close()
        self.handles.clear()
        self.streaming = False
        self.last_ticks = None

    def _handle(self, interface):
        if interface not in self.handles:
            handle = hid.device()
            handle.open_path(self.paths[interface])
            self.handles[interface] = handle
        return self.handles[interface]

    def read_calibration(self):
        handle = self._handle(0)

        def feature(report):
            for _ in range(8):
                try:
                    return bytes(handle.get_feature_report(report, 65))
                except OSError:
                    time.sleep(0.01)
            raise OSError("IMU feature report unavailable")

        try:
            modes = feature(1)
            feature(0x10)
            data = bytearray()
            for _ in range(256):
                chunk = feature(0x11)
                if not chunk[1]:
                    break
                data.extend(chunk[2:2+chunk[1]])
            imu = json.loads(zlib.decompress(data))["imu"]
            imu["gyro_range"] = (250, 500, 1000, 2000)[modes[1]]
            imu["acc_range"] = (2, 4, 8, 16)[modes[2]]
            return imu
        except (OSError, IndexError, KeyError, ValueError, zlib.error):
            return None

    def read_raw(self, interface=2, timeout_ms=100):
        handle = self._handle(interface)
        data = bytes(handle.read(64, timeout_ms))
        if not self.streaming and interface in (0, 2):
            if not data:
                # A charging controller can enumerate with USB reports disabled.
                self._handle(0).send_feature_report(bytes([4, 0, 0, 0, 0]))
            self.streaming = True
        return data

    def read_imu(self, timeout_ms=100):
        data = self.read_raw(0, timeout_ms)
        if len(data) < 52 or data[0] != 0x20:
            return []

        # Three rotating slots, each with a wrapping 32-bit device clock.
        slots = list(struct.iter_unpack("<6hIB", data[1:52]))
        if self.last_ticks is None:
            self.last_ticks = slots[0][6]
            for slot in slots[1:]:
                if (slot[6] - self.last_ticks) % 2**32 > 2**31:
                    self.last_ticks = slot[6]
            self.last_ticks -= 1

        samples = []
        for slot in sorted(slots, key=lambda s: (s[6] - self.last_ticks) % 2**32):
            if 0 < (slot[6] - self.last_ticks) % 2**32 < 2**31:
                self.last_ticks = slot[6]
                samples.append(dict(accel=slot[:3], gyro=slot[3:6], ticks=slot[6], sequence=slot[7]))
        return samples

    def read(self, timeout_ms=100):
        deadline = time.monotonic() + timeout_ms / 1000
        while True:
            data = self.read_raw(2, timeout_ms)
            if not data:
                return None
            if data[:4] == b"\x01\x00\x07\x3c":
                state = decode_input(data)
                state["battery"] = self.battery
                return state
            if data[:4] == b"\x01\x00\x04\x0b":
                self.battery = dict(percent=data[14] & 127, charging=bool(data[14] & 128))
            timeout_ms = int((deadline - time.monotonic()) * 1000)
            if timeout_ms <= 0:
                return None


def decode_input(data):
    buttons, trigger = struct.unpack_from("<IB", data, 8)
    xy = struct.unpack_from("<hh", data, 16)
    touch, middle, ring, pinky, index, grip, force = data[21:28]
    pad = bool(buttons & 0x100000)

    return {
        "time_ns": time.monotonic_ns(),
        "sequence": data[4],
        "buttons": buttons,
        "touch": touch,
        "a": bool(buttons & 4),
        "b": bool(buttons & 0x1000),
        "stick_click": bool(buttons & 0x40000),
        "trigger_click": bool(buttons & 1),
        "trigger": trigger,
        "trigger_touch": bool(touch & 1),
        "a_touch": bool(touch & 16),
        "b_touch": bool(touch & 32),
        "stick_touch": bool(touch & 64),
        "trackpad_touch": pad,
        "xy": xy,
        "stick": None if pad else xy,
        "trackpad": xy if pad else None,
        "trackpad_force": force,
        "grip_force": grip,
        "proximity": dict(index=index, middle=middle, ring=ring, pinky=pinky),
    }


if __name__ == "__main__":
    with IndexController() as controller:
        try:
            while True:
                state = controller.read()
                if state:
                    print(json.dumps(state))
        except KeyboardInterrupt:
            pass

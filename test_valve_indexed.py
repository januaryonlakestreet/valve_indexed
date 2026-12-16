import zlib
import struct
import unittest
from unittest.mock import Mock, patch

from valve_indexed import IndexController, decode_input


class TestController(unittest.TestCase):
    def test_controls(self):
        data = bytes.fromhex("0100073cd300000005001000ff000000417be40da139ddf6fffa1a00")
        state = decode_input(data)
        self.assertTrue(state["trigger_click"] and state["a"])
        self.assertFalse(state["b"])
        self.assertEqual(state["trackpad"], (31553, 3556))
        self.assertEqual(state["proximity"]["index"], 250)
        self.assertEqual(state["grip_force"], 26)

    def test_imu_wrap(self):
        controller = IndexController.__new__(IndexController)
        controller.last_ticks = None
        slots = [struct.pack("<6hIB", 1, 2, 3, 4, 5, 6, t, t % 256)
                 for t in (0, 1, 2**32 - 1)]
        controller.read_raw = Mock(return_value=b"\x20" + b"".join(slots))
        self.assertEqual([s["sequence"] for s in controller.read_imu()], [255, 0, 1])
        self.assertEqual(controller.read_imu(), [])

    @patch("valve_indexed.devices", return_value={"test": {0: b"imu", 2: b"input"}})
    @patch("valve_indexed.hid.device")
    def test_start_stream(self, device, devices):
        handle = device.return_value
        handle.read.return_value = []
        with IndexController() as controller:
            controller.read(0)
            controller.read_imu(10)
            handle.send_feature_report.assert_called_once_with(bytes([4, 0, 0, 0, 0]))

    def test_calibration(self):
        controller = IndexController.__new__(IndexController)
        handle = Mock()
        controller._handle = Mock(return_value=handle)
        data = zlib.compress(b'{"imu":{"acc_scale":[1,1,1]}}')
        handle.get_feature_report.side_effect = [
            bytes([1, 3, 2]), bytes([16]), bytes([17, 8])+data[:8],
            bytes([17, len(data)-8])+data[8:], bytes([17, 0])]
        imu = controller.read_calibration()
        self.assertEqual(imu, dict(acc_scale=[1, 1, 1], acc_range=8, gyro_range=2000))
        handle.get_feature_report.side_effect = [bytes([1, 3, 2]), bytes([16]), bytes([17, 0])]
        self.assertIsNone(controller.read_calibration())

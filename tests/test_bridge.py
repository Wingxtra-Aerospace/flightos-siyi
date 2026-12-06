import math
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "app"))

from pymavlink.dialects.v20 import ardupilotmega as mavlink  # noqa: E402

import mavlink_bridge  # noqa: E402
import siyi  # noqa: E402

NAN = float("nan")


class FakeCamera(siyi.SiyiCamera):
    def __init__(self) -> None:
        super().__init__(("127.0.0.1", 9))
        self.calls = []

    def send(self, cmd: int, payload: bytes = b"") -> None:
        self.calls.append((cmd, payload))


def make_bridge() -> mavlink_bridge.MavlinkBridge:
    return mavlink_bridge.MavlinkBridge(FakeCamera(), "udpout:127.0.0.1:9")


def set_attitude(q, rates=(NAN, NAN, NAN), flags=0):
    return mavlink.MAVLink_gimbal_device_set_attitude_message(1, 154, flags, q, *rates)


def command(cmd, *params, target=mavlink_bridge.CAMERA_COMPONENT):
    params = list(params) + [0] * (7 - len(params))
    return mavlink.MAVLink_command_long_message(1, target, cmd, 0, *params)


class SiyiFraming(unittest.TestCase):
    def test_round_trip(self) -> None:
        frame = siyi.encode(siyi.CMD_ATTITUDE, b"\x01\x02", 7)
        self.assertEqual(siyi.decode(frame), (siyi.CMD_ATTITUDE, b"\x01\x02"))

    def test_corrupt_frame_is_dropped(self) -> None:
        frame = bytearray(siyi.encode(siyi.CMD_ATTITUDE, b"\x01\x02", 7))
        frame[-1] ^= 0xFF
        self.assertIsNone(siyi.decode(bytes(frame)))

    def test_known_crc(self) -> None:
        # Request firmware version, from SIYI's SDK manual
        self.assertEqual(siyi.encode(siyi.CMD_FIRMWARE, b"", 0).hex(), "5566010000000001" + "64c4")

    def test_attitude_reply_updates_state(self) -> None:
        camera = FakeCamera()
        camera._handle(siyi.CMD_ATTITUDE, struct.pack("<hhhhhh", 150, -300, 5, 0, 0, 0))
        self.assertEqual((camera.attitude.yaw, camera.attitude.pitch, camera.attitude.roll), (15.0, -30.0, 0.5))
        self.assertTrue(camera.connected)

    def test_served_streams_are_switched_back_to_h264(self) -> None:
        camera = FakeCamera()
        camera._handle(siyi.CMD_GET_ENCODER, struct.pack("<BBHHHB", 1, siyi.H265, 1920, 1080, 2048, 30))
        camera._handle(siyi.CMD_GET_ENCODER, struct.pack("<BBHHHB", 2, siyi.H264, 1280, 720, 1536, 30))
        camera._handle(siyi.CMD_GET_ENCODER, struct.pack("<BBHHHB", 0, siyi.H265, 1920, 1080, 10240, 30))
        self.assertEqual(
            camera.calls, [(siyi.CMD_SET_ENCODER, struct.pack("<BBHHHB", 1, siyi.H264, 1920, 1080, 2048, 0))]
        )


class GimbalDevice(unittest.TestCase):
    def test_angles_are_sent_with_siyi_yaw_sign(self) -> None:
        bridge = make_bridge()
        bridge.handle_set_attitude(set_attitude(mavlink_bridge.euler_to_quaternion(0, math.radians(-30), math.radians(20))))
        cmd, payload = bridge.camera.calls[-1]
        self.assertEqual(cmd, siyi.CMD_SET_ANGLES)
        self.assertEqual(struct.unpack("<hh", payload), (-200, -300))

    def test_earth_frame_yaw_is_made_relative_to_the_vehicle(self) -> None:
        bridge = make_bridge()
        bridge.vehicle_yaw = math.radians(90)
        flags = mavlink.GIMBAL_DEVICE_FLAGS_YAW_LOCK
        bridge.handle_set_attitude(set_attitude(mavlink_bridge.euler_to_quaternion(0, 0, math.radians(100)), flags=flags))
        self.assertEqual(struct.unpack("<hh", bridge.camera.calls[-1][1]), (-100, 0))

    def test_rates_become_speeds(self) -> None:
        bridge = make_bridge()
        bridge.handle_set_attitude(set_attitude([NAN] * 4, (0, math.radians(45), math.radians(-90))))
        cmd, payload = bridge.camera.calls[-1]
        self.assertEqual(cmd, siyi.CMD_ROTATE)
        self.assertEqual(struct.unpack("<bb", payload), (100, 50))

    def test_repeated_targets_are_sent_once(self) -> None:
        bridge = make_bridge()
        msg = set_attitude(mavlink_bridge.euler_to_quaternion(0, math.radians(-30), 0))
        for _ in range(50):
            bridge.handle_set_attitude(msg)
        self.assertEqual(len([call for call in bridge.camera.calls if call[0] == siyi.CMD_SET_ANGLES]), 1)
        stop = set_attitude([NAN] * 4, (0, 0, 0))
        for _ in range(50):
            bridge.handle_set_attitude(stop)
        self.assertEqual(len([call for call in bridge.camera.calls if call[0] == siyi.CMD_ROTATE]), 1)

    def test_retract_looks_down(self) -> None:
        bridge = make_bridge()
        bridge.handle_set_attitude(set_attitude([NAN] * 4, (0, 0, 0), mavlink.GIMBAL_DEVICE_FLAGS_RETRACT))
        self.assertEqual(struct.unpack("<hh", bridge.camera.calls[-1][1]), (0, -900))

    def test_information_and_status_encode(self) -> None:
        bridge = make_bridge()
        bridge.send_gimbal_information()
        bridge.send_camera_information()
        bridge.send_capture_status()
        bridge.send_attitude_status()


class CameraCommands(unittest.TestCase):
    def test_continuous_zoom(self) -> None:
        bridge = make_bridge()
        bridge.handle_camera_command(command(mavlink.MAV_CMD_SET_CAMERA_ZOOM, mavlink.ZOOM_TYPE_CONTINUOUS, -0.8))
        self.assertEqual(bridge.camera.calls[-1], (siyi.CMD_MANUAL_ZOOM, b"\xff"))
        bridge.handle_camera_command(command(mavlink.MAV_CMD_SET_CAMERA_ZOOM, mavlink.ZOOM_TYPE_CONTINUOUS, 0))
        self.assertEqual(bridge.camera.calls[-1], (siyi.CMD_MANUAL_ZOOM, b"\x00"))

    def test_range_zoom_uses_the_camera_maximum(self) -> None:
        bridge = make_bridge()
        bridge.camera.max_zoom = 11.0
        bridge.handle_camera_command(command(mavlink.MAV_CMD_SET_CAMERA_ZOOM, mavlink.ZOOM_TYPE_RANGE, 50))
        self.assertEqual(bridge.camera.calls[-1], (siyi.CMD_ABSOLUTE_ZOOM, bytes([6, 0])))

    def test_thermal_source(self) -> None:
        bridge = make_bridge()
        bridge.handle_camera_command(command(mavlink.MAV_CMD_SET_CAMERA_SOURCE, 0, 2, 1))
        self.assertEqual(bridge.camera.calls[-1], (siyi.CMD_SET_IMAGE_MODE, bytes([7])))

    def test_video_streams_are_announced_with_the_relay_address(self) -> None:
        bridge = make_bridge()
        sent = []
        bridge.camera_mav.video_stream_information_send = lambda *args: sent.append(args)
        bridge.video_base = lambda: "rtsp://192.168.1.166:8555"
        bridge.handle_camera_command(command(mavlink.MAV_CMD_REQUEST_MESSAGE, mavlink.MAVLINK_MSG_ID_VIDEO_STREAM_INFORMATION, 0))
        self.assertEqual([args[-1] for args in sent], [b"rtsp://192.168.1.166:8555/video1", b"rtsp://192.168.1.166:8555/video2"])
        bridge.send_video_streams(1, status=True)
        bridge.video_base = lambda: ""
        self.assertFalse(bridge.send_video_streams(0, status=False))

    def test_recording_toggles_only_on_change(self) -> None:
        bridge = make_bridge()
        bridge.handle_camera_command(command(mavlink.MAV_CMD_VIDEO_START_CAPTURE))
        bridge.handle_camera_command(command(mavlink.MAV_CMD_VIDEO_START_CAPTURE))
        toggles = [call for call in bridge.camera.calls if call == (siyi.CMD_PHOTO_RECORD, bytes([siyi.RECORD_TOGGLE]))]
        self.assertEqual(len(toggles), 1)
        self.assertTrue(bridge.recording)


if __name__ == "__main__":
    unittest.main()

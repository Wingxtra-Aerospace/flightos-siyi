"""Presents the SIYI camera on MAVLink as a gimbal device (for ArduPilot's MNT_TYPE=6) and a camera."""

import math
import os
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from siyi import SiyiCamera

# Gimbal protocol v2 messages exist only in MAVLink 2
os.environ["MAVLINK20"] = "1"
mavutil.set_dialect("ardupilotmega")

GIMBAL_COMPONENT = mavlink.MAV_COMP_ID_GIMBAL
# ArduPilot's MAVLink camera driver (CAM1_TYPE=5) looks for its camera at component 100. Nothing else may announce
# itself there: turn off "Announce as the autopilot's camera" in DroneEngage and MAVLink on video manager streams
CAMERA_COMPONENT = mavlink.MAV_COMP_ID_CAMERA
# How often to repeat a request the autopilot didn't act on
AUTOPILOT_STATE_STOP_SECONDS = 5.0
# Full stick on SIYI's -100..100 speed scale turns the gimbal at about this rate
SIYI_MAX_RATE_DEG = 90.0
NAN = float("nan")

# The camera's two RTSP streams with the encoder settings FlightOS gives them
VIDEO_STREAMS: List[Dict[str, Any]] = [
    {"id": 1, "name": "Main", "path": "video1", "width": 1920, "height": 1080, "bitrate": 4000},
    {"id": 2, "name": "Sub", "path": "video2", "width": 1280, "height": 720, "bitrate": 2048},
]


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def quaternion_to_euler(q: Any) -> Tuple[float, float, float]:
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def wrap_degrees(angle: float) -> float:
    return (angle + 180) % 360 - 180


def rate_to_speed(rate_rad: float) -> int:
    return max(-100, min(100, round(math.degrees(rate_rad) / SIYI_MAX_RATE_DEG * 100)))


class MavlinkBridge:
    def __init__(
        self,
        camera: SiyiCamera,
        url: str,
        system_id: int = 1,
        model: str = "NV10",
        camera_component: int = CAMERA_COMPONENT,
        video_base: Optional[Callable[[], str]] = None,
    ) -> None:
        # Returns the RTSP base ground stations use, e.g. rtsp://192.168.1.166:8555, or "" for no video
        self.video_base = video_base or (lambda: "")
        self.camera_component = camera_component
        self.camera = camera
        self.system_id = system_id
        self.model = model
        self.connection = mavutil.mavlink_connection(url, source_system=system_id, source_component=GIMBAL_COMPONENT)
        self.gimbal = mavlink.MAVLink(self.connection, srcSystem=system_id, srcComponent=GIMBAL_COMPONENT)
        self.camera_mav = mavlink.MAVLink(self.connection, srcSystem=system_id, srcComponent=camera_component)
        self.vehicle_yaw: Optional[float] = None
        self.last_autopilot_command = 0.0
        self.last_target: Tuple[Any, ...] = ()
        self.last_target_sent = 0.0
        self.autopilot_state_stopped = -math.inf
        self.recording = False
        self.started = time.monotonic()
        self.received: Dict[str, int] = {}

    def boot_ms(self) -> int:
        return int((time.monotonic() - self.started) * 1000) & 0xFFFFFFFF

    def _ack(self, mav: Any, msg: Any, result: int = mavlink.MAV_RESULT_ACCEPTED) -> None:
        mav.command_ack_send(msg.command, result, 0, 0, msg.get_srcSystem(), msg.get_srcComponent())

    def send_gimbal_information(self) -> None:
        flags = (
            mavlink.GIMBAL_DEVICE_CAP_FLAGS_HAS_NEUTRAL
            | mavlink.GIMBAL_DEVICE_CAP_FLAGS_HAS_PITCH_AXIS
            | mavlink.GIMBAL_DEVICE_CAP_FLAGS_HAS_PITCH_FOLLOW
            | mavlink.GIMBAL_DEVICE_CAP_FLAGS_HAS_PITCH_LOCK
            | mavlink.GIMBAL_DEVICE_CAP_FLAGS_HAS_YAW_AXIS
            | mavlink.GIMBAL_DEVICE_CAP_FLAGS_HAS_YAW_FOLLOW
        )
        self.gimbal.gimbal_device_information_send(
            self.boot_ms(),
            b"SIYI",
            self.model.encode()[:31],
            b"",
            0,
            0,
            0,
            flags,
            0,
            NAN,
            NAN,
            math.radians(-90),
            math.radians(25),
            math.radians(-180),
            math.radians(180),
        )

    def send_camera_information(self) -> None:
        flags = (
            mavlink.CAMERA_CAP_FLAGS_CAPTURE_IMAGE
            | mavlink.CAMERA_CAP_FLAGS_CAPTURE_VIDEO
            | mavlink.CAMERA_CAP_FLAGS_HAS_BASIC_ZOOM
        )
        if self.video_base():
            flags |= mavlink.CAMERA_CAP_FLAGS_HAS_VIDEO_STREAM
        self.camera_mav.camera_information_send(
            self.boot_ms(), b"SIYI".ljust(32, b"\0"), self.model.encode().ljust(32, b"\0")[:32],
            0, NAN, NAN, NAN, 0, 0, 0, flags, 0, b"",
        )

    def send_video_streams(self, stream_id: int, status: bool) -> bool:
        base = self.video_base()
        streams = [stream for stream in VIDEO_STREAMS if stream_id in (0, stream["id"])]
        if not base or not streams:
            return False
        for stream in streams:
            _, width, height, bitrate = self.camera.encoders.get(
                stream["id"], (0, stream["width"], stream["height"], stream["bitrate"])
            )
            if status:
                self.camera_mav.video_stream_status_send(
                    stream["id"], mavlink.VIDEO_STREAM_STATUS_FLAGS_RUNNING, 30, width, height, bitrate, 0, 0,
                )
            else:
                self.camera_mav.video_stream_information_send(
                    stream["id"], len(VIDEO_STREAMS), mavlink.VIDEO_STREAM_TYPE_RTSP,
                    mavlink.VIDEO_STREAM_STATUS_FLAGS_RUNNING, 30, width, height,
                    bitrate, 0, 0, stream["name"].encode(), f"{base}/{stream['path']}".encode(),
                )
        return True

    def send_capture_status(self) -> None:
        self.camera_mav.camera_capture_status_send(self.boot_ms(), 0, int(self.recording), 0, 0, NAN, 0)

    def send_attitude_status(self) -> None:
        attitude = self.camera.attitude
        # SIYI turns yaw positive to the left; MAVLink is positive to the right
        q = euler_to_quaternion(math.radians(attitude.roll), math.radians(attitude.pitch), math.radians(-attitude.yaw))
        flags = (
            mavlink.GIMBAL_DEVICE_FLAGS_ROLL_LOCK
            | mavlink.GIMBAL_DEVICE_FLAGS_PITCH_LOCK
            | mavlink.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME
        )
        failure = 0 if self.camera.connected else mavlink.GIMBAL_DEVICE_ERROR_FLAGS_COMMS_ERROR
        self.gimbal.gimbal_device_attitude_status_send(0, 0, self.boot_ms(), flags, q, NAN, NAN, NAN, failure)

    def autopilot_target(self, msg: Any) -> Tuple[Any, ...]:
        if msg.flags & mavlink.GIMBAL_DEVICE_FLAGS_RETRACT:
            return ("angles", 0.0, -90.0)
        if msg.flags & mavlink.GIMBAL_DEVICE_FLAGS_NEUTRAL:
            return ("center",)
        if not any(math.isnan(value) for value in msg.q):
            _, pitch, yaw = quaternion_to_euler(msg.q)
            yaw_deg = math.degrees(yaw)
            if msg.flags & mavlink.GIMBAL_DEVICE_FLAGS_YAW_LOCK and self.vehicle_yaw is not None:
                yaw_deg = wrap_degrees(yaw_deg - math.degrees(self.vehicle_yaw))
            # SIYI turns yaw positive to the left; half a degree is finer than the gimbal holds
            return ("angles", round(-yaw_deg * 2) / 2, round(math.degrees(pitch) * 2) / 2)
        yaw_rate = 0.0 if math.isnan(msg.angular_velocity_z) else msg.angular_velocity_z
        pitch_rate = 0.0 if math.isnan(msg.angular_velocity_y) else msg.angular_velocity_y
        return ("rotate", -rate_to_speed(yaw_rate), rate_to_speed(pitch_rate))

    def handle_set_attitude(self, msg: Any) -> None:
        now = time.monotonic()
        self.last_autopilot_command = now
        target = self.autopilot_target(msg)
        moving = target[0] == "rotate" and target[1:] != (0, 0)
        # ArduPilot repeats its target tens of times a second: pass on changes only, so a steady target
        # doesn't undo moves made from the control page, but keep refreshing a turn so its watchdog holds
        if target == self.last_target and not (moving and now - self.last_target_sent > 0.2):
            return
        self.last_target = target
        self.last_target_sent = now
        if target[0] == "angles":
            self.camera.set_angles(target[1], target[2])
        elif target[0] == "center":
            self.camera.center()
        else:
            self.camera.rotate(target[1], target[2])

    def handle_camera_command(self, msg: Any) -> None:
        command = msg.command
        if command == mavlink.MAV_CMD_SET_CAMERA_ZOOM:
            zoom_type, value = int(msg.param1), msg.param2
            if zoom_type == mavlink.ZOOM_TYPE_CONTINUOUS:
                self.camera.manual_zoom(0 if abs(value) < 0.1 else int(math.copysign(1, value)))
            elif zoom_type == mavlink.ZOOM_TYPE_RANGE:
                self.camera.absolute_zoom(1 + (self.camera.max_zoom - 1) * max(0.0, min(100.0, value)) / 100)
            elif zoom_type == mavlink.ZOOM_TYPE_STEP:
                self.camera.absolute_zoom(self.camera.zoom + value)
            else:
                self._ack(self.camera_mav, msg, mavlink.MAV_RESULT_UNSUPPORTED)
                return
        elif command == mavlink.MAV_CMD_SET_CAMERA_SOURCE:
            mode = {(1, 2): 3, (2, 1): 7, (1, 0): 4, (2, 0): 8}.get((int(msg.param2), int(msg.param3)))
            if mode is None:
                self._ack(self.camera_mav, msg, mavlink.MAV_RESULT_DENIED)
                return
            self.camera.set_image_mode(mode)
        elif command == mavlink.MAV_CMD_IMAGE_START_CAPTURE:
            self.camera.photo()
        elif command in (mavlink.MAV_CMD_VIDEO_START_CAPTURE, mavlink.MAV_CMD_VIDEO_STOP_CAPTURE):
            wanted = command == mavlink.MAV_CMD_VIDEO_START_CAPTURE
            if wanted != self.recording:
                self.camera.toggle_record()
                self.recording = wanted
        elif command == mavlink.MAV_CMD_REQUEST_MESSAGE:
            message_id = int(msg.param1)
            if message_id == mavlink.MAVLINK_MSG_ID_CAMERA_INFORMATION:
                self.send_camera_information()
            elif message_id == mavlink.MAVLINK_MSG_ID_CAMERA_CAPTURE_STATUS:
                self.send_capture_status()
            elif message_id in (
                mavlink.MAVLINK_MSG_ID_VIDEO_STREAM_INFORMATION,
                mavlink.MAVLINK_MSG_ID_VIDEO_STREAM_STATUS,
            ):
                if not self.send_video_streams(
                    int(msg.param2), message_id == mavlink.MAVLINK_MSG_ID_VIDEO_STREAM_STATUS
                ):
                    self._ack(self.camera_mav, msg, mavlink.MAV_RESULT_UNSUPPORTED)
                    return
            else:
                self._ack(self.camera_mav, msg, mavlink.MAV_RESULT_UNSUPPORTED)
                return
        else:
            self._ack(self.camera_mav, msg, mavlink.MAV_RESULT_UNSUPPORTED)
            return
        self._ack(self.camera_mav, msg)

    def handle_gimbal_command(self, msg: Any) -> None:
        if msg.command == mavlink.MAV_CMD_REQUEST_MESSAGE and int(msg.param1) == mavlink.MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION:
            self.send_gimbal_information()
            self._ack(self.gimbal, msg)
        else:
            self._ack(self.gimbal, msg, mavlink.MAV_RESULT_UNSUPPORTED)

    def stop_autopilot_state(self) -> None:
        # ArduPilot turns this on at 50 Hz for every MAVLink gimbal. SIYI gimbals stabilise themselves and don't use it,
        # but every program on the vehicle's MAVLink router has to receive it, and that takes a lot of the companion's CPU
        now = time.monotonic()
        if now - self.autopilot_state_stopped < AUTOPILOT_STATE_STOP_SECONDS:
            return
        self.autopilot_state_stopped = now
        self.gimbal.command_long_send(
            self.system_id, mavlink.MAV_COMP_ID_AUTOPILOT1, mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            mavlink.MAVLINK_MSG_ID_AUTOPILOT_STATE_FOR_GIMBAL_DEVICE, -1, 0, 0, 0, 0, 0,
        )

    def handle(self, msg: Any) -> None:
        kind = msg.get_type()
        key = f"{msg.get_srcSystem()}.{msg.get_srcComponent()} {kind}"
        self.received[key] = self.received.get(key, 0) + 1
        if kind == "ATTITUDE" and msg.get_srcSystem() == self.system_id and msg.get_srcComponent() == 1:
            self.vehicle_yaw = msg.yaw
        elif kind == "GIMBAL_DEVICE_SET_ATTITUDE" and msg.target_component == GIMBAL_COMPONENT:
            self.handle_set_attitude(msg)
        elif kind == "AUTOPILOT_STATE_FOR_GIMBAL_DEVICE" and msg.get_srcSystem() == self.system_id:
            self.stop_autopilot_state()
        elif kind in ("COMMAND_LONG", "COMMAND_INT") and msg.target_system in (0, self.system_id):
            if msg.target_component in (self.camera_component, GIMBAL_COMPONENT):
                print(f"{key} {msg.command} to {msg.target_component}: {msg.param1:g} {msg.param2:g} {msg.param3:g}", flush=True)
            if msg.target_component == self.camera_component:
                self.handle_camera_command(msg)
            elif msg.target_component == GIMBAL_COMPONENT:
                self.handle_gimbal_command(msg)

    def _receive_loop(self) -> None:
        while True:
            try:
                msg = self.connection.recv_match(blocking=True, timeout=1)
                if msg is not None and msg.get_type() != "BAD_DATA":
                    self.handle(msg)
            except Exception as error:  # pylint: disable=broad-except
                print(f"MAVLink receive error: {error}", flush=True)
                time.sleep(0.5)

    def _send_loop(self) -> None:
        tick = 0
        while True:
            try:
                # Until the router has sent something, pymavlink's udpin has no peer and drops these
                if tick % 10 == 0:
                    self.gimbal.heartbeat_send(mavlink.MAV_TYPE_GIMBAL, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                    self.camera_mav.heartbeat_send(mavlink.MAV_TYPE_CAMERA, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self.send_attitude_status()
            except OSError as error:
                print(f"MAVLink send error: {error}", flush=True)
            tick += 1
            time.sleep(0.1)

    def start(self) -> None:
        threading.Thread(target=self._receive_loop, daemon=True).start()
        threading.Thread(target=self._send_loop, daemon=True).start()

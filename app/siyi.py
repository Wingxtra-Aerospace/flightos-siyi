"""SIYI gimbal camera SDK over UDP (port 37260)."""

import socket
import struct
import threading
import time
from dataclasses import dataclass
from typing import Callable, Dict, Optional, Tuple

DEFAULT_ADDRESS = ("192.168.144.25", 37260)

CMD_FIRMWARE = 0x01
CMD_HARDWARE_ID = 0x02
CMD_MANUAL_ZOOM = 0x05
CMD_ROTATE = 0x07
CMD_CENTER = 0x08
CMD_CONFIG = 0x0A
CMD_PHOTO_RECORD = 0x0C
CMD_ATTITUDE = 0x0D
CMD_SET_ANGLES = 0x0E
CMD_ABSOLUTE_ZOOM = 0x0F
CMD_GET_IMAGE_MODE = 0x10
CMD_SET_IMAGE_MODE = 0x11
CMD_MAX_ZOOM = 0x16
CMD_CURRENT_ZOOM = 0x18
CMD_GET_ENCODER = 0x20
CMD_SET_ENCODER = 0x21

PHOTO = 0
RECORD_TOGGLE = 2

H264 = 1
H265 = 2
# The streams relayed to ground stations (video1 and video2); the record stream (0) isn't served
SERVED_STREAMS = (1, 2)
MAIN_STREAM = 1
# Width, height and kbit/s the main stream (video1, the one that follows the zoom) can be held at
MAIN_STREAM_PRESETS: Dict[str, Tuple[int, int, int]] = {
    "1080p": (1920, 1080, 2048),
    "720p": (1280, 720, 2048),
    "720p-low": (1280, 720, 1024),
}
# Changing the encoder restarts it, so give the camera this long before asking again
ENCODER_RETRY_SECONDS = 15.0
# Polling runs at 10 Hz and repeats every 5 s; each tick asks for the attitude unless a slower reading is due
POLL_CYCLE_TICKS = 50
ENCODER_SLOTS = dict(zip((3, 7), SERVED_STREAMS))

# SIYI's video display modes: what the main and sub (picture-in-picture) streams show
IMAGE_MODES: Dict[int, str] = {
    0: "Split: zoom & thermal / thermal",
    1: "Split: wide & thermal / thermal",
    2: "Split: zoom & wide / thermal",
    3: "Zoom / thermal",
    4: "Zoom / wide",
    5: "Wide / thermal",
    6: "Wide / zoom",
    7: "Thermal / zoom",
    8: "Thermal / wide",
}


def crc16(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else crc << 1
            crc &= 0xFFFF
    return crc


def encode(cmd: int, payload: bytes, seq: int) -> bytes:
    body = b"\x55\x66\x01" + struct.pack("<HH", len(payload), seq) + bytes([cmd]) + payload
    return body + struct.pack("<H", crc16(body))


def decode(data: bytes) -> Optional[Tuple[int, bytes]]:
    if len(data) < 10 or data[:2] != b"\x55\x66":
        return None
    length = struct.unpack("<H", data[3:5])[0]
    if len(data) < 10 + length:
        return None
    if crc16(data[: 8 + length]) != struct.unpack("<H", data[8 + length : 10 + length])[0]:
        return None
    return data[7], data[8 : 8 + length]


@dataclass
class Attitude:
    yaw: float = 0.0
    pitch: float = 0.0
    roll: float = 0.0
    received: float = 0.0


class SiyiCamera:
    """Sends SIYI commands and keeps the latest gimbal state, polled in a background thread."""

    def __init__(self, address: Tuple[str, int] = DEFAULT_ADDRESS) -> None:
        self.address = address
        self.attitude = Attitude()
        self.zoom = 1.0
        self.max_zoom = 1.0
        self.image_mode: Optional[int] = None
        self.hardware_id = ""
        self.firmware = ""
        # Latest encoder settings per stream: (encoding, width, height, kbit/s)
        self.encoders: Dict[int, Tuple[int, int, int, int]] = {}
        # (width, height, kbit/s) to hold the main stream at; None leaves what the camera has
        self.main_stream: Optional[Tuple[int, int, int]] = None
        self._encoder_asked: Dict[int, Tuple[Tuple[int, int, int], float]] = {}
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.settimeout(0.2)
        self._seq = 0
        self._lock = threading.Lock()
        self._replies: Dict[int, bytes] = {}
        self._reply_event = threading.Condition()
        self._rotation_until = 0.0
        self._rotating = False
        self.on_attitude: Optional[Callable[[Attitude], None]] = None

    @property
    def connected(self) -> bool:
        return time.monotonic() - self.attitude.received < 2.0

    def send(self, cmd: int, payload: bytes = b"") -> None:
        with self._lock:
            self._seq = (self._seq + 1) & 0xFFFF
            self._sock.sendto(encode(cmd, payload, self._seq), self.address)

    def request(self, cmd: int, payload: bytes = b"", timeout: float = 1.0) -> Optional[bytes]:
        with self._reply_event:
            self._replies.pop(cmd, None)
        self.send(cmd, payload)
        deadline = time.monotonic() + timeout
        with self._reply_event:
            while cmd not in self._replies:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._reply_event.wait(remaining)
            return self._replies.pop(cmd)

    def rotate(self, yaw_speed: int, pitch_speed: int, hold: float = 0.6) -> None:
        """Turn at a speed (-100..100) until stopped or `hold` seconds pass without a refresh."""
        yaw_speed = max(-100, min(100, int(yaw_speed)))
        pitch_speed = max(-100, min(100, int(pitch_speed)))
        self._rotating = bool(yaw_speed or pitch_speed)
        self._rotation_until = time.monotonic() + hold
        self.send(CMD_ROTATE, struct.pack("<bb", yaw_speed, pitch_speed))

    def set_angles(self, yaw_deg: float, pitch_deg: float) -> None:
        self._rotating = False
        yaw = max(-1800, min(1800, round(yaw_deg * 10)))
        pitch = max(-900, min(250, round(pitch_deg * 10)))
        self.send(CMD_SET_ANGLES, struct.pack("<hh", yaw, pitch))

    def center(self) -> None:
        self._rotating = False
        self.send(CMD_CENTER, b"\x01")

    def manual_zoom(self, direction: int) -> None:
        self.send(CMD_MANUAL_ZOOM, struct.pack("<b", max(-1, min(1, int(direction)))))

    def absolute_zoom(self, level: float) -> None:
        level = max(1.0, min(self.max_zoom, level))
        whole = int(level)
        self.send(CMD_ABSOLUTE_ZOOM, bytes([whole, int(round((level - whole) * 10)) % 10]))

    def photo(self) -> None:
        self.send(CMD_PHOTO_RECORD, bytes([PHOTO]))

    def toggle_record(self) -> None:
        self.send(CMD_PHOTO_RECORD, bytes([RECORD_TOGGLE]))

    def set_image_mode(self, mode: int) -> None:
        self.send(CMD_SET_IMAGE_MODE, bytes([mode]))
        self.image_mode = mode

    def _correct_encoder(self, stream: int) -> None:
        encoding, width, height, bitrate = self.encoders[stream]
        wanted = (width, height, bitrate)
        if stream == MAIN_STREAM and self.main_stream:
            wanted = self.main_stream
        # The camera forgets these on a power cycle, and comes back in H.265, which browsers and the relay can't play
        wrong_format = (encoding, width, height) != (H264, *wanted[:2])
        asked, asked_at = self._encoder_asked.get(stream, (None, 0.0))
        if asked == wanted:
            # A camera that keeps its own bitrate is left alone, asking again would restart its encoder for nothing
            if not wrong_format or time.monotonic() - asked_at < ENCODER_RETRY_SECONDS:
                return
        elif not wrong_format and bitrate == wanted[2]:
            return
        self._encoder_asked[stream] = (wanted, time.monotonic())
        self.send(CMD_SET_ENCODER, struct.pack("<BBHHHB", stream, H264, *wanted, 0))

    def _handle(self, cmd: int, payload: bytes) -> None:
        if cmd == CMD_ATTITUDE and len(payload) >= 6:
            yaw, pitch, roll = struct.unpack("<hhh", payload[:6])
            self.attitude = Attitude(yaw / 10, pitch / 10, roll / 10, time.monotonic())
            if self.on_attitude:
                self.on_attitude(self.attitude)
        elif cmd == CMD_CURRENT_ZOOM and len(payload) >= 2:
            self.zoom = payload[0] + payload[1] / 10
        elif cmd == CMD_MANUAL_ZOOM and len(payload) >= 2:
            self.zoom = struct.unpack("<H", payload[:2])[0] / 10
        elif cmd == CMD_MAX_ZOOM and len(payload) >= 2:
            self.max_zoom = max(1.0, payload[0] + payload[1] / 10)
        elif cmd in (CMD_GET_IMAGE_MODE, CMD_SET_IMAGE_MODE) and payload:
            self.image_mode = payload[0]
        elif cmd == CMD_GET_ENCODER and len(payload) >= 8:
            stream, encoding, width, height, bitrate = struct.unpack("<BBHHH", payload[:8])
            self.encoders[stream] = (encoding, width, height, bitrate)
            if stream in SERVED_STREAMS:
                self._correct_encoder(stream)
        elif cmd == CMD_HARDWARE_ID:
            self.hardware_id = payload.rstrip(b"\x00").decode(errors="replace")
        with self._reply_event:
            self._replies[cmd] = payload
            self._reply_event.notify_all()

    def _receive_loop(self) -> None:
        while True:
            try:
                data, _ = self._sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                time.sleep(1)
                continue
            frame = decode(data)
            if frame:
                self._handle(*frame)

    def poll_request(self, tick: int) -> Tuple[int, bytes]:
        # The camera drops a request that arrives within about 0.1 s of another, so each tick asks for one thing
        slot = tick % POLL_CYCLE_TICKS
        if slot % 10 == 5:
            return CMD_CURRENT_ZOOM, b""
        if slot % 10 == 8:
            return CMD_GET_IMAGE_MODE, b""
        if slot == 1:
            return CMD_MAX_ZOOM, b""
        if slot in ENCODER_SLOTS:
            return CMD_GET_ENCODER, bytes([ENCODER_SLOTS[slot]])
        if slot == 11 and not self.hardware_id:
            return CMD_HARDWARE_ID, b""
        return CMD_ATTITUDE, b""

    def _poll_loop(self) -> None:
        tick = 0
        while True:
            try:
                if self._rotating and time.monotonic() > self._rotation_until:
                    # Whoever was turning the gimbal stopped refreshing (closed page, lost link): stop it
                    self.rotate(0, 0)
                else:
                    self.send(*self.poll_request(tick))
            except OSError:
                pass
            tick += 1
            time.sleep(0.1)

    def start(self) -> None:
        threading.Thread(target=self._receive_loop, daemon=True).start()
        threading.Thread(target=self._poll_loop, daemon=True).start()

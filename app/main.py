import ipaddress
import json
import os
import socket
import threading
import time
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List

from mavlink_bridge import MavlinkBridge
from rtsp_relay import RtspRelay
from siyi import H264, IMAGE_MODES, MAIN_STREAM_PRESETS, SERVED_STREAMS, SiyiCamera

DATA_DIR = Path(os.environ.get("SIYI_DATA_DIR", "/data"))
WEB_PORT = int(os.environ.get("SIYI_WEB_PORT", "8074"))
VERSION = os.environ.get("SIYI_EXTENSION_VERSION", "dev")
SETTINGS_FILE = DATA_DIR / "settings.json"
STATIC_DIR = Path(__file__).resolve().parent / "static"
ENDPOINTS_URL = "http://127.0.0.1/ardupilot-manager/v1.0/endpoints/"
ENDPOINT_NAME = "SIYI Gimbal"
STREAMS_URL = "http://127.0.0.1:6020/streams"
DELETE_STREAM_URL = "http://127.0.0.1:6020/delete_stream"

DEFAULT_SETTINGS: Dict[str, Any] = {
    "camera_ip": "192.168.144.25",
    "mavlink_port": 14571,
    "system_id": 1,
    "camera_component_id": 100,
    "rtsp_relay_port": 8555,
    # Address ground stations reach this vehicle on; empty picks the Tailscale address, else the default route's
    "video_host": "",
    # One of MAIN_STREAM_PRESETS, for video1, the stream that follows the zoom
    "main_stream": "720p",
    # Feed the streams to FlightOS's recorder, which saves them while armed. They then run all the time, watched or not
    "record_video": False,
}

TAILSCALE = ipaddress.ip_network("100.64.0.0/10")


def source_address(destination: str) -> str:
    """The local address the kernel would send from to reach `destination` (no packet is sent)."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.connect((destination, 9))
            return str(probe.getsockname()[0])
    except OSError:
        return ""


def ground_station_address() -> str:
    # The Tailscale address works from the home network and from anywhere else, so it wins when there is one
    tailscale = source_address("100.100.100.100")
    if tailscale and ipaddress.ip_address(tailscale) in TAILSCALE:
        return tailscale
    return source_address("192.0.2.1")


def camera_stream_url(camera_ip: str, stream: int) -> str:
    return f"rtsp://{camera_ip}:8554/video{stream}"


def missing_streams(existing: List[Dict[str, Any]], camera_ip: str) -> List[int]:
    endpoints = {
        endpoint
        for stream in existing
        for endpoint in stream["video_and_stream"]["stream_information"]["endpoints"]
    }
    return [stream for stream in SERVED_STREAMS if camera_stream_url(camera_ip, stream) not in endpoints]


def stream_name(stream: int) -> str:
    return f"SIYI NV10 video{stream}"


def outdated_streams(existing: List[Dict[str, Any]], record_video: bool) -> List[str]:
    """Names of the streams this extension added whose recording choice no longer matches the settings."""
    ours = {stream_name(stream) for stream in SERVED_STREAMS}
    return [
        stream["video_and_stream"]["name"]
        for stream in existing
        if stream["video_and_stream"]["name"] in ours
        and (stream["video_and_stream"]["stream_information"].get("extended_configuration") or {}).get("disable_zenoh", False)
        == record_video
    ]


def redirect_stream(camera_ip: str, stream: int, width: int, height: int, record_video: bool = False) -> Dict[str, Any]:
    return {
        "name": stream_name(stream),
        "source": "Redirect",
        "stream_information": {
            "endpoints": [camera_stream_url(camera_ip, stream)],
            "configuration": {
                "type": "video",
                "encode": "H264",
                "height": height,
                "width": width,
                "frame_interval": {"numerator": 1, "denominator": 0},
            },
            # Without disable_mavlink each stream would take one of the camera component IDs this extension uses.
            # Zenoh feeds the recorder, and the video manager never lets a stream with it go idle
            "extended_configuration": {
                "thermal": False,
                "disable_mavlink": True,
                "disable_zenoh": not record_video,
                "disable_thumbnails": False,
                "disable_lazy": False,
                "disable_recording": False,
            },
        },
    }


def load_settings() -> Dict[str, Any]:
    settings = dict(DEFAULT_SETTINGS)
    try:
        settings.update(json.loads(SETTINGS_FILE.read_text()))
    except (OSError, ValueError):
        pass
    return settings


def register_mavlink_endpoint(port: int) -> str:
    try:
        with urllib.request.urlopen(ENDPOINTS_URL, timeout=10) as response:
            endpoints = json.load(response)
        existing = next((endpoint for endpoint in endpoints if endpoint["name"] == ENDPOINT_NAME), None)
        wanted = {
            "name": ENDPOINT_NAME,
            "owner": "wingxtra.siyi",
            "connection_type": "udpout",
            "place": "127.0.0.1",
            "argument": port,
            "persistent": True,
            "protected": False,
            "enabled": True,
            "overwrite_settings": False,
        }
        if existing is not None:
            if all(existing.get(key) == wanted[key] for key in ("connection_type", "place", "argument", "enabled")):
                return "ok"
            method = "PUT"
        else:
            method = "POST"
        request = urllib.request.Request(
            ENDPOINTS_URL,
            data=json.dumps([wanted]).encode(),
            headers={"Content-Type": "application/json"},
            method=method,
        )
        with urllib.request.urlopen(request, timeout=10):
            return "ok"
    except Exception as error:  # pylint: disable=broad-except
        return f"failed: {error}"


class App:
    def __init__(self) -> None:
        self.settings = load_settings()
        self.camera = SiyiCamera((self.settings["camera_ip"], 37260))
        self.camera.main_stream = MAIN_STREAM_PRESETS.get(self.settings["main_stream"])
        self.bridge = MavlinkBridge(
            self.camera,
            f"udpin:127.0.0.1:{self.settings['mavlink_port']}",
            int(self.settings["system_id"]),
            camera_component=int(self.settings["camera_component_id"]),
            video_base=self.video_base,
        )
        self.relay = RtspRelay(lambda: (self.settings["camera_ip"], 8554), int(self.settings["rtsp_relay_port"]))
        self.endpoint = "not registered"

    def keep_video_streams(self) -> None:
        # The video manager deletes a stream that fails to start, as video1 does when the camera powers up in H.265
        while True:
            time.sleep(30)
            camera_ip = self.settings["camera_ip"]
            try:
                record_video = bool(self.settings["record_video"])
                with urllib.request.urlopen(STREAMS_URL, timeout=10) as response:
                    existing = json.load(response)
                # Only while the camera can be read, so a removed stream is added back right away
                if self.camera.connected:
                    for name in outdated_streams(existing, record_video):
                        query = urllib.parse.urlencode({"name": name})
                        request = urllib.request.Request(f"{DELETE_STREAM_URL}?{query}", method="DELETE")
                        with urllib.request.urlopen(request, timeout=30) as response:
                            existing = json.load(response)
                        print(f"Removed {name} from the video manager to change its recording", flush=True)
                for stream in missing_streams(existing, camera_ip):
                    encoding, width, height, _ = self.camera.encoders.get(stream, (0, 0, 0, 0))
                    if not self.camera.connected or encoding != H264:
                        continue
                    request = urllib.request.Request(
                        STREAMS_URL,
                        data=json.dumps(redirect_stream(camera_ip, stream, width, height, record_video)).encode(),
                        headers={"Content-Type": "application/json"},
                        method="POST",
                    )
                    with urllib.request.urlopen(request, timeout=30):
                        print(f"Re-added video{stream} to the video manager", flush=True)
            except Exception as error:  # pylint: disable=broad-except
                print(f"Video stream check failed: {error}", flush=True)

    def watch_relay(self) -> None:
        # GStreamer can block its main loop for good when the camera vanishes mid-stream (powered off), and then no
        # player gets video until a restart. Exiting lets Docker's restart policy bring the extension back
        failures = 0
        while True:
            time.sleep(30)
            failures = 0 if self.relay.responding() else failures + 1
            if failures >= 2:
                print("RTSP server stopped answering, restarting the extension", flush=True)
                os._exit(1)

    def video_base(self) -> str:
        host = self.settings["video_host"] or ground_station_address()
        return f"rtsp://{host}:{self.settings['rtsp_relay_port']}" if host else ""

    def status(self) -> Dict[str, Any]:
        attitude = self.camera.attitude
        return {
            "version": VERSION,
            "connected": self.camera.connected,
            "camera_ip": self.settings["camera_ip"],
            "hardware_id": self.camera.hardware_id,
            "yaw": attitude.yaw,
            "pitch": attitude.pitch,
            "roll": attitude.roll,
            "zoom": self.camera.zoom,
            "max_zoom": self.camera.max_zoom,
            "image_mode": self.camera.image_mode,
            "image_modes": IMAGE_MODES,
            "recording": self.bridge.recording,
            "main_stream": self.settings["main_stream"],
            "main_stream_presets": MAIN_STREAM_PRESETS,
            "record_video": self.settings["record_video"],
            "encoders": self.camera.encoders,
            "mavlink_endpoint": self.endpoint,
            "camera_component_id": self.bridge.camera_component,
            "video": [f"{self.video_base()}/video1", f"{self.video_base()}/video2"],
            "autopilot_controlling": self.bridge.last_autopilot_command > 0,
            "mavlink_received": dict(sorted(self.bridge.received.items())),
        }

    def command(self, action: str, body: Dict[str, Any]) -> None:
        camera = self.camera
        if action == "rotate":
            camera.rotate(int(body.get("yaw", 0)), int(body.get("pitch", 0)))
        elif action == "angles":
            camera.set_angles(float(body["yaw"]), float(body["pitch"]))
        elif action == "center":
            camera.center()
        elif action == "look_down":
            camera.set_angles(0, -90)
        elif action == "zoom":
            camera.manual_zoom(int(body.get("direction", 0)))
        elif action == "zoom_level":
            camera.absolute_zoom(float(body["level"]))
        elif action == "image_mode":
            camera.set_image_mode(int(body["mode"]))
        elif action == "photo":
            camera.photo()
        elif action == "record":
            camera.toggle_record()
            self.bridge.recording = not self.bridge.recording
        else:
            raise ValueError(f"unknown action {action}")

    def save_settings(self, body: Dict[str, Any]) -> None:
        settings = dict(self.settings)
        if "camera_ip" in body:
            settings["camera_ip"] = str(body["camera_ip"]).strip()
        if "main_stream" in body:
            if body["main_stream"] not in MAIN_STREAM_PRESETS:
                raise ValueError(f"unknown main stream preset {body['main_stream']}")
            settings["main_stream"] = body["main_stream"]
        if "record_video" in body:
            settings["record_video"] = bool(body["record_video"])
        DATA_DIR.mkdir(parents=True, exist_ok=True)
        SETTINGS_FILE.write_text(json.dumps(settings, indent=2))
        self.settings = settings
        self.camera.address = (settings["camera_ip"], 37260)
        self.camera.main_stream = MAIN_STREAM_PRESETS.get(settings["main_stream"])

    def start(self) -> None:
        self.camera.start()
        self.relay.start()
        self.bridge.start()
        self.endpoint = register_mavlink_endpoint(int(self.settings["mavlink_port"]))
        threading.Thread(target=self.keep_video_streams, daemon=True).start()
        threading.Thread(target=self.watch_relay, daemon=True).start()


APP: App


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args: Any) -> None:
        pass

    def _send(self, code: int, body: bytes, content_type: str = "application/json") -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, data: Any, code: int = 200) -> None:
        self._send(code, json.dumps(data).encode())

    def do_GET(self) -> None:  # pylint: disable=invalid-name
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            self._send(200, (STATIC_DIR / "index.html").read_bytes(), "text/html; charset=utf-8")
        elif path == "/health":
            self._json({"ok": True})
        elif path == "/status":
            self._json(APP.status())
        elif path == "/register_service":
            self._json(
                {
                    "name": "SIYI Gimbal",
                    "description": "Control a SIYI gimbal camera from FlightOS, ArduPilot and Cockpit",
                    "icon": "mdi-camera-control",
                    "company": "Wingxtra Aerospace",
                    "version": VERSION,
                    "webpage": "https://github.com/Wingxtra-Aerospace/flightos-siyi",
                    "api": "",
                }
            )
        else:
            self._json({"error": "not found"}, 404)

    def do_POST(self) -> None:  # pylint: disable=invalid-name
        path = self.path.split("?")[0]
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length) or b"{}")
            if path.startswith("/api/"):
                APP.command(path[len("/api/") :], body)
            elif path == "/settings":
                APP.save_settings(body)
            else:
                self._json({"error": "not found"}, 404)
                return
            self._json({"ok": True})
        except (KeyError, ValueError, TypeError) as error:
            self._json({"error": str(error)}, 400)


def main() -> None:
    global APP  # pylint: disable=global-statement
    APP = App()
    APP.start()
    print(f"SIYI gimbal extension {VERSION} on port {WEB_PORT}, camera {APP.settings['camera_ip']}", flush=True)
    ThreadingHTTPServer(("0.0.0.0", WEB_PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()

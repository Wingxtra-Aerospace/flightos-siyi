"""Serves the camera's RTSP streams again from the companion computer, so ground stations off the camera's network
can play them.

GStreamer's RTSP server offers both transports like any IP camera: players get RTP over UDP, where a lost packet only
costs a frame, and fall back to TCP when UDP is blocked. The H.264 is repacketised, not re-encoded. The camera is read
over TCP because the Ethernet link to it doesn't lose packets.
"""

import threading
from typing import Any, Callable, Tuple

PATHS = ("video1", "video2")


def pipeline(camera: Tuple[str, int], path: str) -> str:
    host, port = camera
    return (
        f"rtspsrc location=rtsp://{host}:{port}/{path} protocols=tcp latency=0 ! rtph264depay ! "
        "h264parse config-interval=-1 ! rtph264pay name=pay0 pt=96 config-interval=1"
    )


class RtspRelay:
    def __init__(self, camera_address: Callable[[], Tuple[str, int]], port: int) -> None:
        self.camera_address = camera_address
        self.port = port

    def _serve(self) -> None:
        # pylint: disable=import-outside-toplevel
        import gi

        gi.require_version("Gst", "1.0")
        gi.require_version("GstRtspServer", "1.0")
        from gi.repository import GLib, Gst, GstRtspServer

        Gst.init(None)
        relay = self

        class Factory(GstRtspServer.RTSPMediaFactory):  # type: ignore[misc]
            def __init__(self, path: str) -> None:
                super().__init__()
                self.path = path
                self.set_shared(True)

            def do_create_element(self, _url: Any) -> Any:
                # Built per media so a changed camera address applies to the next player without a restart
                return Gst.parse_bin_from_description(pipeline(relay.camera_address(), self.path), False)

        server = GstRtspServer.RTSPServer()
        server.set_service(str(self.port))
        mounts = server.get_mount_points()
        for path in PATHS:
            mounts.add_factory(f"/{path}", Factory(path))
        server.attach(None)
        GLib.MainLoop().run()

    def start(self) -> None:
        threading.Thread(target=self._serve, daemon=True).start()

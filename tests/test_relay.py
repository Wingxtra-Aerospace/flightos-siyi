import socket
import sys
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "app"))

from unittest import mock  # noqa: E402

import main  # noqa: E402
import rtsp_relay  # noqa: E402

class Relay(unittest.TestCase):
    def test_pipeline_repacketises_the_camera_stream(self) -> None:
        self.assertEqual(
            rtsp_relay.pipeline(("192.168.144.25", 8554), "video2"),
            "rtspsrc location=rtsp://192.168.144.25:8554/video2 protocols=tcp latency=0 timeout=5000000 "
            "tcp-timeout=5000000 teardown-timeout=1000000000 ! rtph264depay ! h264parse config-interval=-1 ! rtph264pay name=pay0 pt=96 config-interval=1",
        )


class Responding(unittest.TestCase):
    def test_answering_server_is_responding_and_silent_one_is_not(self) -> None:
        server = socket.socket()
        server.bind(("127.0.0.1", 0))
        server.listen()
        relay = rtsp_relay.RtspRelay(lambda: ("127.0.0.1", 8554), server.getsockname()[1])

        def answer() -> None:
            connection, _ = server.accept()
            connection.recv(256)
            connection.sendall(b"RTSP/1.0 200 OK\r\nCSeq: 1\r\n\r\n")
            connection.close()

        thread = threading.Thread(target=answer)
        thread.start()
        self.assertTrue(relay.responding())
        thread.join()
        # Accepted by the kernel's backlog but never read, like the hung server
        self.assertFalse(relay.responding(timeout=0.3))
        server.close()


class VideoStreams(unittest.TestCase):
    def test_only_streams_without_their_camera_endpoint_are_missing(self) -> None:
        existing = [main.redirect_stream("192.168.144.25", 2, 1280, 720)]
        existing = [{"video_and_stream": {"stream_information": stream["stream_information"]}} for stream in existing]
        self.assertEqual(main.missing_streams(existing, "192.168.144.25"), [1])
        self.assertEqual(main.missing_streams(existing, "192.168.144.26"), [1, 2])

    def test_redirect_stream_points_at_the_camera(self) -> None:
        stream = main.redirect_stream("192.168.144.25", 1, 1920, 1080)
        self.assertEqual(stream["stream_information"]["endpoints"], ["rtsp://192.168.144.25:8554/video1"])
        self.assertTrue(stream["stream_information"]["extended_configuration"]["disable_mavlink"])

    def test_streams_only_run_unwatched_when_recording(self) -> None:
        listed = [
            {"video_and_stream": main.redirect_stream("192.168.144.25", 1, 1280, 720, record_video=True)},
            {"video_and_stream": main.redirect_stream("192.168.144.25", 2, 1280, 720, record_video=False)},
            # Someone else's camera, and a stream from before the video manager had this option
            {"video_and_stream": {"name": "Front camera", "stream_information": {"extended_configuration": {}}}},
            {"video_and_stream": {"name": "SIYI NV10 video2", "stream_information": {"extended_configuration": None}}},
        ]
        self.assertEqual(main.outdated_streams(listed[:3], record_video=False), ["SIYI NV10 video1"])
        self.assertEqual(main.outdated_streams(listed[:3], record_video=True), ["SIYI NV10 video2"])
        self.assertEqual(main.outdated_streams(listed[3:], record_video=False), ["SIYI NV10 video2"])
        self.assertEqual(main.outdated_streams(listed[3:], record_video=True), [])


class GroundStationAddress(unittest.TestCase):
    def test_tailscale_address_is_preferred(self) -> None:
        addresses = {"100.100.100.100": "100.68.229.37", "192.0.2.1": "192.168.1.166"}
        with mock.patch.object(main, "source_address", addresses.get):
            self.assertEqual(main.ground_station_address(), "100.68.229.37")

    def test_default_route_without_tailscale(self) -> None:
        # Without Tailscale the probe for its service address leaves through the default route too
        addresses = {"100.100.100.100": "192.168.1.166", "192.0.2.1": "192.168.1.166"}
        with mock.patch.object(main, "source_address", addresses.get):
            self.assertEqual(main.ground_station_address(), "192.168.1.166")


if __name__ == "__main__":
    unittest.main()

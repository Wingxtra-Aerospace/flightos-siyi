import sys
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
            "rtspsrc location=rtsp://192.168.144.25:8554/video2 protocols=tcp latency=0 ! rtph264depay ! "
            "h264parse config-interval=-1 ! rtph264pay name=pay0 pt=96 config-interval=1",
        )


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

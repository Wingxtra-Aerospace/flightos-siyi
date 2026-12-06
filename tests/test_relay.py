import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "app"))

from unittest import mock  # noqa: E402

import main  # noqa: E402
import rtsp_relay  # noqa: E402

UDP_SETUP = (
    b"SETUP rtsp://vehicle:8555/video1/trackID=0 RTSP/1.0\r\nCSeq: 3\r\n"
    b"Transport: RTP/AVP;unicast;client_port=5000-5001\r\n\r\n"
)
TCP_SETUP = (
    b"SETUP rtsp://vehicle:8555/video1/trackID=0 RTSP/1.0\r\nCSeq: 4\r\n"
    b"Transport: RTP/AVP/TCP;unicast;interleaved=0-1\r\n\r\n"
)


class Relay(unittest.TestCase):
    def test_udp_setup_is_refused_with_its_cseq(self) -> None:
        self.assertEqual(rtsp_relay.rejection(UDP_SETUP), b"RTSP/1.0 461 Unsupported Transport\r\nCSeq: 3\r\n\r\n")

    def test_tcp_setup_and_other_requests_pass(self) -> None:
        self.assertEqual(rtsp_relay.rejection(TCP_SETUP), b"")
        self.assertEqual(rtsp_relay.rejection(b"DESCRIBE rtsp://vehicle:8555/video1 RTSP/1.0\r\nCSeq: 2\r\n\r\n"), b"")

    def test_requests_are_split_with_their_bodies(self) -> None:
        body_request = b"SET_PARAMETER rtsp://v/ RTSP/1.0\r\nCSeq: 5\r\nContent-Length: 4\r\n\r\nab\r\n"
        request, rest = rtsp_relay.split_request(body_request + TCP_SETUP[:10])
        self.assertEqual(request, body_request)
        self.assertEqual(rest, TCP_SETUP[:10])
        self.assertEqual(rtsp_relay.split_request(TCP_SETUP[:-2]), (b"", TCP_SETUP[:-2]))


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

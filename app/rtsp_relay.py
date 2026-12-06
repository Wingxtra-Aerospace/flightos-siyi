"""Relays the camera's RTSP server to ground stations that can't reach the camera's network.

Only RTSP over TCP (interleaved) fits through a TCP relay: the camera would send UDP RTP to the relay, not the
ground station. SETUP requests for UDP get 461 Unsupported Transport, so players retry over TCP straight away.
"""

import re
import socket
import threading
from typing import Callable, Tuple

UNSUPPORTED_TRANSPORT = "RTSP/1.0 461 Unsupported Transport\r\nCSeq: {cseq}\r\n\r\n"


def split_request(buffer: bytes) -> Tuple[bytes, bytes]:
    """Returns one complete RTSP request (headers and body) from the front of the buffer, and the rest."""
    end = buffer.find(b"\r\n\r\n")
    if end < 0:
        return b"", buffer
    headers = buffer[: end + 4]
    match = re.search(rb"(?im)^content-length:\s*(\d+)", headers)
    total = len(headers) + (int(match.group(1)) if match else 0)
    if len(buffer) < total:
        return b"", buffer
    return buffer[:total], buffer[total:]


def rejection(request: bytes) -> bytes:
    """The reply for a SETUP that asks for UDP transport, or b"" if the request may pass."""
    if not request.upper().startswith(b"SETUP "):
        return b""
    transport = re.search(rb"(?im)^transport:\s*(.*)$", request)
    if transport and b"/TCP" in transport.group(1).upper():
        return b""
    cseq = re.search(rb"(?im)^cseq:\s*(\d+)", request)
    return UNSUPPORTED_TRANSPORT.format(cseq=cseq.group(1).decode() if cseq else "0").encode()


class RtspRelay:
    def __init__(self, camera_address: Callable[[], Tuple[str, int]], port: int) -> None:
        self.camera_address = camera_address
        self.port = port

    def _from_client(self, client: socket.socket, camera: socket.socket) -> None:
        buffer = b""
        try:
            while True:
                data = client.recv(65536)
                if not data:
                    break
                buffer += data
                while buffer:
                    if buffer[0] == 0x24:  # '$': interleaved RTCP from the player, passed through as is
                        if len(buffer) < 4:
                            break
                        size = 4 + int.from_bytes(buffer[2:4], "big")
                        if len(buffer) < size:
                            break
                        camera.sendall(buffer[:size])
                        buffer = buffer[size:]
                        continue
                    request, buffer = split_request(buffer)
                    if not request:
                        break
                    reply = rejection(request)
                    if reply:
                        client.sendall(reply)
                    else:
                        camera.sendall(request)
        except OSError:
            pass
        finally:
            client.close()
            camera.close()

    @staticmethod
    def _from_camera(camera: socket.socket, client: socket.socket) -> None:
        try:
            while True:
                data = camera.recv(65536)
                if not data:
                    break
                client.sendall(data)
        except OSError:
            pass
        finally:
            client.close()
            camera.close()

    def _serve(self) -> None:
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("0.0.0.0", self.port))
        server.listen()
        while True:
            client, _ = server.accept()
            try:
                camera = socket.create_connection(self.camera_address(), timeout=5)
                camera.settimeout(None)
            except OSError:
                client.close()
                continue
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            threading.Thread(target=self._from_client, args=(client, camera), daemon=True).start()
            threading.Thread(target=self._from_camera, args=(camera, client), daemon=True).start()

    def start(self) -> None:
        threading.Thread(target=self._serve, daemon=True).start()

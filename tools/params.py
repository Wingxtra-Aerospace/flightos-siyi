"""Read or set ArduPilot parameters through FlightOS's MAVLink router: params.py NAME[=VALUE] ..."""

import os
import sys
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402

connection = mavutil.mavlink_connection("tcp:127.0.0.1:5777", source_system=254, source_component=191)
connection.wait_heartbeat(timeout=10)
target = (connection.target_system, 1)


def read(name: str) -> object:
    for _ in range(3):
        connection.mav.param_request_read_send(*target, name.encode(), -1)
        deadline = time.time() + 2
        while time.time() < deadline:
            msg = connection.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg and msg.param_id == name:
                return msg.param_value
    return None


for argument in sys.argv[1:]:
    name, _, value = argument.partition("=")
    if value:
        connection.mav.param_set_send(*target, name.encode(), float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        time.sleep(0.3)
    print(f"{name} = {read(name)}")

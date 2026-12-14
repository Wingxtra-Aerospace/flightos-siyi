# SIYI Gimbal for FlightOS

Controls a SIYI gimbal camera (tested with the NV10) connected to the companion computer over Ethernet.

- **Control page** on port 8074: hold-to-move pan/tilt pad, center, look down, zoom, main/picture-in-picture view
  (zoom, wide, thermal), photo and record. Add it to Cockpit with an iFrame widget pointing at
  `http://<vehicle>:8074`.
- **ArduPilot gimbal**: the extension is a MAVLink gimbal device (component 154), so with `MNT1_TYPE=6` ArduPilot
  drives it from RC, regions of interest, missions and ground station gimbal commands.
- **MAVLink camera** (component 100, `camera_component_id` in `/data/settings.json`): `MAV_CMD_SET_CAMERA_ZOOM`, `MAV_CMD_SET_CAMERA_SOURCE` (1 = visible,
  2 = thermal), `MAV_CMD_IMAGE_START_CAPTURE` and `MAV_CMD_VIDEO_START/STOP_CAPTURE` sent to component 100, and through ArduPilot with `CAM1_TYPE=6`.

- **Video for ground stations** on port 8555: the camera's RTSP streams served again from the companion computer
  (`rtsp://<vehicle>:8555/video1` and `video2`, over UDP or TCP) and announced over MAVLink, so QGroundControl finds them by
  itself. The announced address is the vehicle's Tailscale address when it has one (it works at home and
  remotely), otherwise its default route's; set `video_host` in `/data/settings.json` to override it.

- **Zoom stream quality** (`main_stream`, in the control page's settings): the camera forgets `video1`'s format on
  every power cycle, so the extension holds it at 720p (the default), 720p at half the bitrate for weak links, or
  1080p. The camera does the encoding, so this costs the companion computer nothing. Some firmware keeps its own
  bitrate; the control page shows what the camera is really sending.
- **Recording on the vehicle** (`record_video`, off by default): feeds both streams to FlightOS's recorder, which
  saves them while armed. The video manager then runs both streams all the time, even when nobody is watching.

## Setup

1. Give the companion computer an address on the camera's network. SIYI cameras ship on `192.168.144.25`; in
   FlightOS add e.g. `192.168.144.20` to the Ethernet interface (Network → eth0 → add static IP).
2. Switch the camera's streams to H.264 if they are H.265 (browsers can't play H.265 over WebRTC), and add
   `rtsp://192.168.144.25:8554/video1` (and `video2`) in Video Streams as Redirect streams. Disable MAVLink on those
   streams so they don't take camera component IDs.
3. Install this extension. It adds a "SIYI Gimbal" MAVLink endpoint (UDP 14571) to the autopilot router.
4. In ArduPilot set `MNT1_TYPE=6` and reboot. Optionally `CAM1_TYPE=6` and `MNT1_RC_RATE` for RC rate control.
5. ArduPilot only looks for its camera at component 100 and keeps the first type it hears there. With DroneEngage
   installed, untick "Announce as the autopilot's camera" in its settings (DroneEngage 0.1.3 or later), then reboot
   the flight controller.

The camera address can be changed in the control page's settings.

With `MNT1_TYPE=6` ArduPilot sends every MAVLink gimbal `AUTOPILOT_STATE_FOR_GIMBAL_DEVICE` at 50 Hz. SIYI gimbals don't
need it and each program on the vehicle's MAVLink router pays for receiving it, so the extension turns it off.

Commands that turn the gimbal at a speed stop by themselves if they aren't refreshed within 0.6 s, so a closed page
or lost link can't leave it spinning.

## Development

```
pip install pymavlink==2.4.50
python -m unittest discover -s tests
```

`tools/params.py` reads and sets ArduPilot parameters through FlightOS's router, e.g.
`python3 params.py MNT1_TYPE=6 CAM1_TYPE`.

# GWM

| Platform | Car | Steering | Cruise |
|---|---|---|---|
| `GWM_HAVAL_H6` | Haval H6 MK3, 2019-24 | torque | the car's ACC, or openpilot longitudinal |
| `GWM_HAVAL_H6_MK4` | Haval H6 MK4, 2026 | angle | openpilot's own (`pcmCruise=False`) |

The MK4 has been driven only as a PHEV19. Both are community ports: openpilot longitudinal needs the alpha longitudinal toggle.

## MK4 messages

| Message | Direction | Use |
|---|---|---|
| `STEER_CMD` 0x12B | camera to EPS | angle, enable and authority bytes patched into the camera's frame |
| `ACC_CMD` 0x143 | camera to powertrain | gas and brake patched into the camera's frame |
| `ACC` 0x2AB | camera to cluster | openpilot's set speed while ACC is engaged |
| `LATERAL_STATE` 0x23D | camera to cluster | lane keeping icon, hands-off warning |
| `RX_STEER_RELATED` 0x147 | EPS to camera | driver torque, so that the camera keeps its lane keeping on |
| `WHEEL_ACC_BUTTONS` 0x254 | wheel to camera | set speed clicks, so that the camera's set speed follows openpilot's |
| `GEAR_STALK` 0xC7 | read only | engage and disengage |

The camera's frames end in a freshness value and a 48-bit MAC that openpilot can not compute. Each frame is sent on exactly
once, with those bytes as they came and the counter one step on: a counter that repeats or jumps makes the EPS drop the request.

## Engaging the MK4

- The DOWN detent of the gear stalk, in D, moving and with the brake up: steering and ACC.
- The brake or any UP ends both, in openpilot and in the panda. Nothing comes back on its own.
- With `FLEX_ENGAGE`, a gentle DOWN released before the detent is steering only, and openpilot decides what a detent turns on.

`mk4_stalk.py` has the gestures, and `docs/mk4_lat_latch.md` how the wheel goes to the driver and back.

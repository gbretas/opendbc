# MK4 lateral hand-off latch

Code: `mk4_lat_latch.py`, called by `carcontroller.py` at 100 Hz. Tests: `tests/test_mk4_lat_latch.py`.

The MK4 steers by angle. While the request is on, the EPS holds the commanded angle and has no torque limit, so it fights
a driver who turns the wheel. The only lever is when to send the request.

## Rules

1. **Takeover**: |driver torque| above 130 for 10 frames, or above 170 once.
2. **Hold**: at least 1 s after the last sample above 130.
3. **Hand back by position**: only with |wheel| <= 30 deg and |rate| <= 30 deg/s, at any speed.
4. **Hand still steering**, which a released wheel never meets:
   - at 40 kph or more, |torque| > 60 with the command more than 3 deg from the wheel keeps 0.5 s of hold;
   - below 40 kph, |torque| > 80 keeps 0.3 s of hold.
5. **Lane change**: with openpilot's lane change on, torque toward the new lane is a nudge up to 220. In `carstate.py`,
   torque toward the blinker held above 110 for 0.1 s counts as `steeringPressed`.

The latch also runs while disengaged: a turn started before engaging stays with the driver. It only drops the request, so
the panda's limits do not change: idle frames carry the measured angle, and the request comes back from it.

`interface.py` counts the EPS fault on what the carcontroller requested (`lat_active_out`), not on `CC.latActive`.

## Data

Replay of 16 drives, 238 min engaged. A fight is a hand-back followed by |torque| > 130 within 1.5 s.

| Rules | Hand-backs mid-corner | Fights >= 40 kph | Fights < 40 kph | Lateral lost >= 40 kph (hands off) |
|---|---|---|---|---|
| fixed 1 s hold | 141 | 242 | - | - |
| 1 to 3 | 0 | 171 | 302 | 26 s hands off |
| 1 to 4 | 0 | 99 | 228 | 76 s (33 s) |

Hand force alone does not work as a release test: a hand driving straight reads 54 median, above 75 a third of the time.

Tried and dropped:
- release by hand force at any speed: 111 to 330 s of highway lateral lost;
- rule 4's angle test below 40 kph: 3 deg is model jitter there, 7.5% of city lateral lost;
- reset on disengage: engages into a wheel the driver is turning;
- a faster command on hand-back: brings the low speed hunting back.

The torque was recorded under the old rules, and drivers may react differently to these.

## Authority byte

STEER_CMD byte 22 goes from 0x81 (0) to 0xE5 (100). The camera ramps it by 4 per frame in 0.5 s, and never holds a value in
between. The carcontroller sends the same ramp once `A_RX_STEER_REQUESTED` is 1. Whether a value in between softens the EPS
is not known. To find out, compare |torque| / |wheel - command| over the first 0.5 s after a hand-back with the later value.

## Known limits

- After a takeover in a long bend or a roundabout, openpilot steers again only with the wheel under 30 deg.
- With the wheel left to the driver, the cluster's LKAS icon stays on. `gwmLatState.reason` has the cause: `driverOverride`
  or `wheelReturning`.
- A single kick above 170 in a hands-off roundabout would free the wheel. None in 3.2 h of data.
- A hand-back in a fast curve starts above the 3 m/s^2 limit when the wheel is between that and 30 deg: the panda rejects the
  first frames, until the command comes down.

"""MK4 lateral hand-off latch: when the carcontroller sends the angle request (0x3F) and when it leaves the wheel idle.

MK4 steers by angle: while the request is on, the EPS holds the commanded angle, so it fights a driver who turns the
wheel faster than the command can follow (0.6 deg/20 ms below 25 kph). Everything here only ever drops the request
(idle 0x1F, wheel free); openpilot's own engagement (CC.latActive) and the panda limits are unchanged.
Strategy, data and the alternatives rejected: docs/mk4_lat_latch.md.
"""
from collections import deque

from opendbc.car import DT_CTRL

# Driver override (NOT carstate.steeringPressed: that is the separate shared-code steerOverride event, on above 155 / off
# below 120). Tuned for fully hands-off use. 100 sustained was the "soquinho" cause: the torque sensor reads EPS reaction
# torque up to ~134 hands-off in light curves (routes 56/57/58: >100 for 8-23% of curve time), so the latch false-tripped
# ~1x/36s engaged and released the wheel mid-curve for the 1 s hold. 100 Hz replay on route 1f: 130/170 keeps every real
# grab (2/2) with ZERO hands-off trips (sustained hands-off never exceeds 140; longest run >120 was 160 ms). Trade-off: a
# gentle grab below 130 sustained no longer hands off (the old reason for 100) — accepted, it cost a soquinho every ~36 s.
OVERRIDE_TORQUE = 130          # sustained |driver torque| to hand off; hands-off peaks (~134) are single frames, absorbed by debounce
OVERRIDE_INSTANT_TORQUE = 170  # firm grab -> release within one frame
OVERRIDE_FRAMES = 10           # ~100 ms @100 Hz
# Hold lat off >= 1 s after the last |torque| > OVERRIDE_TORQUE (refreshed while the driver keeps pushing).
OVERRIDE_HOLD_FRAMES = 100

# The mid-corner "lock" (routes 201/202): drivers turn intersection corners by hand, hand over hand, and unwind on caster
# torque (< 130), so the 1 s hold ran out mid-turn and the request came back at the apex or while unwinding; the
# rate-limited command then held a wheel turning 45-180 deg/s until the next override (~0.1 s). After an override the
# request now comes back only once the driver has handed back a wheel near center and still: |wheel| <= MK4_LAT_RETURN_DEG
# and |rate| <= MK4_LAT_RETURN_RATE. Position, not hand force: this driver's hand alone holds 54 median / > 75 a third of
# the time on a straight road, so a "hands off" torque gate kept lateral off on straights and still let it in mid-corner.
# The latch runs while disengaged too: a turn the driver made just before engaging stays theirs until handed back.
# One rule on purpose: resetting on disengage, a turning-wheel check on engage and a 330 deg start limit were tried
# and dropped (docs/mk4_lat_latch.md): they only patched each other's side effects.
# Replay of 16 drives / 238 min engaged: mid-corner re-grabs 141 -> 0, re-grabs at >= 40 kph followed by a new override
# 242 -> 171, wait on straights 69 s in total (p50 0.03 s), hands-off lateral lost at >= 40 kph 26 s.
MK4_LAT_RETURN_DEG = 30.
MK4_LAT_RETURN_RATE = 30.      # deg/s
MK4_LAT_RATE_FRAMES = 10       # wheel rate over 0.1 s of measured angle (carstate STEERING_RATE is not validated on MK4)

# Highway hand-back fights (171 at >= 40 kph in the same replay: the wheel came back while the driver was still steering
# elsewhere; at the hand-back openpilot's command opposed the driver in 78%: back to the old lane / the lane center).
# Two conditions keep the hold alive while the driver's hand is still working; both need the hand, so a released wheel
# always comes back as before (a pure "command agrees with the wheel" gate never hands back if a free wheel drifts).
# - >= 40 kph: |torque| > 60 AND |commanded angle - wheel| > 3 deg keeps at least 0.5 s of hold (independent analysis 1;
#   the full 1 s left the wheel free ~1 s after a highway correction ended, 97 s hands-off; 0.5 s: 33 s, Fable review).
# - < 40 kph: |torque| > 80 keeps at least 0.3 s of hold (independent analysis 2): at low speed 3 deg is model jitter,
#   so the agreement test there cost 7.5% of city lateral (3.5% hands-off).
# Replay (16 drives): fights >= 40 kph 171 -> 99, < 40 kph 302 -> 228, mid-corner re-grabs stay 0; lateral lost
# >= 40 kph 76 s (33 hands-off) of 105 min, < 40 kph 64 s (21 hands-off) of 97 min. On real hand-backs, torque 80-130 in
# the last 0.3 s preceded a new push in 72% (>= 40 kph) / 86% (< 40 kph) vs 50% / 62% without.
MK4_LAT_AGREE_MIN_KPH = 40.
MK4_LAT_HANDS_ON_TORQUE = 60
MK4_LAT_AGREE_DEG = 3.
MK4_LAT_AGREE_HOLD_FRAMES = 50
MK4_LAT_ACTIVE_HAND_TORQUE = 80
MK4_LAT_ACTIVE_HAND_FRAMES = 30

# Lane change: with openpilot's lane change under way (blinker + lane change assist active toward it, >= 32 kph, no car
# in that blind spot; carcontroller decides), torque toward the new lane is the driver's nudge, not a takeover: it does
# not trip the override below MK4_LAT_LC_GRAB, so openpilot makes the change. The nudges seen peak at 139-205 (median
# ~165, fable_round2/lca.out; 42 highway blinker takeovers, max 205), above the 170 instant trip half the time. 220 keeps
# a firm grab a takeover (blinker left on after the change, an exit the model does not take; Neon review: at 250 only
# 1.5% of all takeovers would have tripped). Torque against the blinker trips as usual.
MK4_LAT_LC_GRAB = 220


class Mk4LatLatch:
  def __init__(self):
    self.override_active = False
    self.override_counter = 0
    self.override_hold = 0
    self.return_wait = False   # hold over, waiting for the wheel back near center (gwmLatState wheelReturning)
    self.angles: deque[float] = deque(maxlen=MK4_LAT_RATE_FRAMES + 1)

  def update(self, lat_request: bool, driver_torque: float, wheel_deg: float, cmd_deg: float, v_kph: float,
             lane_change_dir: int = 0) -> bool:
    """True when the carcontroller should send the angle request this frame (called at 100 Hz). cmd_deg is the angle
    openpilot asks for (CC.actuators.steeringAngleDeg); lane_change_dir +1 left / -1 right while its lane change is on."""
    tq = abs(driver_torque)
    self.angles.append(wheel_deg)
    rate = (wheel_deg - self.angles[0]) / (DT_CTRL * (len(self.angles) - 1)) if len(self.angles) > 1 else 0.

    if lane_change_dir != 0 and driver_torque * lane_change_dir > 0:
      self.override_counter = OVERRIDE_FRAMES if tq > MK4_LAT_LC_GRAB else max(0, self.override_counter - 1)
    elif tq > OVERRIDE_INSTANT_TORQUE:
      self.override_counter = OVERRIDE_FRAMES
    elif tq > OVERRIDE_TORQUE:
      self.override_counter = min(OVERRIDE_FRAMES, self.override_counter + 1)
    else:
      self.override_counter = max(0, self.override_counter - 1)

    self.return_wait = False
    if self.override_active:
      if tq > OVERRIDE_TORQUE:
        self.override_hold = OVERRIDE_HOLD_FRAMES
      elif v_kph >= MK4_LAT_AGREE_MIN_KPH:
        if tq > MK4_LAT_HANDS_ON_TORQUE and abs(cmd_deg - wheel_deg) > MK4_LAT_AGREE_DEG:
          self.override_hold = max(self.override_hold, MK4_LAT_AGREE_HOLD_FRAMES)
      elif tq > MK4_LAT_ACTIVE_HAND_TORQUE:
        self.override_hold = max(self.override_hold, MK4_LAT_ACTIVE_HAND_FRAMES)
      self.override_hold = max(0, self.override_hold - 1)
      if self.override_counter <= 0 and self.override_hold <= 0:
        if abs(wheel_deg) <= MK4_LAT_RETURN_DEG and abs(rate) <= MK4_LAT_RETURN_RATE:
          self.override_active = False
        else:
          self.return_wait = True
    elif self.override_counter >= OVERRIDE_FRAMES:
      self.override_active = True
      self.override_hold = OVERRIDE_HOLD_FRAMES

    return lat_request and not self.override_active

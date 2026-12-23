"""When the MK4 leaves the wheel to the driver, and when it takes it back.

The EPS holds the commanded angle and has no torque limit, so it fights a driver who turns the wheel. This only ever drops
the steering request: engagement and the panda are unchanged. The data behind the numbers is in docs/mk4_lat_latch.md.
"""
from collections import deque

from opendbc.car import DT_CTRL

# Takeover: 130 held for 0.1 s, or 170 at once. The EPS reaction alone reads up to ~134 in curves, in single samples.
OVERRIDE_TORQUE = 130
OVERRIDE_INSTANT_TORQUE = 170
OVERRIDE_FRAMES = 10
OVERRIDE_HOLD_FRAMES = 100  # after the last sample over OVERRIDE_TORQUE

# Hand back: only a wheel near center and still. In a corner the torque drops hand over hand and while the wheel unwinds, and
# a request there locks the wheel mid-turn.
MK4_LAT_RETURN_DEG = 30.
MK4_LAT_RETURN_RATE = 30.  # deg/s
MK4_LAT_RATE_FRAMES = 10  # the rate is over 0.1 s of measured angle

# A hand still steering keeps the hold: at speed, torque with the command away from the wheel; below 40 kph, where 3 deg is
# model jitter, torque alone. Both need the hand, so a released wheel always comes back.
MK4_LAT_AGREE_MIN_KPH = 40.
MK4_LAT_HANDS_ON_TORQUE = 60
MK4_LAT_AGREE_DEG = 3.
MK4_LAT_AGREE_HOLD_FRAMES = 50
MK4_LAT_ACTIVE_HAND_TORQUE = 80
MK4_LAT_ACTIVE_HAND_FRAMES = 30

# With openpilot's lane change on, torque toward the new lane is the nudge that starts it (139-205 seen), not a takeover.
MK4_LAT_LC_GRAB = 220


class Mk4LatLatch:
  def __init__(self):
    self.override_active = False
    self.override_counter = 0
    self.override_hold = 0
    self.return_wait = False  # hold over, waiting for the wheel near center
    self.angles: deque[float] = deque(maxlen=MK4_LAT_RATE_FRAMES + 1)

  def update(self, lat_request: bool, driver_torque: float, wheel_deg: float, cmd_deg: float, v_kph: float,
             lane_change_dir: int = 0) -> bool:
    """Whether to send the steering request this frame (100 Hz). lane_change_dir: +1 left, -1 right, 0 none"""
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

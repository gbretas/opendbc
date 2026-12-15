"""MK4 EPS re-arm: drops the angle request for a moment when the EPS has stopped following it.

Once A_RX_STEER_REQUESTED leaves 1 under a standing request, the EPS does not come back to it: in 254 min of logged
steering it did so 88 times, for up to 49 s, and never recovered by itself. After 0.3 s without the request it followed the
next one within 40 ms, all 62 times the driver's hands were off.

It runs after the hand-off latch (mk4_lat_latch.py) and can only clear the request the latch lets through, never set it. It
does nothing while the driver acts (hand on the wheel, brake, stalk UP).
"""

# 100 Hz frames
STUCK_FRAMES = 40           # refused this long with the wheel off the plan (a new request takes up to 0.3 s to be followed)
STUCK_ON_PLAN_FRAMES = 150  # wheel on the plan: the EPS can report 2 for ~1 s and still steer (interface.py)
RELEASE_FRAMES = 30         # request off
QUIET_FRAMES = 30           # no driver action for this long, to drop the request and to bring it back
MAX_ATTEMPTS = 3
RECOVERED_FRAMES = 100      # followed for this long: the attempts count from zero again


class Mk4EpsRearm:
  def __init__(self):
    self.stuck_frames = 0
    self.followed_frames = 0
    self.quiet_frames = 0
    self.release_frames = 0
    self.attempts = 0
    self.gave_up = False  # out of attempts and still refused: the request stays on, the driver has to take over

  def update(self, engaged: bool, lat_request: bool, eps_obeying: bool, off_plan: bool, driver_active: bool) -> bool:
    """True when the carcontroller should send the angle request this frame. engaged is CC.latActive, lat_request what the
    latch makes of it."""
    self.quiet_frames = 0 if driver_active else min(self.quiet_frames + 1, QUIET_FRAMES)
    driver_quiet = self.quiet_frames >= QUIET_FRAMES
    self.gave_up = False

    if not engaged:
      self.attempts = 0
    if not lat_request:
      # the latch or openpilot dropped the request: that is a release already
      self.stuck_frames = self.followed_frames = self.release_frames = 0
      return False

    if self.release_frames > 0:
      self.release_frames -= 1
      if self.release_frames == 0 and not driver_quiet:
        self.release_frames = 1
      return self.release_frames == 0

    self.stuck_frames = 0 if eps_obeying else self.stuck_frames + 1
    self.followed_frames = self.followed_frames + 1 if eps_obeying else 0
    if self.followed_frames >= RECOVERED_FRAMES:
      self.attempts = 0

    if self.stuck_frames >= (STUCK_FRAMES if off_plan else STUCK_ON_PLAN_FRAMES):
      if self.attempts >= MAX_ATTEMPTS:
        self.gave_up = True
      elif driver_quiet:
        self.attempts += 1
        self.stuck_frames = 0
        self.release_frames = RELEASE_FRAMES
        return False
    return True

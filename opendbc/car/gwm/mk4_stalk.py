"""MK4 gear-stalk gestures: gentle DOWN = steering only, detent = steering + ACC, any UP = off."""
from __future__ import annotations

from opendbc.car.gwm.gwmcan import gwm_checksum

GEAR_STALK = 0xC7     # STALK_FURTHER bit 12, STALK_UP bit 13, STALK_DOWN bit 14
AP_STALK = 0xA1       # STEER_AND_AP_STALK: AP_CANCEL_COMMAND bit 46
BRAKE2 = 0x120        # PEDAL_BRAKE_PRESSED bit 11
WHEEL_SPEEDS = 0x13B  # four 13-bit wheel speeds, 0.05924739 kph
# the panda's RX checks (gwm.h): it ignores a frame of another length, and a 0xA1 / WHEEL_SPEEDS frame with a bad CRC
LENGTHS = {GEAR_STALK: 8, AP_STALK: 8, BRAKE2: 64, WHEEL_SPEEDS: 64}


def _bit(dat: bytes, b: int) -> bool:
  return bool((dat[b // 8] >> (b % 8)) & 1)


class Mk4StalkMirror:
  """openpilot's copy of the panda's MK4 ACC authorization (opendbc/safety/modes/gwm.h, op-cruise stalk rules),
  fed every main-bus frame in bus order (interface.update), so both layers judge each gesture on the same brake,
  speed and stalk sequence. card may drain several frames in one step: carstate's per-step values lost that order
  (a detent seen by the panda with the brake down, released later in the same step, enabled ACC in openpilot while
  the panda kept it blocked). Its events are what carstate turns into button presses:
    "acc": a detent the panda authorizes ACC on (fresh detent, brake up, gesture started moving)
    "lat": steering only: a detent made with the brake down, or a gentle DOWN released short of the detent while moving
  A frame with UP set is a cancel: it drops the step's pending gestures, as the panda disarms on it, and every fresh
  UP (after a frame without it) is counted, so carstate emits a cancel press for each even when UP spans the step edge.
  test_gwm.TestGwmMk4AngleSafety.test_gestures_agree_with_carstate checks this copy against the C.

  Where it stops: it copies the gesture rules, not the panda's RX bookkeeping (counters, exit_controls on an invalid
  frame, the heartbeat). A 0xA1 cancel drops controls in the panda, so it ends the gesture here: only a fresh DOWN
  re-arms (carstate also drops every gesture of a step with a cancel, the panda disarming again on a held one).
  One rule is openpilot's own, stricter than the panda: a gesture counts only if it started in D (in_drive, set by
  carstate each step), since DOWN is also the N->D shift."""

  def __init__(self) -> None:
    self.brake = False
    self.speed_mm_s = 0  # the panda's vehicle_speed sample: m/s * 1000, rounded (VEHICLE_SPEED_FACTOR)
    self.down_prev = False
    self.detent_prev = False
    self.gesture_moving = False
    self.gesture_detent = False
    self.up_prev = False
    self.in_drive = False  # carstate's gear gate as of the last step: D in that step and the one before
    self.gesture_in_drive = False
    self.events: list[str] = []
    self.fresh_up = False

  def frame(self, address: int, dat: bytes) -> None:
    if len(dat) != LENGTHS.get(address, len(dat)):
      return
    if address == BRAKE2:
      self.brake = _bit(dat, 11)
    elif address in (WHEEL_SPEEDS, AP_STALK) and dat[0] != gwm_checksum(address, None, bytearray(dat)):
      return
    elif address == AP_STALK:
      if _bit(dat, 46):
        self.events.clear()
        self.gesture_moving = False
    elif address == WHEEL_SPEEDS:
      wheels = [((dat[i] << 8) | dat[i + 1]) & 0x1FFF for i in (1, 3, 41, 43)]
      self.speed_mm_s = int(sum(wheels) / 4. * 0.05924739 / 3.6 * 1000. + 0.5)
    elif address == GEAR_STALK:
      self.stalk(down=_bit(dat, 14), further=_bit(dat, 12), up=_bit(dat, 13))

  def stalk(self, down: bool, further: bool, up: bool) -> None:
    down = down and not up
    detent = down and further
    if down and not self.down_prev:
      self.gesture_moving = self.speed_mm_s > 500  # > 0.5 m/s
      self.gesture_detent = False
      self.gesture_in_drive = self.in_drive
    if detent and not self.detent_prev and self.gesture_moving:
      self._event("lat" if self.brake else "acc")
    if detent:
      self.gesture_detent = True
    if not down and self.down_prev and self.gesture_moving and not self.gesture_detent:
      self._event("lat")
    if up:
      self.events.clear()
      self.fresh_up |= not self.up_prev
    self.down_prev, self.detent_prev, self.up_prev = down, detent, up

  def _event(self, event: str) -> None:
    if self.gesture_in_drive:
      self.events.append(event)

  def pop_events(self) -> tuple[list[str], bool]:
    """The step's gesture events, and whether a fresh UP happened in it."""
    events, fresh_up, self.events, self.fresh_up = self.events, self.fresh_up, [], False
    return events, fresh_up


def mk4_stalk_cancel(ap_cancel: bool, stalk_up: bool) -> bool:
  """Any stalk UP turns everything off.

  The column module sends AP_CANCEL only when the lever reaches the UP detent. A lighter tap only sets
  GEAR_STALK.STALK_UP, which left openpilot engaged (route 1b9 @732 s): "UP turns off" must not depend
  on how far the lever went.
  """
  return ap_cancel or stalk_up

"""MK4 gear stalk: the DOWN detent engages steering and ACC, any UP or the brake ends both.

openpilot's rules are stricter than the panda's, so that on the same frames it does not engage while the panda refuses:
- panda: a fresh detent with the brake up
- here: also in D and moving through the whole pull, with clean 0x13B / 0xA1 counters. The two counter histories start apart,
  as card parses before pandad sets the safety mode
A frame lost between the two can still leave them apart: openpilot then raises controlsMismatch.
"""
from __future__ import annotations

from collections.abc import Iterable


# GEAR_STALK_POSITION as the lever sends it, each bit with its complement. The CRC is not checked, so any other byte counts as
# DOWN held: neither a detent nor a release.
MK4_STALK_REST, MK4_STALK_GENTLE, MK4_STALK_DETENT, MK4_STALK_UP, MK4_STALK_FURTHER_UP = 0x0F, 0x4B, 0x5A, 0x2D, 0x3C
MK4_STALK_CODES = (MK4_STALK_REST, MK4_STALK_GENTLE, MK4_STALK_DETENT, MK4_STALK_UP, MK4_STALK_FURTHER_UP)


class Mk4StalkGestures:
  """One card step of GEAR_STALK frames in bus order -> True on an engage."""

  def __init__(self) -> None:
    # a lever or a brake already held at the start is not a fresh one
    self.down_prev = True
    self.detent_prev = False
    self.pull_ok = False  # every step of the held pull was eligible
    self.brake_prev = True

  def update(self, stalk: Iterable[float], *, brake: bool, brake_last: bool, cancel: bool,
             gear_d: bool, moving: bool, counters_ok: bool) -> bool:
    """stalk: GEAR_STALK_POSITION of every frame of the step, in order; brake, cancel: in any frame; brake_last: in the last one"""
    detent_ok = False
    for position in stalk:
      if position not in MK4_STALK_CODES:
        self.down_prev = True
        continue
      down = position in (MK4_STALK_GENTLE, MK4_STALK_DETENT)
      detent = position == MK4_STALK_DETENT
      if down and not self.down_prev:
        self.pull_ok = True
      elif not down:
        self.pull_ok = False
      if detent and not self.detent_prev:
        detent_ok = self.pull_ok
      self.down_prev, self.detent_prev = down, detent

    braking = brake or self.brake_prev
    self.brake_prev = brake_last
    if cancel or not gear_d or not moving or not counters_ok:
      self.pull_ok = detent_ok = False
    return detent_ok and not braking


def mk4_stalk_cancel(ap_cancel: bool, stalk_up: bool) -> bool:
  """AP_CANCEL comes only at the UP detent; a lighter UP shows only on GEAR_STALK"""
  return ap_cancel or stalk_up


# Flex engage mode (h6-flex-v3/v4/v5): gentle DOWN = steering only, detent x2 = steering + ACC, hold = resume
def update_mk4_down_gestures(*, enable_gesture: bool, further: bool, gear_d: bool, v_ego: float,
                             prev_enable_gesture: bool, engage_latch: bool, gesture_fired: bool,
                             prev_engage: int) -> tuple[int, int, bool, bool]:
  """Return (engage, lkas, engage_latch, gesture_fired).

  Full engage on detent press. LKAS pulse on release of a press that never
  reached the detent, so a hard pull sweeping through gentle does not toggle LKAS.
  """
  if enable_gesture and not prev_enable_gesture:
    engage_latch = gear_d and abs(v_ego) > 0.5
    gesture_fired = False
  engage = int(enable_gesture and further and engage_latch)
  if engage and not prev_engage:
    gesture_fired = True
  lkas = int(prev_enable_gesture and not enable_gesture and engage_latch and not gesture_fired)
  return engage, lkas, engage_latch, gesture_fired


MK4_DOUBLE_PULL_FRAMES = 100  # h6-flex-v3: 1.0 s @100 Hz between the two detent pulls


def update_mk4_double_pull(*, detent: int, prev_detent: int, window: int) -> tuple[int, int]:
  """h6-flex-v3: one detent pull is left to the car (stock ACC); a second detent pull within
  MK4_DOUBLE_PULL_FRAMES engages openpilot steering on top. Returns (engage_pulse, window).

  `detent` is the level from update_mk4_down_gestures (already gated to D, moving). The pulse is one
  frame long so it produces exactly one setCruise press/release pair.
  """
  engage = 0
  if detent and not prev_detent:
    if window > 0:
      engage = 1
      window = 0
    else:
      window = MK4_DOUBLE_PULL_FRAMES
  elif window > 0:
    window -= 1
  return engage, window


MK4_RESUME_HOLD_FRAMES = 80  # h6-flex-v4: 0.8 s @100 Hz holding the detent = resume (like the stock ACC)


def update_mk4_hold_resume(*, detent: int, hold_frames: int, fired: bool) -> tuple[int, int, bool]:
  """h6-flex-v4: holding the stalk at the detent restores the state before the last disarm, the same
  gesture the car's own ACC uses to resume its set speed (the stock ACC still sees the stalk and resumes
  itself). Returns (resume_pulse, hold_frames, fired); one pulse per hold.
  """
  if detent:
    hold_frames += 1
  else:
    hold_frames = 0
    fired = False
  resume = 0
  if detent and not fired and hold_frames >= MK4_RESUME_HOLD_FRAMES:
    resume = 1
    fired = True
  return resume, hold_frames, fired

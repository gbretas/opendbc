"""MK4 gear-stalk gestures: gentle DOWN = steering only, detent = steering + ACC, any UP = off.

Two layers judge the stalk, and openpilot's rules are strictly narrower than the panda's, so openpilot never has ACC
while the panda blocks it, whatever order the frames come in and however card splits them into steps:
- the panda (safety/modes/gwm.h) keeps the coarse rules: any fresh DOWN or detent arms controls, a fresh detent with
  the brake up authorizes ACC, and every pressed brake frame, any UP, a 0xA1 cancel or a controls drop revokes it;
- carstate judges each card step fail-closed (Mk4StalkGestures): ACC needs a fresh detent in a pull begun moving in D,
  no pressed brake frame in the step nor at the end of the one before, and no cancel in the step.
Only frames the panda accepts may reach the gestures: the CANParser reads a frame of any length, so interface.update
drops the wrong-length ones (MK4_GESTURE_LENGTHS) first.
"""
from __future__ import annotations

from collections.abc import Iterable

# the frames the gestures read and the only length the panda accepts for each (gwm.h RX checks)
MK4_GESTURE_LENGTHS = {0xA1: 8, 0xC7: 8, 0x120: 64}


class Mk4StalkGestures:
  """One card step of GEAR_STALK frames in bus order -> "acc" (setCruise), "lat" (lkas) or None."""

  def __init__(self) -> None:
    self.down_prev = False
    self.detent_prev = False
    self.gesture_ok = False      # this pull began moving in D, and no step since left D or carried a cancel
    self.gesture_detent = False  # this pull reached the detent
    self.brake_prev = False      # the brake at the end of the last step

  def update(self, stalk: Iterable[tuple[bool, bool, bool]], *, brake: bool, brake_last: bool, cancel: bool,
             gear_d: bool, moving: bool) -> str | None:
    """stalk: (STALK_DOWN, STALK_FURTHER, STALK_UP) per frame of the step; brake: any pressed brake frame in it;
    brake_last: its last brake value; cancel: any UP or 0xA1 cancel in it; gear_d: in D this step and the last;
    moving: above 0.5 m/s. DOWN is also the N->D shift: a step out of D voids the pull, its own first step included."""
    event = None
    for down_sig, further, up in stalk:
      down = bool(down_sig) and not up  # UP with DOWN is a cancel, as in the panda
      detent = down and bool(further)
      if down and not self.down_prev:
        self.gesture_ok = moving  # and in D: a step out of D voids it below
        self.gesture_detent = False
      if detent and not self.detent_prev:
        event = "detent"
      elif not down and self.down_prev and not self.gesture_detent:
        event = "gentle"
      self.gesture_detent |= detent
      self.down_prev, self.detent_prev = down, detent

    braking = brake or self.brake_prev
    self.brake_prev = brake_last
    if cancel or not gear_d:
      self.gesture_ok = False
    if event is None or not self.gesture_ok:
      return None
    return "acc" if event == "detent" and not braking else "lat"


def mk4_stalk_cancel(ap_cancel: bool, stalk_up: bool) -> bool:
  """Any stalk UP turns everything off.

  The column module sends AP_CANCEL only when the lever reaches the UP detent. A lighter tap only sets
  GEAR_STALK.STALK_UP, which left openpilot engaged (route 1b9 @732 s): "UP turns off" must not depend
  on how far the lever went.
  """
  return ap_cancel or stalk_up

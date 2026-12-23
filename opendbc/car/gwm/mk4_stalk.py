"""MK4 gear stalk: the DOWN detent engages steering and ACC, any UP or the brake ends both.

openpilot's rules are stricter than the panda's, so that on the same frames it does not engage while the panda refuses:
- panda: a fresh detent with the brake up
- here: also in D and moving through the whole pull, with clean counters on what the panda checks. The two counter histories start apart,
  as card parses before pandad sets the safety mode
A frame lost between the two can still leave them apart: openpilot then raises controlsMismatch.
"""
from __future__ import annotations

from collections.abc import Iterable


# GEAR_STALK_POSITION as the lever sends it, each bit with its complement. Any other byte counts as DOWN held: neither a detent
# nor a release.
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

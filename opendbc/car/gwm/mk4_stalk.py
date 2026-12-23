"""MK4 gear stalk: the DOWN gestures that engage. Any UP or the brake disengages.

openpilot's rules are stricter than the panda's, so that on the same frames it does not engage while the panda refuses:
- panda: a fresh pull with the brake up
- here: also in D through the whole pull, with clean counters on what the panda checks. The two counter histories start apart,
  as card parses before pandad sets the safety mode
A frame lost between the two can still leave them apart: openpilot then raises controlsMismatch.
"""
from collections.abc import Iterable


# GEAR_STALK_POSITION as the lever sends it, each bit with its complement. Any other byte counts as DOWN held: neither a detent
# nor a release.
MK4_STALK_REST, MK4_STALK_GENTLE, MK4_STALK_DETENT, MK4_STALK_UP, MK4_STALK_FURTHER_UP = 0x0F, 0x4B, 0x5A, 0x2D, 0x3C
MK4_STALK_CODES = (MK4_STALK_REST, MK4_STALK_GENTLE, MK4_STALK_DETENT, MK4_STALK_UP, MK4_STALK_FURTHER_UP)

MK4_STALK_HOLD_FRAMES = 80  # 0.8 s


class Mk4StalkGestures:
  def __init__(self) -> None:
    # a lever or a brake already held at the start is not a fresh one
    self.down_prev = True
    self.detent_prev = False
    self.pull_ok = False  # every step of the held pull was eligible
    self.pull_detent = False  # it reached the detent, or met the brake: letting go is not a gesture
    self.brake_prev = True
    self.held_frames = 0

  def update(self, stalk: Iterable[float], *, brake: bool, brake_last: bool, cancel: bool,
             gear_d: bool, counters_ok: bool) -> tuple[bool, bool, bool]:
    """One card step -> (gentle DOWN released before the detent, detent, detent held for MK4_STALK_HOLD_FRAMES)
    stalk: GEAR_STALK_POSITION of every frame of the step, in order; brake, cancel: in any frame; brake_last: in the last one"""
    gentle = engage = False
    for position in stalk:
      if position not in MK4_STALK_CODES:
        self.down_prev = True
        continue
      down = position in (MK4_STALK_GENTLE, MK4_STALK_DETENT)
      detent = position == MK4_STALK_DETENT
      if down and not self.down_prev:
        self.pull_ok = True
        self.pull_detent = False
      elif not down:
        gentle |= self.pull_ok and not self.pull_detent and position == MK4_STALK_REST
        self.pull_ok = False
      if detent and not self.detent_prev:
        engage = self.pull_ok
      self.pull_detent |= detent
      self.down_prev, self.detent_prev = down, detent

    braking = brake or self.brake_prev
    self.brake_prev = brake_last
    if cancel or not gear_d or not counters_ok:
      self.pull_ok = gentle = engage = False
    gentle &= not braking
    engage &= not braking
    self.pull_detent |= braking

    if engage:
      self.held_frames = 1
    elif self.held_frames > 0:
      self.held_frames = self.held_frames + 1 if self.detent_prev and self.pull_ok and not braking else 0
    return gentle, engage, self.held_frames == MK4_STALK_HOLD_FRAMES

"""MK4 gear-stalk gestures: the DOWN detent engages steering + ACC, any UP turns everything off.

There is one engage gesture: the lever pulled to the DOWN detent. A gentle DOWN short of it does nothing, so a brush of
the lever never engages. Steering only is MADS's: the brake ends ACC and keeps steering, and a detent reached with the
brake down engages steering only.

Two layers judge the stalk, and openpilot's rules are strictly narrower than the panda's, so on the frames both accept
openpilot does not have ACC while the panda blocks it, whatever order the frames come in and however card splits them
into steps:
- the panda (safety/modes/gwm.h) keeps the coarse rules: a fresh detent arms controls and, with the brake up,
  authorizes ACC; every pressed brake frame, any UP, a 0xA1 cancel or a controls drop revokes ACC;
- carstate judges each card step fail-closed (Mk4StalkGestures): ACC needs a fresh detent in a pull whose every step
  was moving (every CRC-checked front-wheel sample of the step and the last of the step before), in D (every gear
  frame of the step and the last), with no cancel and a clean counter history on 0x13B / 0xA1, and no pressed brake
  frame in the detent's step nor at the end of the one before.
Both read the same frames: interface.update drops the frames whose length is not the DBC's (the panda accepts no
other), and the CANParser drops the RX-checked ones with a bad CRC, or a counter that does not follow on 0x13B / 0xA1,
as the panda does. The two counter histories start apart (card parses before pandad sets the safety mode, which
zeroes the panda's), so they can disagree on a frame for a while: no pull counts until the parser's history is clean.
The gates are for entry only: leaving ACC is the brake or any UP.
Not covered, by design (closing them needs openpilot to read the panda's authorization):
- a bad frame drops the panda's controls but not openpilot's: openpilot raises controlsMismatch after 0.5 s, unless a
  detent re-arms both first (with the brake down, both are steering only: the brake already ended openpilot's ACC);
- a frame lost between the panda and card, or dropped as bad by both: the gesture is judged on the last good values;
- a heartbeat drop across a pull held over ~2-3 s.
In each, either both layers decide on the same last good values, or the panda is the one refusing ACC.
"""
from __future__ import annotations

from collections.abc import Iterable


# GEAR_STALK_POSITION of the DOWN detent. The lever's bits come with their complements (0x5A: DOWN and FURTHER set, UP
# clear), and 0xC7 has no checksum or counter: any other byte is no detent, in both layers (gwm.h)
MK4_STALK_DETENT = 0x5A


class Mk4StalkGestures:
  """One card step of GEAR_STALK frames in bus order -> "acc" (setCruise), "lat" (lkas: a detent with the brake down)
  or None."""

  def __init__(self) -> None:
    # unknown until seen: a lever already held at the first step is no fresh pull, and the brake may have been down
    self.down_prev = True
    self.detent_prev = False
    self.pull_ok = False     # every step of this pull so far was moving, in D, with no cancel and clean counters
    self.brake_prev = True   # the brake at the end of the last step

  def update(self, stalk: Iterable[tuple[bool, int, bool]], *, brake: bool, brake_last: bool, cancel: bool,
             gear_d: bool, moving: bool, counters_ok: bool) -> str | None:
    """stalk: (STALK_DOWN, GEAR_STALK_POSITION, STALK_UP) per frame of the step; brake: any pressed brake frame in it;
    brake_last: its last brake value; cancel: any UP or 0xA1 cancel in it; gear_d: every gear frame of this step and
    the last in D; moving: every front-wheel sample of the step and the last of the step before above 0.5 m/s;
    counters_ok: the parser's 0x13B / 0xA1 counter histories are clean. DOWN is also the N->D shift: a step out of D
    voids the pull, its own first step included; so does a step below 0.5 m/s, the detent's own included. A detent
    keeps the eligibility of its own pull: a later pull in the same step (detent, release, DOWN) does not make it
    valid."""
    detent_ok = None  # a fresh detent in this step, and whether its pull was eligible
    for down_sig, position, up in stalk:
      down = bool(down_sig) and not up  # UP with DOWN is a cancel, as in the panda
      detent = position == MK4_STALK_DETENT
      if down and not self.down_prev:
        self.pull_ok = True  # a step of the pull out of D, stopped, canceled or with bad counters voids it below
      if detent and not self.detent_prev:
        detent_ok = self.pull_ok
      self.down_prev, self.detent_prev = down, detent

    braking = brake or self.brake_prev
    self.brake_prev = brake_last
    if cancel or not gear_d or not moving or not counters_ok:
      self.pull_ok = detent_ok = False
    if not detent_ok:
      return None
    return "lat" if braking else "acc"


def mk4_stalk_cancel(ap_cancel: bool, stalk_up: bool) -> bool:
  """Any stalk UP turns everything off.

  The column module sends AP_CANCEL only when the lever reaches the UP detent. A lighter tap only sets
  GEAR_STALK.STALK_UP, which left openpilot engaged (route 1b9 @732 s): "UP turns off" must not depend
  on how far the lever went.
  """
  return ap_cancel or stalk_up

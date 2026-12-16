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


# GEAR_STALK_POSITION as the lever sends it (route fa): each of the DOWN / UP / FURTHER bits comes with its complement.
# 0xC7's CRC algorithm is unknown and its counter is not checked (in either layer), so a byte the lever never sends
# is no detent and no release of a held one, here and in the panda (gwm.h); carstate also takes it as DOWN held. Any
# UP bit still cancels (carstate's `cancel`, the panda's STALK_UP).
MK4_STALK_REST, MK4_STALK_GENTLE, MK4_STALK_DETENT, MK4_STALK_UP, MK4_STALK_FURTHER_UP = 0x0F, 0x4B, 0x5A, 0x2D, 0x3C
MK4_STALK_CODES = (MK4_STALK_REST, MK4_STALK_GENTLE, MK4_STALK_DETENT, MK4_STALK_UP, MK4_STALK_FURTHER_UP)


class Mk4StalkGestures:
  """One card step of GEAR_STALK frames in bus order -> "acc" (setCruise), "lat" (lkas: a detent with the brake down)
  or None."""

  def __init__(self) -> None:
    # unknown until seen: a lever already held at the first step is no fresh pull, and the brake may have been down
    self.down_prev = True
    self.detent_prev = False
    self.pull_ok = False     # a pull is held, and every step of it so far was moving, in D, with no cancel and clean counters
    self.brake_prev = True   # the brake at the end of the last step

  def update(self, stalk: Iterable[float], *, brake: bool, brake_last: bool, cancel: bool,
             gear_d: bool, moving: bool, counters_ok: bool) -> str | None:
    """stalk: GEAR_STALK_POSITION per frame of the step, in bus order; brake: any pressed brake frame in it;
    brake_last: its last brake value; cancel: any UP or 0xA1 cancel in it; gear_d: every gear frame of this step and
    the last in D; moving: every front-wheel sample of the step and the last of the step before above 0.5 m/s;
    counters_ok: the parser's 0x13B / 0xA1 counter histories are clean. DOWN is also the N->D shift: a step out of D
    voids the pull, its own first step included; so does a step below 0.5 m/s, the detent's own included. A detent
    keeps the eligibility of its own pull: a later pull in the same step (detent, release, DOWN) does not make it
    valid."""
    detent_ok = False  # a fresh detent in this step, from an eligible pull
    for position in stalk:
      if position not in MK4_STALK_CODES:
        # no detent and no release of a held one (detent_prev kept). It counts as DOWN held: it may hide a pull's first
        # DOWN (the N->D shift), so the next pull needs a valid release first
        self.down_prev = True
        continue
      down = position in (MK4_STALK_GENTLE, MK4_STALK_DETENT)
      detent = position == MK4_STALK_DETENT
      if down and not self.down_prev:
        self.pull_ok = True  # a step of the pull out of D, stopped, canceled or with bad counters voids it below
      elif not down:
        self.pull_ok = False  # a release ends the pull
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

# MK4 lateral hand-off latch

Code: `opendbc/car/gwm/mk4_lat_latch.py` (`Mk4LatLatch`), called from `carcontroller.py` every frame (100 Hz).
Tests: `tests/test_mk4_lat_latch.py`, `tests/test_mk4_end_to_end.py`. Decided 2026-11-30 after routes 201/202.

## Problem

The MK4 steers by **angle**: while the request is on (`EPS_LKAS_ANGLE_ENABLE` 0x3F) the EPS holds the commanded wheel
angle; idle (0x1F) leaves the wheel free. There is no torque-limit field, so unlike Toyota (`TORQUE_WIND_DOWN`) or Nissan
(`lkas_max_torque`) the EPS cannot "give" under the driver's hand. The only lever is *when* to send the request.

Driver report: "in the middle of a turn at an intersection, openpilot briefly locks the wheel".

Routes 201/202 (2026-11-30): the driver turns intersection corners by hand (override active 67-75% of turning time).
The old latch (override at |torque| > 130 for 100 ms or > 170 once, then a fixed 1 s hold) handed the wheel back as soon
as the torque dipped under 130, which happens hand over hand and while the wheel unwinds on caster torque. The command
then came back rate-limited (0.6 deg/20 ms = 30 deg/s below 25 kph) while the driver turned at 45-180 deg/s, so the EPS
held the wheel until the next override, ~0.1 s later: the lock. 2-4 times per corner. Past 360 deg (`STEER_ANGLE_MAX`)
the command clips, so a re-grab at 410 deg pulled the wheel back 50-80 deg.

## Strategy (shipped)

1. **Override** (unchanged trigger): |driver torque| > 130 for 10 frames, or > 170 once.
2. **Hold** at least 1 s after the **last** |torque| > 130 (refreshed while the driver keeps pushing; the old hold ran out
   mid-turn).
3. **Hand back by position**: after the hold, openpilot steers again only once the wheel is near center and still:
   |wheel| <= 30 deg and |wheel rate| <= 30 deg/s (rate over 0.1 s of measured angle). Any speed.
4. **Hand still working** (added after the highway analysis below; both conditions need the hand, so a released wheel
   comes back exactly as in 1-3):
   - >= 40 kph: |torque| > 60 and |commanded angle - wheel| > 3 deg keeps at least 0.5 s of hold (driver's choice after
     the Fable review: the full 1 s left the wheel free ~1 s after a highway correction ended);
   - < 40 kph: |torque| > 80 keeps at least 0.3 s of hold.

5. **Lane change** (driver's choice, 2026-12-01: the nudge toward the blinker makes openpilot change lanes): with one
   blinker on at >= 20 mph, carstate counts torque toward it held > 110 for 0.1 s as `steeringPressed` (off < 85;
   otherwise 155 / 120), so lane change assist starts before the latch would trip at 130; and while lane change assist
   is on toward that blinker (CC.left/rightBlinker: any state but off, i.e. preLaneChange too, blinker on with lateral
   active, at most 10 s), >= 20 mph and that blind spot clear, torque toward it does not trip the override below 220
   (nudges peaked 139-205). Torque against the blinker trips as usual. After a change with the blinker still on the
   state returns to preLaneChange, so a hand still pushing that way can start a second change.
The latch runs while disengaged too, so a turn the driver made just before engaging (or before a stop) stays theirs
until handed back. A turn openpilot is steering by itself is never dropped.

`interface.py` counts the EPS fault (`steerFaultTemporary`) against what the carcontroller **actually requested**
(`CC.lat_active_out`), not `CC.latActive`: while the latch leaves the wheel idle the EPS is not meant to obey, and a hold
longer than the 1.5 s grab hold-off would otherwise raise a false fault, latched until disengage.

Panda safety: unchanged. The latch only drops the request; idle frames carry the measured wheel angle, which passes
`steer_angle_cmd_inactive_check`, and re-entry starts from the measured wheel (bumpless).

Why position and not hand force: this driver's hand alone, driving straight by hand, reads 54 median and > 75 a third of
the time (openpilot steering straight: 22 median). A "hands off" torque gate sits in the middle of a normal grip: it
kept lateral off on straights and still let it back in mid-corner.

## How it was chosen

Replay of 16 drives with engagement (238 min engaged, 181 min lateral active), per-frame carState torque/angle/speed and
`CC.latActive`. Re-grab = request rising edge while `latActive` was on for the previous 2 s (not an engage or a
standstill resume); "fight" = a re-grab followed by |torque| > 130 within 1.5 s (the lock).

| Strategy | Mid-corner re-grabs (fights) | Wait on straights | >= 40 kph re-grabs followed by a fight | Hands-off lateral lost >= 40 kph |
|---|---|---|---|---|
| Old latch | 141 (127) | - | 242 | - |
| P3+: return below 35-45 kph once torque < 75 and rate < 25 deg/s for 0.3 s, wheel < 150 deg | 18 (10) | 133 s, p50 0.33 s | 228 | 3 s |
| **Shipped: hand back by position** | **0 (0)** | **69 s, p50 0.03 s** | **171** | 26 s |

The shipped rule came from an independent (blind) analysis of the same data by a second model; P3+ was ours.

Rules tried on top of it and dropped (`_scripts/lat_latch/simplify.py`), because each only patched another's side effect:

| Variant | Engages into a wheel the driver is turning | Engages past 330 deg |
|---|---|---|
| **The rule alone** | **3** | **0** |
| + reset the latch on disengage (so an engage in a curve steers at once) | 12 | 3 |
| + treat an engage into a turning wheel as an override | 0 | 3 |
| + never start a request past 330 deg | 0 | 0 |

Mid-corner re-grabs stay 0 in all four, and the lateral time lost differs by 2-4 s. The reset only matters when the
driver engages in a curve right after pushing the wheel: openpilot then waits for the wheel back near center, which is
safe (the wheel stays free). openpilot by itself never winds the wheel near 330 deg: over 141 min of it steering with
no driver push in the previous 5 s, the wheel was past 90 deg for 1.1 s and peaked at ~110 deg
(`_scripts/lat_latch/self_steer_max.py`). The one engage past 330 deg in the data (route 201 9:07.8, wheel at 410 deg
from the driver's turn before a stop) is already covered by the rule alone.

Also rejected:
- *Hand-force release at all speeds* (torque < 60-80 for 0.3-0.5 s): 111-330 s of lateral lost on the highway.
- *No request above 90 deg at low speed* (Hyundai): 90 deg is Hyundai's EPS fault limit; openpilot steers past it
  hands-off in roundabouts (up to ~110 deg).
- *Faster command on re-grab*: brings back the crawl hunting the 0.6 deg/20 ms cap fixed (routes 70/72/73), needs a
  panda change, and a faster grab of a turning wheel is still a grab.
- *Command tracking the wheel*: with the request on, the EPS holds whatever angle it is given; across CAN/EPS lag it
  still resists a 45-180 deg/s turn.

Counterfactual caveat: the torque was recorded under the old latch; the driver may react differently to the new one.

## Highway hand-back fights (2026-12-01)

With rules 1-3, 171 hand-backs at >= 40 kph were followed by a new push within 1.5 s (the driver takes over 4.7 times a
minute there). Three independent analyses (`_scripts/lat_latch/{claude,fable,neon}_highway/`) agree: not resting hands
(|torque| median ~19 with lateral on); at the hand-back openpilot's command opposed the driver in 78% (134/171).
Classes (neon): blinker lane changes 43 (the latch trips at 130 before lane change assist's nudge at steeringPressed 155,
so the change often never starts and the model pulls back to the old lane), lane changes without blinker 19, in-lane
offsets / avoidance 59, curve EPS reaction + light hand 20, curve under/over-steer 17, straight resting hand 13. Split:
~36% pure code artifacts, ~64% real driver/model path disagreement handed back too early.

Round-2 proposals (`fable_round2/`, `neon_round2/`, combinations in `claude_round2/replay_mix.py`):

| Variant | Fights >= 40 | Fights < 40 | Lost >= 40 s (hands-off) | Lost < 40 s (hands-off) |
|---|---|---|---|---|
| Rules 1-3 | 171 | 302 | - | - |
| fable: rule 4a at all speeds | 68 | 73 | 187 (102) | 410 (195) |
| neon: agreement gate >= 40 (deadlocks a released wheel) + active hand | 57 | 228 | 136 (55) | 63 (20) |
| Rule 4 with the full 1 s hold at >= 40 (first shipped) | 69 | 229 | 177 (97) | 73 (26) |
| **Shipped rule 4 (0.5 s at >= 40, neon's active hand < 40)** | **99** | **228** | **76 (33)** | **64 (21)** |

The agreement rule below 40 kph cost 7.5% of city lateral (3.5% hands-off, waits up to 7.5 s): 3 deg is model jitter
there. Rule 4 only lengthens holds (mid-corner re-grabs stay 0; at corners the hand-back is later in 38%, p90 +1.25 s).
The < 40 kph fights are not classified yet. Lane change nudge inversion: fixed by rule 5.

## Authority byte (open, needs a drive)

Rounds 3 (`fable_round3/`, `neon_round3/`): STEER_CMD byte 22 (`EPS_LKAS_ANGLE_CFG`) is a 0-100 ramp, 0x81 = 0 to
0xE5 = 100; the camera ramps it +4/frame in (0.5 s) and -6/frame out (0.33 s) (routes 1d4 12:18, 1c8 33:34); we step it.
Every other unmodeled STEER_CMD byte is static; the EPS never yields by itself (A_RX = 1 in 100% of held frames up to
|torque| 253) and reports no torque/authority. The panda does not check byte 22. Unknown: whether an intermediate value
softens the EPS (Nissan / VW MEB style authority) or is only a start-up ramp; the camera never holds one > 1 frame.
A parking-lot test protocol is in both READMEs.

Shipped (2026-12-01): the OEM entry ramp itself, the only intermediate values the EPS has been seen to accept. The request
starts at 0x81 and stays there until the EPS reports it obeys (A_RX = 1; the camera waited 4 frames on route 1d4--12),
then +4 per 20 ms frame to 0xE5 (0.5 s); idle drops straight to 0x81 as before (`gwmcan.MK4_STEER_CFG_*`, carcontroller).

Measuring it (no extra logging, the byte is in sendcan): `uv run python _routes/_scripts/lat_latch/cfg_stiffness.py
<drives before and after>` (from ~/code/opendbc). Stiffness = |torque| / |wheel - command| with the driver pushing
against the command and A_RX = 1, per time-since-hand-back bin. It must be compared bin by bin, ramp drives against
constant-0xE5 drives: right after any hand-back the EPS is still settling and reads soft even at 100% (Neon review).
Baseline (routes 201/202, constant 0xE5), p50 torque units per deg: 0-0.1 s 30, 0.1-0.2 s 26, 0.2-0.3 s 34, 0.3-0.4 s 32,
0.4-0.5 s 39, 0.5-1 s 43, > 1 s 73 (~450-650 samples per early bin). Clearly lower early bins on ramp drives = the byte
scales authority (then: Nissan / VW MEB style, scale it with driver torque instead of the on/off latch); same = start-up
ramp only. Expect ~300 hand-backs/h, enough in 1-2 drives.

Risk if it does scale authority: for 0.5 s after each hand-back openpilot steers with reduced authority; in a highway
curve handed back near 30 deg the wheel may unwind a little before the ramp completes (Neon: ~0.1-0.25 m). The OEM LKA
does the same on every intervention; watch for it on the drive.

## Known costs and risks

- While the latch leaves the wheel idle the cluster LKAS icon stays on (it follows CC.latActive) and nothing tells the
  driver the wheel is free. With rule 3 that can last until the wheel is back near center. A false trip (a one-frame
  kick over 170 while openpilot steers hands-off, e.g. a kerb mid-roundabout) would free the wheel there: in 3.2 h of
  openpilot steering, 4 trips went straight from rest to > 170 and all 4 were sustained pushes, no isolated spike
  (`claude_round2/spikes.py`). Not mitigated; revisit if one shows up.
- Rule 4a keeps 0.5 s of hold (was the full 1 s: the wheel stayed free ~1 s after a highway correction ended, 97 s
  hands-off at >= 40 kph in the replay; 0.5 s: 99 fights / 33 s; 0.3 s: 112 / 17 s; Fable review, driver's choice).
- Lane change assist can start while the latch holds the wheel (DesireHelper sees CC.latActive); the hand-back is bumpless.
- The authority ramp starts only once A_RX = 1 and then never stalls (an A_RX dip mid-ramp keeps ramping).

- After taking over in a long bend or a roundabout, openpilot only steers again once the wheel is back under 30 deg.
- `steerSaturated` ("Turn Exceeds Steering Limit"): controlsd still sees `latActive` while the latch holds the wheel
  idle. latcontrol_angle flags saturation after `steerLimitTimer` (1.0 s) of an angle error worth >= 0.6 m/s^2
  (`GWM_SATURATION_LAT_ACCEL`); selfdrived then shows the visual alert (no sound on MK4, no disengage) if 2 s passed
  without `steeringPressed` (155 on / 120 off) and the desired lateral accel is > 1 m/s^2 and undershot by > 1.2x.
- Hand-back in a brisk highway curve (pre-existing, any engage does it): `apply_steer_angle_limits_vm` caps the command
  at 3 m/s^2 (16 deg of wheel at 100 kph), so a hand-back with the wheel between that and 30 deg starts above the cap;
  the panda rejects the first frames until the command walks down to the wheel. Narrower than with the old latch,
  which handed back at any angle.

## Logging and validation

`gwmLatState.reason` (card.py) tells why steering is held off: `driverOverride` (within the hold), `wheelReturning`
(hold over, waiting for the wheel back near center), besides `epsNotObeying` / `standstill` / `inactive`.

After a drive, check: remaining request rising edges with |wheel| > 30 deg; time in `wheelReturning` on straights;
`steerSaturated` and `steerFaultTemporary` events during held-off frames; the driver's count of locks.

## Re-tuning

Tools (local, not in git): `~/code/opendbc/_routes/_scripts/lat_latch/`; per-drive frame cache
`~/code/opendbc/_routes/_cache/lat_latch/*.npy` (columns in its README.md) plus the commanded angle, blinkers and
lane-change state per segment in `fable_highway/seg/*.npz`. Run from the worktree's opendbc so the replay uses the code
under test:

    cd ~/code/openpilot.worktrees/mk4-icc/opendbc_repo
    uv run --frozen python ~/code/opendbc/_routes/_scripts/lat_latch/claude_round2/check_module_A.py   # shipped module vs harness + metrics
    uv run --frozen python ~/code/opendbc/_routes/_scripts/lat_latch/claude_round2/replay_mix.py mix   # variants side by side

New drives: extract them into the cache with `latch_replay.py <route_prefix>...` (from `~/code/opendbc`, one `.npy`
per drive) and the segment extracts with `fable_highway/extract.py` (see its README), then rerun the two above.
`latch_replay2.py` / `hwy.py` predate rule 4 (no commanded angle in the `.npy`): they run it with the command equal to
the wheel, i.e. without rule 4a.

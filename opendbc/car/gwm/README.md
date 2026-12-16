# GWM / Haval — openpilot port notes

Community port work for **GWM (Great Wall)** vehicles, with focus on the **2026 Haval H6 PHEV (MK4)** for openpilot on **comma four**.

| Item | Value |
|------|--------|
| **Primary target** | `GWM_HAVAL_H6_MK4` (Haval H6 PHEV ~2024–2026) |
| **Branch (opendbc)** | `mk4-haval-phev-2026` (base) · `mk4-scc-v` (SCC-V + MADS-lite) |
| **Fork** | [elmarculino/opendbc](https://github.com/elmarculino/opendbc) (based on nGoline / community GWM work) |
| **openpilot fork** | [elmarculino/openpilot](https://github.com/elmarculino/openpilot) branch `mk4-haval-phev-2026` (submodule → this opendbc) |
| **Device** | comma four · openpilot ~0.11.1 |
| **Last major doc update** | 2026-09-21 (SCC-V + MADS-lite review) |

---

## Support level (MK4)

| Capability | Status | Notes |
|------------|--------|--------|
| Fingerprint / car ID | **Working** | Force fingerprint + CAN fingerprints; FW optional |
| Lateral (angle) | **Working** | `SteerControlType.angle`, panda `ANGLE_CONTROL` |
| Longitudinal (alpha) | **Working** | `openpilotLongitudinalControl`, `pcmCruise=False` (OP_CRUISE) |
| Engage | **Working** | Gear stalk DOWN to the detent, gated on gear D + motion: brake up = steering + ACC, brake down = steering only |
| Set-speed (OP) | **Working** | Wheel scroll ±5 km/h (synthetic long-press) |
| Set-speed on OEM cluster | **In progress** | Camera `0x2AB` passed through untouched (MAC); UP clicks on `0x254` make the camera follow a gas-pedal raise |
| Regen on brake (PHEV) | **Working** | Light hysteresis on regen enable bits only |
| Safety tests | **Passing** | GWM suite, 100% line coverage, mutation-tested |

**Not stock comma-supported.** Treat as alpha community port: always supervise.

---

## Architecture (MK4)

```
Engage:     GEAR_STALK position 0x5A, the DOWN detent (brake up = lat + ACC, brake down = lat) → panda OP_CRUISE arm
Off:        any stalk UP (0xA1 cancel at the detent, GEAR_STALK STALK_UP for a light tap), in carstate and panda
Lateral:    STEER_CMD angle (14-bit) @ main; idle pair 0x1F/0x81 whenever not steering; EPS keepalive 0x147 @ camera
Long:       ACC_CMD (0x143) gas/brake + BRAKE_GAS_STATE for PHEV regen; brake ends ACC until the next detent
Cluster:    camera ACC (0x2AB) re-TXed untouched while engaged (MAC); set-speed UP clicks (0x254) after a gas raise
HUD lat:    LATERAL_STATE (0x23D) LKAS when latActive
Distance:   wheel follow buttons move the camera's dash; the personality follows the dash (needs OP long)
```

| Flag | Meaning |
|------|---------|
| `GwmSafetyFlags.OP_CRUISE` | Arm on the gear stalk DOWN detent (0xC7 byte 0x5A), not the MK3 msg 161 path |
| `GwmSafetyFlags.ANGLE_CONTROL` | Angle command checks (VM) |
| `GwmSafetyFlags.LONG_CONTROL` | Longitudinal TX allowed |

---

## Recent updates (2026-07)

### Lateral
- `steerActuatorDelay` **0.15 → 0.20 → 0.28 s** + speed-scaled angle rate (0.6@≤25 → 1.0@≥45 kph) for low-speed hunt (routes 70/72/73).
- `MAX_ANGLE_RATE` **2.0 → 1.0** °/20 ms (100 → **50 °/s** low-speed backstop).  
  - *Note:* Tesla uses **5.0** as comfort/fault backstop; **1.0 is more damped**. If tight low-speed turns feel soft, raise rate toward **1.5–2.0** *before* changing delay (isolate knobs).
- `steerTempUnavailable` gated on real wheel divergence + EPS not obeying (not raw EPS fault bit).
- `MK4_ANGLE_ERROR_MAX` / not-obeying clip to reduce command windup vs EPS lag.
- Hands-on keepalive (spoofed torque on 0x147 → camera) to avoid OEM hands-off limp.
- Debounced lateral override (`OVERRIDE_TORQUE` 130 / instant 170) separate from shared `steeringPressed`.
- MK4 `steeringPressed` **hysteresis** ON **155** / OFF **120** (was 140/100) — hands-off EPS peaks still hit ~140 in curves (routes 70/72/73).
- MK4 `cruiseState.available` = in **Drive** and not acc-faulted (not only after stalk). Brake no longer clears main_on (cancel only) — cuts wrongCarMode flood.

### Longitudinal / cruise (openpilot + opendbc)
- OP_CRUISE: set-speed owned by openpilot (`pcmCruise=False`).
- Engage set-speed: **max(vEgo, 30 kph)** (the camera's floor) for GWM always (not stock 40 chill / **105 experimental** floor).
- Preserve set-speed across `available=False` (out of D and back).
- Stricter engage init so `vCruise` does not stay **255**.
- Regen: light hysteresis **ON ≤ −0.08**, **OFF ≥ +0.05** m/s² on **BRAKE_GAS_STATE only** (does not hold `BRAKE_OR_GAS_REQ` — that faulted OEM ACC).
- Removed dead `regen_level` / unused `REGEN_CONFIG` read.

### OEM cluster set-speed / Vmax + ICC icons
> **Superseded (2026-11):** every 0x2AB ends in a freshness counter + MAC we cannot recompute, so while engaged the
> camera frame is now re-TXed untouched (`create_acc_cluster_mk4`); disengaged, only the follow dashes are cleared
> (plus the cancel demote and exit-chime masks). The cluster shows the camera's own set speed (b22). The edits below
> are removed; kept for history.

- Re-TX camera ACC **0x2AB** @ **10 Hz** (match OEM rate) with:
  - `ACC_SPEED_SELECTION` = openpilot set-speed (latched while engaged).
  - While OP enabled, force **stock activated chrome** on the frame (not only the state nibble):
    - `b18 = 0x1a` (CRUISE_STATE_2=activated **plus** constant `0x02` seen on every OEM eng frame)
    - `b21` low 3 bits = follow-distance wire value **1..4**; the cluster shows only **3 dashes** (never 0 = OEM “disabled” / no ICC)
    - `b21 |= 0x20` (bit set on all stock ACC-UI frames)
    - `b17 |= 0x80` (common on stock activated frames for Vmax chrome)
  - Follow dashes latched from personality; default **3** if HUD bars not ready yet.
  - Fallback set from vEgo (floor 20) if first-engage still unset for a frame.
- Panda safety: **0x2AB** on long TX list with `check_relay` (firmware rebuild + flash required once).
- **Packer zeroing (2026-07-29):** `ACC_CMD`/`LATERAL_STATE` packer rebuilds wiped camera bytes 0–7 and 32–63 / most of HUD (route 20 eng). MK4 now re-TX **raw camera shell** for ACC_CMD (overlay control block 8–31) and HUD (patch LKAS only). Re-test cluster icons after deploy.

### Fingerprint / bring-up
- `FINGERPRINTS` CAN map + force fingerprint / skip FW query in openpilot launch env for reliable ID after wipe.
- Calibration validated on-road (yaw ~0.3° after mount alignment).

### openpilot-side (fork)
- Branch `mk4-haval-phev-2026` with opendbc submodule bumps matching the above.
- Device deploy verified through commit `01c8c74` (opendbc `6dac3945`) for cluster icon work.

---

## Tuning snapshot (MK4)

| Parameter | Value | Role |
|-----------|--------|------|
| `steerActuatorDelay` | 0.28 s | Planner lag estimate (was 0.20; hunt damp) |
| `MAX_ANGLE_RATE` | 1.0 °/20 ms | High-speed ceiling |
| `MK4_ANGLE_RATE_*` | 0.6→1.0 @ 25–45 kph | Extra low-speed rate after VM limits |
| `MAX_LATERAL_ACCEL` | 3.0 m/s² | ISO-ish comfort |
| `MAX_LATERAL_JERK` | 2.5 m/s³ | Smoothing |
| `MK4_ANGLE_ERROR_MAX` | 4.0 ° | Cmd vs wheel windup limit |
| `MK4_REGEN_ON/OFF` | −0.08 / +0.05 m/s² | Regen enable hysteresis |
| Cruise init floor (GWM) | 30 kph | the camera's floor, vs stock helper 40 |

**Compared to official angle cars:** delay is in-family (Ford ~0.2); angle rate backstop is **stricter** than Tesla (5.0). Architecture (OP-long, HUD set-speed, hysteresis) matches stock port patterns.

---

## Pending

| Item | Priority | Notes |
|------|----------|--------|
| **Cluster Vmax + ICC icons** | Fixed (code) | Root cause (route 57, 4137 frames): ACC_CMD b23 counter DEAD — 64-bit `BYPASSME_2` (b16–23, CRC@16+counter@23) truncated by float64 in the parser. Fix: preserve raw b16–23. Road-validate. |
| **Lateral “soquinhos” in light curves** | Fixed (code) | Root cause: carcontroller override latch false-tripping on hands-off EPS reaction torque (routes 56/57: 21 trips, tq 100–134, press=False). Latch now 130/170/10 (route 1f sim: 0 false, real grabs kept). Road-validate. |
| **Engage without steering feel** | Understood | The “latActive False 14%” windows are all ~1 kph stops: standstill gate with `steerAtStandstill=False`. Expected behavior, not a defect. |
| **OEM dual-beep on brake cancel** | Fixed (code) | Beep = 2 cluster transitions (`0x1a→0x0a→0x12`). Old demote never hit the wire (only patched while enabled). New: ~2 s post-cancel grace masks `0x0a`, lands 0x12 direct. Road-validate. |
| **Engage set 105 kph** | Done (code) | Experimental mode used `V_CRUISE_INITIAL_EXPERIMENTAL_MODE=105` as floor; GWM now always uses vEgo with a 30 kph floor. |
| **Low-speed steer hunt** | In test | Delay 0.28 + rate 0.6→1.0 @25–45 kph (routes 70/72/73). Validate crawl + parking turns. |
| **Highway / >60 km/h validation** | Medium | Limited urban-only routes so far (max ~50 km/h in analyzed drives). |
| **Fingerprint without force env** | Low | Prefer pure CAN/FW ID after more routes. |
| **Upstream / nGoline PR** | Low | Branch is ahead of nGoline; not merged to commaai. |
| **OEM Haval voice on gas** | N/A (car) | Native ADAS TTS; mute in **car** settings, not openpilot. |

---

## Potential improvements

### Lateral
1. Raise `MAX_ANGLE_RATE` **1.0 → 1.5 → 2.0** if low-speed corners feel rate-limited (one knob at a time).
2. Optional further `steerActuatorDelay` tweak only after rate is settled.
3. Review `MK4_ANGLE_ERROR_MAX` (4°) if EPS tracking improves.
4. Reduce unnecessary `steerOverride` if drivers rest a hand (threshold narrative already documented in code).

### Longitudinal / cluster
1. If Vmax icon still intermittent: reverse-engineer remaining ACC/HUD chrome bits (`BYPASSME_CRUISE` / other 0x2AB fields) beyond `CRUISE_STATE_2`.
2. A/B: disable 0x2AB re-TX once to compare OEM frozen chrome vs OP path.
3. Optional Honda-style hysteresis on brake **command** if long still chatters (regen hyst already in place).
4. Gas+SET to raise set to vEgo already works in stock helper; document for drivers.

### Product / UX
1. Experimental Mode for **traffic lights / stop signs** (e2e long); requires OP long (already on).
2. Lane change: stock needs **blinker + ~≥32 km/h** — no extra toggle.
3. sunnypilot-style camera offset. MADS-lite and SCC-V now exist on branch `mk4-scc-v` -- see **SCC-V + MADS-lite** below.

### Port hygiene
1. Keep safety tests green on every TX/safety change; reflash panda when `gwm.h` TX list changes.
2. Do not thrash dual lat knobs in one commit without road A/B.
3. Ignore local `_routes/` logs in git (analysis only).

---

## SCC-V + MADS-lite — post-validation review

Landed on openpilot fork branch `mk4-scc-v` (opendbc submodule branch `mk4-scc-v`).
Feature toggle `SmartCruiseControlVision` now defaults **off**.

**Nothing below is road-validated.** PR #2's test plan is 100% unchecked, so the
blocker table comes first — the calibration items are unanswerable without route
data, and the convention items are not worth churn before the behavior is known
good.

Architecture verdict (2026-09-21 review): sound. MADS reuses upstream's
`State.overriding` / `ET.OVERRIDE_LONGITUDINAL` rather than inventing a state, so
`state.py` is untouched; the brake-drops-long invariant is enforced in panda C
(`gwm_tx_hook`, with `test_brake_keeps_controls`), not only in Python; the panda
fork carries exactly one commit and it is build glue, no safety logic. SCC-V is
structurally unable to speed the car up — `v_cruise = min(...)` plus
`min(candidates, key=a_target)` in the planner, so its `leaving` `+0.5` always
loses to whichever source wants less. The only reachable failure direction is
braking when it should not.

### 0. Blocker — on-car validation

| Check | Expect |
|-------|--------|
| Brake/regen with ACC live | ACC drops, LKAS holds. A 1–2 frame TX rejection burst on every brake application is benign and documented in `gwm.h` — confirm it stays 1–2 frames and does not escalate to a panda fault |
| Gentle DOWN vs detent | gentle = nothing; detent = both (steering only with the brake down) |
| Stalk UP | cancels both, from either state |
| ACC enable while braking | lands `State.overriding`, never `State.enabled` (`mads_h6.py:49`) |
| `selfdrived` killed while engaged | heartbeat timeout disarms |
| SCC-V in real curves >20 km/h | decel is felt, and `entering → turning → leaving` in the route matches actual lateral accel |

### 1. Calibration (needs route data)

| # | Item | Why |
|---|------|-----|
| 1 | `_A_LAT_REG_MAX = 2.0` vs upstream `_A_TOTAL_MAX_V = [1.7, 3.2]` @ `[20, 40]` m/s | Two uncoordinated curve models. At 72 km/h SCC-V targets 2.0 m/s² lateral while `get_cruise_accel`'s friction circle budgets 1.7 m/s² *total*. Either drive SCC-V off the same interp or document the split deliberately |
| 2 | Entry/exit thresholds `1.3 / 1.6 / 1.3 / 1.1` | Inherited from sunnypilot, untuned for a tall PHEV SUV. This port already limits the angle path at `MAX_LATERAL_ACCEL = 3.0`; SCC-V starts braking at 1.3, so the two can fight |
| 3 | 97th percentile over the **whole** model horizon, unweighted | A curve 8 s out weighs the same as one 2 s out. The only time-awareness in the module is `× _NO_OVERSHOOT_TIME_HORIZON = 4.0`. Consider weighting by time-to-reach, or truncating the horizon |
| 4 | `entering → turning` handoff is discontinuous | `entering` interpolates on `max_pred_lat_acc` (−0.2 → −1.0 over 1.3 → 3.0); `turning` interpolates on `current_lat_acc` (+0.5 → −0.4 over 1.5 → 3.0). At the transition the command can step from ≈−1.0 to ≈+0.4. Look for the jerk in a route before deciding whether the downstream jerk limit absorbs it |
| 5 | No rate limit on SCC-V's own `a_target` | Relies entirely on downstream jerk limiting; see #4 |

### 2. Observability (do before tuning — #1 is unmeasurable without it)

All three are done; a route now carries everything #1–#5 need. Fork fields live on the reserved `custom.capnp` slots (`sccvState`, `madsState`), not as new ordinals inside upstream structs — PR #2 review, after `037b5794af` had to drop a duplicate `lateralManeuverPlan` following the 0.11.2 cereal merge.

| # | Item | Notes |
|---|------|-------|
| 6 | **DONE** — SCC-V accel now reports `LongitudinalPlanSource.turnSpeed` | `turnSpeed @5` appended to the enum in `log.capnp`; `longitudinal_planner.py` labels the SCC-V candidate with it. Only consumer of the field is `tools/replay/ui.py`, which `str()`s it, so nothing else had to change. Appended, never renumbered — an existing ordinal would silently remap old routes. This one has to stay in `log.capnp`: it is a value of an upstream field, not a fork field |
| 7 | **DONE** — the override cause is logged separately | The event stays `gasPressedOverride`: it carries the right `ET.OVERRIDE_LONGITUDINAL` and an empty `AlertSize.none` alert, and a dedicated one would burn a scarce `EventName` ordinal upstream reuses. `madsState.overrideSource` names the real cause — `brake` (brake/regen dropped ACC), `lateralOnly` (the steering-only gesture, with the brake up again by then), or `none`. Cleared as soon as the override ends so a stale cause cannot sit in the log for the rest of the drive. `H6Mads` holds the source as plain strings so it stays importable without cereal; `test_override_source_matches_the_log_schema` pins them, order included, against the capnp enum |
| 8 | **DONE** — SCC-V state machine is published | `sccvState` (`state`, `currentLatAcc`, `maxPredLatAcc`, `vTarget`, `aTarget`), on `custom.capnp`'s first reserved slot, sent by plannerd next to `longitudinalPlan`. Every cycle including while disabled: a gap in the trace would be ambiguous between "feature off" and "plannerd stalled". `publish()` assigns `VisionState(...).name` into the capnp enum, so a state added to the Python `IntEnum` without a matching enumerant would raise in plannerd mid-drive — `test_every_vision_state_is_loggable` guards that coupling |

### 3. Layering / conventions

| # | Item | Notes |
|---|------|-------|
| 9 | `Params()` read inside `SmartCruiseControlVision.__init__`, polled every 3 s in `plannerd` | Breaks the params → `selfdrived` → cereal convention (cf. `sm['selfdriveState'].experimentalMode`). Move the toggle onto `selfdriveState` |
| 10 | `mads_h6.py` is named after a car | Upstream names modules by function. Rename to `mads.py` |
| 11 | Gate is `CP.brand == 'gwm' and not CP.pcmCruise` (`mads_h6.py:15`) | A brand string test. Replace with a `GWMFlags.MADS_LITE` bit in `values.py`, matching how other brands gate behavior — otherwise a future GWM with OP cruise silently inherits MADS |
| 12 | Toggle default | Now `"0"` in `params_keys.h`. Revisit only after §0 passes |

### 4. Reproducibility

| # | Item | Notes |
|---|------|-------|
| 13 | `.gitmodules` points panda at `elmarculino/panda` **with `branch = mk4-scc-v`** | The recorded SHA pins the build, but the `branch =` line means `git submodule update --remote` picks up whatever that branch has moved to. Firmware identity is not cosmetic here: `pandad` reflashes on signature mismatch at boot. The fork's only delta is `6e6ab257 fix: call safety_tick() without args for current opendbc safety.h` — so the options are upstream that one-liner, drop the `branch =` line and keep the SHA pin, or fold the shim into this repo |

### 5. Route 000000fd--3227e9ca98 — first on-car attempt (FAILED, root-caused)

openpilot engaged exactly once, for 1.4 s at t=148.9 (36.3 km/h, drive), with the panda at
`controls_allowed = 0` the whole time: every actuator TX was rejected, the car received nothing,
`ACC.CRUISE_STATE_2` fell to 0 and threw *Cruise Fault: Restart the Car*.

Cause: under `OP_CRUISE`, cancel was the only thing clearing `acc_main_on`, but `controls_allowed`
also drops on heartbeat-engaged mismatch (openpilot declining the gesture at standstill or in
reverse), rx check failure, or relay malfunction. The flag stayed latched true and
`pcm_cruise_check()` only arms on a rising edge, so every later press was ignored. Evidence: 6 stalk
DOWN edges (18.2, 148.9, 497.1, 524.9, 547.2, 573.0), 3 cancel edges (492.8, 505.1, 541.7), and the
panda armed on exactly the 4 presses that followed either boot or a cancel — 6/6 match. Fixed in
`gwm.h` by dropping the stale latch while controls are off; re-arming still needs a fresh DOWN edge.

MADS-lite itself is still **unexercised**: `ButtonType.lkas` was never emitted in the route — all 6
presses carried `further=True`, so the gentle-DOWN gesture was never performed. §0 stands. (The gentle gesture has since
been removed: steering only is the detent with the brake down.)

### 6. Comparison against sunnypilot's MADS (the reference implementation)

MADS originates in [sunnypilot](https://github.com/sunnypilot/sunnypilot) (2021–, MIT) and is the
only widely-driven implementation; FrogPilot's "Always On Lateral" is a later reimplementation of the
same idea. sunnypilot's lives in `openpilot/sunnypilot/mads/{mads,state,helpers}.py` plus
`opendbc/safety/sunnypilot/{mads,mads_declarations}.h`, wired into 7 brands
(chrysler, ford, honda, hyundai, hyundai_canfd, subaru, tesla). So the *feature* follows a known,
heavily tested pattern — our *implementation* is a much thinner brand-local reduction of it.

| # | Divergence | Reference | Ours | Priority |
|---|------------|-----------|------|----------|
| 14 | No separate panda-side lateral arming | `controls_allowed_lateral` is its own global with its own heartbeat (`heartbeat_engaged_mads`, 3-mismatch timeout) and its own disengage-reason bitmask | One `controls_allowed` for both axes; brake made non-disarming via `disengage_on_brake = false`, with `gwm_tx_hook` rejecting active long from a brake until the next detent (`gwm_long_blocked`, 2026-11) | Medium — same observable behavior, but the long block is a per-message check instead of a property of the arming state |
| 15 | Lateral controls-mismatch threshold | `ModularAssistiveDrivingSystem.data_sample()` counts `not ps.controlsAllowedLateral` while active and raises `controlsMismatchLateral` after 200 samples (2 s) | **DONE.** `H6Mads.data_sample()` counts frames where no non-silent panda allows controls while MADS is engaged and trips at 50 (0.5 s), feeding the existing `EventName.controlsMismatch`. Correction to the first draft of this row: selfdrived was never blind to this — it already raises `controlsMismatch` at `mismatch_counter >= 200`. §5 was silent because the engage lasted 1.4 s (140 frames), not because the check was missing. MADS-lite arms the panda off a gesture the panda edge-detects itself, so the layers can disagree from frame one and 2 s is too slow; 0.5 s clears the 10 Hz `pandaStates` socket skew with margin | done |
| 16 | No `ALTERNATIVE_EXPERIENCE` flag; brake mode hardcoded | `ALT_EXP_ENABLE_MADS` (1024) + `MADS_DISENGAGE_LATERAL_ON_BRAKE` (2048) / `MADS_PAUSE_LATERAL_ON_BRAKE` (4096); three driver-selectable modes | `CP.brand == 'gwm' and not CP.pcmCruise`, fixed at REMAIN_ACTIVE | Low — same as item 11, but note the flag route is the portable one |
| 17 | Latched `acc_main_on` vs explicit edge tracking | Never latches a "main on" bool: `BinaryStateTracking` records rising/falling edges of acc_main / MADS button / `op_controls_allowed`, re-requests on a rising edge, and `mads_exit_controls()` always clears the pending request. It even enumerates `MADS_DISENGAGE_REASON_HEARTBEAT_ENGAGED_MISMATCH` — our exact bug | MK4 op-cruise: no latch; every fresh 0xC7 detent edge calls `enter_controls()`, any UP or 0xA1 cancel `exit_controls()` (MK3 keeps the `acc_main_on` latch + `pcm_cruise_check()`) | Medium — the fix closes the hole; adopting the edge-tracking shape would make it structural |
| 18 | No MADS state in cereal | Dedicated `custom.ModularAssistiveDrivingSystem` struct and its own state machine with a real `State.paused` | reuses upstream `State.overriding` + `ET.OVERRIDE_LONGITUDINAL` | Low — the reuse is the right call for a minimal port, but it is why MADS state is invisible in logs (cf. item 8) |
| 19 | Test coverage | ~35 shared cases in `opendbc/safety/tests/mads_common.py`, run against all 7 brands | 9 cases in `TestGwmOpCruiseSafety`, plus the brake-latch / MK4-gas cases in `TestGwmMk4AngleSafety` | Medium — the reference suite's brake-pressed-engage, heartbeat-threshold and lateral/longitudinal-split cases have no counterpart here |

---

## Driver quick reference

| Action | Control |
|--------|---------|
| Engage steering + ACC | Gear stalk **DOWN** to the detent (in D, moving, foot off the brake) |
| Engage steering only | The same detent with the brake down |
| Off | Gear stalk **UP** (any) |
| Brake | Ends ACC, keeps steering; the detent brings ACC back |
| Set-speed ± | Wheel scroll (±5 km/h) |
| Personality / follow style | Distance buttons → **relaxed / standard / aggressive** |
| Gas pedal | Longitudinal override (OEM may still announce) |
| Lane change | Blinker + speed ≳ 32 km/h |
| Traffic lights | **Experimental Mode** ON + OP long |

---

## Key files

| Path | Role |
|------|------|
| `opendbc/car/gwm/interface.py` | Params, delay, OP_CRUISE / angle flags, steerTemp logic |
| `opendbc/car/gwm/carstate.py` | Buttons, cruise available, angle, gas |
| `opendbc/car/gwm/carcontroller.py` | Angle cmd, long, regen hyst, ACC cluster re-TX |
| `opendbc/car/gwm/gwmcan.py` | CAN builders (`create_acc_cluster_mk4`, steer, long, HUD) |
| `opendbc/car/gwm/values.py` | Angle limits, error max, flags |
| `opendbc/car/gwm/fingerprints.py` | CAN + FW fingerprints |
| `opendbc/safety/modes/gwm.h` | Panda safety / TX list (0x2AB long) |
| openpilot `selfdrive/car/gwm_cruise.py` | GWM init floor 30, set speed kept out of D, no 255 on engage |

---

## Related openpilot settings

| Goal | Setting |
|------|---------|
| Stop for red lights / stop signs | **Experimental Mode** (needs OP long) |
| Lane change | Engaged + **turn signal** + ≳20 mph — no extra toggle |
| Gas does not fully disengage | **Disengage on Accelerator** = OFF |

---

## Safety / legal

This is experimental software. The driver is always responsible. Do not rely on alpha longitudinal or experimental mode in dense urban traffic without readiness to take over immediately.

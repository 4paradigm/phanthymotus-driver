# S10 Pro · loco_relative_move validation

**Scope:** each hardware run identifies the image and any source overrides.
The combined runs used development containers, not unmodified PR images.
A successful build, TCP write or ACP HTTP response is not a motion result.

## 020 · 2026-12-31 · official image `release.261231.b454ed4` (`000a8c20`)

[Supervised Canvas report and evidence](https://github.com/4paradigm/phanthymotus-driver/pull/1059#issuecomment-8242751713):
20/20 translations and 20/21 turns completed; one deliberate cancellation is
separate. No independent external position or heading reference was used.

For the eight ±20° requests, the logs show seven settled turns with final
horizontal displacement 12.30–16.48 cm and peak radius 12.34–16.55 cm from
the turn start. Examples (ID prefixes, measured by continuous LIO):

| ID | Target | IMU / LIO (°) | Last radius (cm) | Peak radius (cm) | Outcome |
|---|---:|---:|---:|---:|---|
| `0dda57d2` | +20° | 17.54 / 17.69 | 16.48 | 16.48 | settled |
| `822133e4` | −20° | −19.53 / −19.66 | 14.75 | 14.91 | settled |
| `5f666d42` | +20° | 17.02 / 17.03 | 17.26 | 17.35 | `UNEXPECTED_MOTION`, not settled |

The 40 cm guard for confirmed full-mode turns up to 20° is a configured abort
threshold, not an observed radius, statistically derived bound or clearance
guarantee. Launch and restricted trials retain the 5 cm guard. For comparison,
the reported +90° turn ended 43.62 cm from its start (43.83 cm peak).

## 020 · 2026-12-30, China Standard Time

Supervised Web Canvas runs. Base image `release.261229.857abac` (PR #1059, `aaf39d53`) with local read-only overrides, **not** the unmodified release. The official PR head and local iterations are different. No external tape/protractor ground truth was recorded for these rows. Positions are estimates in the initial body frame from one continuous LIO stream, turn angles are accumulated IMU yaw checked against LIO. Positive X is forward, positive yaw is left. Rotation has no XY target.

### Iteration 19 · local container `b157c63f9e8f`

`device.py` SHA-256 `9632fac6fc9d00797304018683e0725a1841f1f874d6311758f9680b9c7a932e`; `relative_move.py` SHA-256 `f1a58b44289bbd118e2dbceab31e96821ee9d503514e38e8a0836004b72fd78d`. Full live mode, normal tier, translation trims disabled. Operator dispatched stand_up (standing_confirmed 15:41:09), prepare (navigation_ready 15:41:18), then the following actions, then stand_down (resting_confirmed 15:42:40). Times below are driver terminal logs; IDs are `s10_relative_` suffix prefixes.

| End | ID | Request | Observed X / Y (cm) | IMU (°) | Absolute task error | Terminal result |
|---|---|---|---|---:|---|---|
| 15:41:35 | e6333865 | +15° | +14.54 / +1.75 | +15.16 | 0.16° | target_settled |
| 15:41:42 | 34fdae5d | −15° | +12.20 / −3.13 | −14.29 | 0.71° | target_settled |
| 15:41:53 | 250d1e44 | +30° | +15.95 / +2.03 | +30.49 | 0.49° | target_settled |
| 15:41:59 | ab00bdcf | −30° | +14.53 / −11.86 | −29.49 | 0.51° | UNEXPECTED_MOTION, not settled |
| 15:42:05 | bed7ffd1 | −5° | +7.95 / −1.98 | −3.37 | 1.63° | UNEXPECTED_MOTION, not settled |
| 15:42:12 | 4bc82568 | −10° | +8.13 / −3.13 | −11.16 | 1.16° | target_settled |
| 15:42:21 | be5cf464 | +30 cm | +28.03 / −0.11 | +0.31 | 1.97 cm | target_settled |
| 15:42:28 | 76bbc5fc | −30 cm | −24.47 / +0.15 | +0.05 | 5.53 cm | FINAL_POSITION_ERROR |

Five of eight actions passed. The two interrupted angles are the **last valid observations**, not verified endpoints. The respective horizontal speeds 0.103 and 0.118 m/s triggered after zero. The −30° log was truncated after the primary results. For reverse travel zero was requested at −25.53 cm; peak reverse was −26.42 cm, rebound 1.96 cm. Do not use the 20 cm drift threshold as clearance: motion can continue after zero.

### Later revisions

- Iteration 20 (`06e9d6b8460d`): adjusted coast observation and reverse lead. Operator reported a turn problem and a low-battery refusal to lower. Network access was lost; no verified quantitative result. Offline replay is not a retest.
- Iteration 20 logs recovered after reboot: three slow turns (+90/+30/−30°) ended in `UNEXPECTED_MOTION` during launch, before dual heading confirmation. This is distinct from the radial limit below.

### Iteration 22 · local container `64e8f8180fad`

2026-12-30, 020, same official image with local overrides. Setup and lowering completed; this was not a low-battery test. All eight terminal results reported local zero write success. No external measurements. On interrupted turns these are **Driver observations at abort**, not the final physical pose. The optional raw stream previously reported one sample earlier on radial aborts.

| End | ID prefix | Tier | Target | Observed | Planar displacement (turn) or position error (move) | Result |
|---|---|---|---:|---:|---:|---|
| 17:33:56 | 10939a45 | normal | +90° | +44.41° | 20.03 cm | ROTATION_DRIFT |
| 17:34:07 | bf0e032b | normal | −90° | −54.06° | 20.74 cm | ROTATION_DRIFT |
| 17:34:18 | fa4f7eba | normal | −90° | −42.38° | 20.05 cm | ROTATION_DRIFT |
| 17:34:51 | 84868a72 | normal | +30 cm | +30.19 cm | 0.55 cm | target_settled |
| 17:35:18 | 55b91b22 | normal | −30 cm | −23.85 cm | 6.15 cm | FINAL_POSITION_ERROR |
| 17:35:36 | f09e0dd2 | normal | −10° | −8.55° | 9.02 cm | target_settled |
| 17:35:50 | 793004c4 | normal | −30° | −29.42° | 18.91 cm | target_settled |
| 17:37:00 | dfdbaa76 | slow | −30° | −23.71° | 20.18 cm | ROTATION_DRIFT |

Three of eight passed. Reverse zero at −25.35 cm, peak −26.07 cm, rebound 2.21 cm. The separate consumer received all eight actions, but is not required for control.

### Iteration 23 · `ead1e55af042`, 2026-12-30 CST

17:53–17:55: 1/8 passed. Slow +90° failed before launch and then on horizontal speed; slow −90° stopped at −51.46° and 40.43 cm displacement (`ROTATION_DRIFT`). Slow +40 cm stopped at +25.29 cm on two reverse reports. Slow −40 cm ended at −34.65 / −34.75 cm (`crawl_stall` then `FINAL_POSITION_ERROR`) with one additional pre-launch refusal. Normal −20° reached −19.80°. Exclude intervening runs on the old image after the Jetson reboot.

After restoring the same container at 18:06, 4/6 passed:

| End | ID prefix | Tier | Request | Observed | Outcome |
|---|---|---|---:|---:|---|
| 18:09:47 | 52a9ea60 | slow | +20° | +3.66° | UNEXPECTED_MOTION, 0.136 m/s at 404 ms |
| 18:10:02 | 6e8c8d1b | normal | +20° | +18.97° | target_settled |
| 18:10:20 | 2766aec6 | fast | +20° | +18.58° | target_settled |
| 18:10:52 | 4f955744 | fast | −40 cm | −36.35 cm | target_settled |
| 18:11:05 | eb00bdb8 | fast | −40 cm | −34.42 cm | FINAL_POSITION_ERROR |
| 18:11:28 | 7f7e009e | slow | −40 cm | −35.69 cm | target_settled |

The final result remained readable on `/s10_pro/state/motion_result` after lowering. Canvas opened the first port (events), not the second port (results). No external ground truth was collected.

### Iteration 24 · `caea0ddf7973`, 2026-12-30 CST

18:32–18:36, 6/14 passed; stand-up, preparation and lowering completed. Slow
+20° failed twice at 410/413 ms (0.104 m/s before confirmation) and once after
zero (0.138 m/s). Slow −20° and fast +20° passed; normal +20° timed out at
+18.80°. Normal −20 cm timed out at −13.87 cm and missed at −15.02 cm.
Normal −30 cm passed twice, normal −50 cm and fast −30 cm once each.
The 90° turns reached −89.80°/+90.62° but aborted after zero at radii
40.07/40.62 cm. Reverse rebound stayed ~1.4–2.4 cm. No external ground truth.

Retest the first-port result view and add: same-frame paired launch for slow,
zero-frame coast tolerance (0.14 m/s on the first frame), a 43 cm observation
radius once a large turn is already at target after zero, calibrated
`quiet_recovery` for the settling deadline, and a final-burst cap on short
reverse moves. A replay only checks the decision; verify the physical outcome,
radius and rebound against the external reference before acceptance.

### Iteration 25 · `2616dcde8fb8`, 2026-12-30 CST

19:15–19:26, 10/12 moves passed. Forward +50 cm reached +51.53 cm; +20 cm
reached +19.17/+18.92 cm. Reverse −100 cm reached −96.27 cm (3.73 cm error),
−40 cm reached −36.3…−37.6 cm, −20 cm reached −16.3 cm. Fast −40 cm
missed by 6.92 cm; another −100 cm lost continuous LIO. Of 19 turns, 5 passed:
slow +20° (17.54°), fast +20° three times and slow −10°. Slow −20° reached
−20.19° but timed out settling. Six turns crossed 40 cm during tracking
(68–90° at 40.0–41.8 cm). Three launches tripped speed/surge guards at <1 cm
on the trigger frame, and four post-zero pulses (0.101–0.144 m/s) aborted
with the headings in tolerance. All 31 motion IDs reported a zero write;
only 15 reported settled completion. Four setup/posture actions excluded.

### Iteration 26 · `c8f22c3588ad`, 2026-12-30 CST

Full-mode launch surge requires ≥3 cm displacement; verified post-zero
turns at target allow ≤0.18 m/s for ≤0.8 s within 8 cm of first zero.
The confirmed drift limit stays 40 cm up to 20°, then grows by 0.45 m/rad
of excess target (90° ≈0.95 m, 180° ≈1.66 m, 360° ≈3.07 m). These limits
are experimental, not validated safe travel. Admission keeps 0.008 m/s;
calibrated full-mode settling at target allows 0.012 m/s. Moves no longer
require a separate ±3° heading target. Retest small and large angles and the three
reverse tiers with external measurement before acceptance.

20:40–20:47: 14/19 movements completed and settled, 19/19 reported a final
zero write. Stand-up and two preparations also completed; 22/22 ACP HTTP
200 responses. IDs below omit `s10_relative_` and show the first seven hex
digits. Moves: target / measured X / planar error (cm). Turns: target / IMU /
LIO (degrees); last column before outcome is radial displacement, not error.
An aborted run's last observation is not a verified final pose.

| ID | Tier | Target | X or IMU | Error or LIO | Radius cm | Outcome |
|---|---|---:|---:|---:|---:|---|
| c42e952 | normal | +30 cm | 31.37 | 1.38 | — | completed |
| 66f5e97 | normal | −30 cm | −26.84 | 3.16 | — | completed |
| bc47850 | normal | +50 cm | 49.88 | 0.39 | — | completed |
| 9948764 | normal | −50 cm | −44.50 | 5.50 | — | FINAL_POSITION_ERROR |
| 3904273 | normal | −50 cm | −46.02 | 3.99 | — | completed |
| f706aee | fast | +40 cm | 39.08 | 1.01 | — | completed |
| fe61108 | fast | −40 cm | −35.77 | 4.23 | — | completed |
| a2c5443 | slow | +10° | 9.36 | 9.41 | 13.29 | completed |
| 44e3c2e | slow | −10° | −9.05 | −9.11 | 10.48 | completed |
| fb42ae5 | slow | +20° | 8.23 | 8.32 | 9.62 | FINAL_HEADING_ERROR |
| 202c628 | slow | +20° | 18.83 | 18.93 | 16.86 | completed |
| 47c6683 | slow | −20° | −19.50 | −19.56 | 15.62 | completed |
| bf25ae5 | fast | +20° | 23.23 | 22.79 | 13.07 | OVERSHOOT |
| faca370 | fast | −20° | −18.83 | −18.85 | 12.66 | UNEXPECTED_MOTION |
| 0c584bc | fast | +20° | 13.38 | 13.37 | 9.60 | FINAL_HEADING_ERROR |
| b20b47f | fast | −20° | −18.37 | −18.47 | 11.86 | completed |
| 1807217 | fast | +20° | 17.93 | 17.91 | 11.03 | completed |
| 7e94fd2 | normal | −30° | −30.20 | −30.29 | 16.98 | completed |
| 70dc936 | normal | +30° | 30.80 | 30.93 | 19.24 | completed |

### Iteration 27 · official `release.261231.548b0ab`, commit `a1a7df53`

020, 2026-12-31 10:13–10:21 CST, container `cebd340f362f`, site configuration
only, no source overrides. Stand-up, preparation and lowering completed.
21 ACP HTTP 200 responses. All 18 motions reported final zero writes;
17 last observations in tolerance, **14/18 completed and settled**. No
external reference included. Moves 9/9, mean planar error 0.36 cm forward,
3.40 cm reverse; maximum 3.72 cm. Turns 5/9 completed, 8/9 last angles in
tolerance. No observed rejection of the initial coast estimate in this run.

| Action ID prefix | Turn | Last IMU / LIO ° | Outcome |
|---|---|---|---|
| 06302e69 | slow +20° | 19.53 / 19.57 | UNEXPECTED_MOTION after zero |
| a40cb99c | slow −20° | −19.44 / −19.54 | completed |
| b8a376ae | fast +20° | 20.56 / 20.60 | UNEXPECTED_MOTION after zero |
| 44c7af5e | fast −20° | −19.05 / −19.08 | completed |
| aef4a869 | normal +30° | 5.70 / 5.70 | UNEXPECTED_MOTION during launch |
| 307a4aa8 | normal +30° | 30.94 / 31.10 | completed on retry |
| 4fcc7b26 | normal −30° | −29.90 / −30.07 | completed |
| 55fe8af3 | normal +45° | 43.82 / 43.92 | completed |
| d300f467 | normal −45° | −44.50 / −44.63 | NO_CONTINUOUS_LIO during settling |

### Iteration 28 · offline only

Recheck the three velocity guards with their next reports. A launch replay
cannot establish the result after a changed command. The old −45° log has
no stream rejection detail: transient expiry is a hypothesis, not a diagnosis.
Retest short turns before increasing the target. Preserve the failed attempts
and record `lagged_launch`, `counter_pulse`, `lio_problem` and `lio_waited`.

### Additional acceptance cases

Retest fb42ae5 and 0c584bc (zero at 7.68° and 12.72°): log initial coast
estimate, rejection flag, first-zero angle and measured coast. For 9948764
(zero at −45.89 cm, rebound 1.39 cm) compare downshift and effective credit.
Preserve failures including overshoot and protective stops. Simulations cannot
predict the final outcome of a changed command on hardware.

Following [Q5 #1050](https://github.com/4paradigm/phanthymotus-driver/pull/1050),
record action IDs and first-attempt results for ±45° and ±1 m where safe,
both directions of chassis ownership (`loco` vs relative), supervised
`stop_move` interruption, release and a separate subsequent command. Report
relative distance error alongside absolute error. Do not import Q5 wheel
calibration, mixed XY commands or its acceptance limits into this S10 test.

## Experimental combined move · 020 · 2026-12-31 12:12–12:15 CST

Container `ae2901d057f5`, official v28 base with read-only v29 review fixes
and experimental combined move overrides. Not a PR image acceptance run.
Normal tier. All seven translations settled, seven final zeros were written,
four combined actions completed. Errors are onboard estimates; `—` means no
turn began. Each retry is a separate observation, not a replacement.

| ID prefix | X cm / yaw ° | Waypoint error cm | Turn IMU / LIO ° | Outcome |
|---|---|---:|---|---|
| `066911bd` | +20 / +20 | 0.99 | +2.06 / +2.07 | `UNEXPECTED_MOTION` |
| `1e86c834` | +20 / −20 | 0.89 | −19.82 / −19.98 | completed |
| `e801c80c` | −30 / +30 | 3.95 | — | `NOT_STATIONARY` |
| `fb25fc4f` | −30 / +30 | 3.05 | +30.74 / +30.97 | completed |
| `369a02e2` | +30 / −45 | 1.69 | — | `NOT_STATIONARY` |
| `8bc525fa` | +30 / −45 | 1.25 | −44.03 / −44.31 | completed |
| `d0bad1b0` | −50 / +90 | 2.84 | +89.48 / +89.90 | completed |

The first launch reached 0.1252 m/s horizontal speed before yaw confirmation
(IMU +1.22°, LIO +0.12°); the 0.10 m/s guard stopped it. Last observed turn
displacement was 10.54 cm. Do not assume this was a false alarm. The other two
failures were at strict turn admission after settling. The subsequent local
revision waits at zero within the existing budget; no launch limit changed.
This run only exercised `stand_down` after preparation.

### Revised handoff · 020 · 2026-12-31 12:28–12:31 CST

Container `083d71bf3e9d`, `release.261231.b454ed4` with read-only `device.py`,
`relative_move.py`, `loco_servo.py` overrides and robot-local configuration
(`allow_move_rotate: true`). Not an unmodified Bot image. Normal tier, ID prefixes.

| ID | X cm / yaw ° | Measured X cm at stop | Planar error cm | Turn IMU / LIO ° | Turn displacement cm | Net X / Y cm |
|---|---|---:|---:|---|---:|---|
| `b2c773aa` | −50 / +30 | −46.41 | 3.63 | +30.70 / +30.79 | 21.11 | −26.43 / +6.31 |
| `cf19cb9c` | +30 / −45 | +28.17 | 1.96 | −43.88 / −44.04 | 27.74 | +53.45 / −12.12 |
| `d301d1d4` | +20 / +20 | +19.99 | 0.41 | +19.60 / +19.70 | 14.83 | +34.33 / +4.16 |
| `0dc22935` | +20 / −20 | +20.06 | 0.36 | −19.55 / −19.67 | 13.70 | +33.33 / −3.78 |

All four settled both legs and confirmed the final zero write. Neither
`turn_ready_waited` nor `handoff_waited` was exercised; those paths remain
simulation-only. Measurements are onboard estimates, not external ground truth.
`stand_up` → `stand_down` (`a886e701` → `d4c790fd`) completed without an intervening
`prepare`; then `stand_up`, `prepare`, the four moves and `stand_down` completed.
All nine IDs had HTTP 200 ACP responses. No fault injection on hardware.

## Final candidate acceptance checklist

Record the exact Bot image and source commit; operator, surface, clearances, independent body-centre and heading references, battery and control ownership. Check the vendor deadman and independent emergency stop before motion. Do not run while tethered, charging, sharing control or lacking safe stopping space. Stop on unexpected motion; never automatically retry. Use a separate preparation and a single supervised action at a time.

- [ ] Confirm Canvas actions, explicit confirmation, `stand_up` → `prepare` → fresh LIO/IMU. Check `stand_down` independently while stationary; do not deliberately discharge the robot.
- [ ] Both X directions, 30/50 cm; both yaw directions, 5/15/30/45/90/180° where safe. Record each tier, action ID, target, external and on-board observations, body drift, measured settling and ACP outcome. Report unsupported cases instead of extrapolating.
- [ ] Check stationary completion (move: planar error ≤5 cm; turn: both heading errors ≤3°), zero write results, measured coast/rebound and final physical stop. Failed or cancelled actions never count as passes.
- [ ] Verify chassis arbitration with loco, servo, navigation and charging; operator interrupt, explicit stop, subsequent owner release and no resumed command. Test feedback faults and failed zero writes in simulation first, not by disconnecting a moving robot.
- [ ] Check one ACP terminal outcome per accepted ID, no duplicate dispatch on double click. Compare optional report stream with the external reference; disconnecting the monitor must not affect control.

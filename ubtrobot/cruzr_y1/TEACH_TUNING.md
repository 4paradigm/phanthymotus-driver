# Y1 follow tuning notes

This file is for tuning the hand-guided follow path. It is not a user card
setting: the card has no settings window.

## Tuning file

Before starting a follow session, the card reads this optional file:

```text
/opt/phanthy-motus/data/cruzr_y1/teach/follow_settings.json
```

The file is a JSON object. Only the fields listed below are accepted. The
measured safety stops (jam hold/resume, prediction age, prediction movement,
maximum feedback gap) cannot be changed from this file, so a tuning file cannot
silently loosen them. The card reads the file again for each follow session, so
a new image is not needed for a parameter change.

Example:

```json
{
  "calm_factor": 0.75,
  "calm_recovery_s": 1.5,
  "push_nm": [1.2, 1.2, 0.4, 0.8, 0.4, 0.5, 0.5]
}
```

If the file is invalid, `start_trajectory` fails with
`follow_settings_invalid:<reason>` before the board session is started.

### Allowed fields

Per-joint values are arrays of 7 numbers, ordered shoulder pitch, shoulder
roll, shoulder yaw, elbow roll, elbow yaw, wrist roll, wrist pitch.

```text
push_nm
gain_up
gain_down
max_speed
rest_samples
rest_spread_nm
leash
max_lag
limit_margin
accel
decel
reversal_nm
reversal_s
calm_factor
calm_least
calm_recovery_s
```

`rest_samples` is a positive integer. `calm_factor` and `calm_least` are
between 0 and 1. Other values are non-negative and finite. Unknown names,
wrong array lengths and unsafe values are rejected.

## Current baseline

These are the checked-in defaults that a tuning session starts from:

```text
push_nm:       (1.2, 1.2, 0.5, 0.8, 0.4, 0.5, 0.5)
gain_up:       (2.5, 2.5, 4.0, 3.0, 4.0, 8.0, 8.0)
gain_down:     (2.5, 3.5, 4.0, 3.0, 4.0, 8.0, 8.0)
max_speed:     (10, 10, 10, 10, 10, 10, 8)
accel:         60.0
decel:         150.0
leash:         2.0
max_lag:       3.5
limit_margin:  3.0
reversal_nm:   0.8
reversal_s:    0.5
calm_factor:   0.5
calm_least:    0.05
calm_recovery_s: 3.0
rest_samples:  25
rest_spread_nm: 0.3
```

Fixed safety values for this tuning phase:

```text
hold_push_nm:               50.0
resume_push_nm:             20.0
max_prediction_age_s:       1.5
max_moved_since_prediction: (4.5, 4.5, 4.5, 4.5, 4.5, 3.0, 3.0)
max_gap_s:                  0.1
```

## Session log

Each follow session writes a JSONL log under:

```text
/opt/phanthy-motus/data/cruzr_y1/teach/follow_logs/
```

The successful `start_trajectory` result includes a relative `follow_log`
path. The first line is the board's `ready` event and carries the effective
settings that were actually used. Later lines are `follow`/`ended` events with
push, target, waiting, blocked and telemetry fields.

The log is written for diagnosis only; a log failure must not stop a physical
session.

## Tuning order

1. Baseline with no tuning file: small amplitude, whole arm, no Home/playback.
2. Vary only `calm_factor` / `calm_recovery_s` / `reversal_nm` and compare.
3. Tune rotation joints one at a time: shoulder yaw, elbow yaw, wrist roll,
   wrist pitch.
4. Tune `push_nm` and gains again after any change to the calm behavior.
5. Only after the feel is accepted, move to full-pose bias/friction work and
   the safety acceptance tests (Home speed, playback, 50/20 Nm jam).

Do not tune multiple axes at once; keep the previous settings file so every
session can be rolled back.

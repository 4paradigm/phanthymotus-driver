# M20 Pro battery level

This draft defines acceptance for one basic sensor card. Runtime changes, deployment, and device validation are pending.

## Current driver behavior

[main device.py](https://github.com/4paradigm/phanthymotus-driver/blob/e020ad992e84555aa9fa77913ba07fb434c0c265/deep_robotics/lynx_m20/device.py#L330-L367) exposes the native device status query, which includes battery information. Related open work includes [#847](https://github.com/4paradigm/phanthymotus-driver/pull/847), [#799](https://github.com/4paradigm/phanthymotus-driver/pull/799), [#729](https://github.com/4paradigm/phanthymotus-driver/pull/729).

## Scope

Expose verified per-slot battery state of charge as a read-only `battery` sensor with an explicit percent unit. Use the vendor battery stream or the confirmed native status contract. Keep a missing slot, valid 0%, and a stale reading distinguishable. Baseline the existing suggestions against the same device sample before selecting an implementation.

## Acceptance checks

- Compare displayed state of charge against the vendor readout using an actual populated slot.
- Replay missing slot, valid 0%, and malformed payload fixtures; confirm the card never reports an absent pack as an empty pack.
- Confirm the canvas receives successive readings and indicates unavailable data after the source stops.

## Implementation gate

Verify per-slot presence and state of charge against vendor evidence; a pack count, voltage, or the last cached reading cannot substitute for current state of charge.

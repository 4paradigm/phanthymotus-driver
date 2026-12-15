# M20 Pro Battery level readout

Adds a dedicated read-only `battery` stream from the vendor DDS message. Converts voltage, current and remaining capacity from the declared units, preserves 0% for an electrically present pack, and distinguishes slots without valid readings. Does not publish battery serials or infer a combined percentage.

## Remaining device validation

Verify both slots against the device display and confirm the installed firmware’s empty-slot behavior.

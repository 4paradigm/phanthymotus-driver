# M20 Pro Joint position readout

The existing joints topic keeps its raw structure and now adds `joint_readout` with the observed count and invalid position slots. Position values keep their source units and array order. Nonfinite numeric fields on a joint are represented as null. Exact physical naming and axes still need an on-device comparison.

## Remaining device validation

Check joint order, units and physical axis directions on the device.

## Acceptance checks

- Compare one stationary raw sample and the 16 displayed positions in the canvas.
- Check that an undersized array, a valid zero angle, and stale feedback remain distinguishable.
- Verify that a device-specific joint name or order is used only when supported by the vendor mapping.

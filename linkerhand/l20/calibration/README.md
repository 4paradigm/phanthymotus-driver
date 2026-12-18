# L20 calibration assets

`g20_left_G20.json` and `g20_right_G20.json` contain 256-point angle tables,
motor indices and sample serial numbers supplied with the L20 hand bundle.
They are model/table data, not per-unit calibration records.

The right URDF identifies its SolidWorks export as `linkerhand_L25NS_right.urdf`.
Per `resource/SOURCE.md`, the vendor confirmed that `L20_10`/`L20_11` alias `G20`
and that these files are the correct L20-10 model (2026-11-16). The shipped
default is `mapping_mode: kinematic` with `calibration_verified: true` and
`right_urdf_verified: true`.

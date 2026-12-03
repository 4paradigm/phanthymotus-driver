# L20 calibration assets

`g20_left_G20.json` and `g20_right_G20.json` contain 256-point angle tables,
motor indices and sample serial numbers supplied with the L20 hand bundle.
They are model/table data, not per-unit calibration records.

The right URDF currently identifies its robot as `linkerhand_L25NS_right.urdf`
even though the file is named `linkerhand_g20_right.urdf`. Do not use the
coupled fingertip solver (`mapping_mode: kinematic`) with this right model until
it is replaced by a traceable L20-10 right URDF and the passive-joint tables are
re-verified. The shipped default is `mapping_mode: legacy`, which parses no calibration URDF. `calibrated` requires `calibration_verified: true`; `kinematic` additionally requires `right_urdf_verified: true` after replacing this right model and re-checking the passive tables.

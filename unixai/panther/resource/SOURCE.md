# Source and modifications of `panther.urdf`

`resource/panther.urdf` is based on the vendor-supplied PMM model:

- Vendor package: `pmm_urdf`
- Original file: `pmm_urdf/urdf/pmm_urdf.urdf`
- Original SHA-256: `abcd54d188f93c62247816b93c9998e112b1be36cd2bae582910d393c4f4902d`
- Imported: 2026-11-17

The file is **no longer a verbatim vendor copy**. Links, joints, limits,
origins, axes, visual elements and inertial data remain the vendor model, but
its collision elements were replaced for the runtime collision gate with 48
conservative box envelopes. The current runtime SHA-256 is
`489b8f7f03662c27aa899b7cd3801459e7430aed9faea5a6d771c6d5ada00b96`.

Collision geometry provenance:

- Generated from 48 Panther Pro STL meshes in the robot-installed ROS 2 Humble
  `mh3_description` package, version `0.0.1`, under
  `/opt/ros/humble/share/mh3_description/meshes`.
- Boxes bound triangles in each link's original collision-mesh/link frame; the
  base STL includes the fixed rear lift column and is split into 100 mm
  horizontal slices.
- MH3 front/rear radar meshes replace the two separately named PMM lidar
  references.
- The merged MH3 both-eyes mesh is placed at the midpoint of the two PMM eye
  joint origins; this cross-model mount alignment is estimated.
- Body, head, arms and grippers inherit the original URDF `body_joint`
  prismatic lift; the base and rear-column mesh remain fixed.
- Mesh references in `<visual>` elements intentionally remain the vendor's
  original `package://pmm_urdf/meshes/...` URIs. Collision elements are boxes
  only; no vendor mesh collision references remain.

Collision boxes are present only on the links consumed by the collision and
ground checks (48 boxes over 34 links).

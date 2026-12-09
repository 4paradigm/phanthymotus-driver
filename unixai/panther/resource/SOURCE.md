# Source of `panther.urdf`

`panther.urdf` is the vendor-supplied PMM model copied verbatim from:

```text
pmm_urdf/urdf/pmm_urdf.urdf
```

- Vendor package: `pmm_urdf`
- URDF robot name: `pmm_urdf`
- SHA-256: `abcd54d188f93c62247816b93c9998e112b1be36cd2bae582910d393c4f4902d`
- Imported: 2026-11-17

No links, joints, limits, origins, axes, visual elements, collision elements, or
inertial data have been removed or rewritten. Mesh references intentionally
remain the vendor's original `package://pmm_urdf/meshes/...` URIs.

When collision checking is enabled, the `arm_point` planner loads `<collision>` geometry from this same URDF for
the base, lift body, lidars and the 16 arm links. Install the matching vendor
STL files into `/opt/phanthy-motus/data/pmm_urdf/meshes` (the deployment already
mounts `/opt/phanthy-motus/data`), or set `PANTHER_COLLISION_MESH_DIR` in the
driver environment to the in-container mesh directory. Missing geometry rejects
planning; there is no fallback to prototype arm or torso geometry. Wheel,
head and finger sweep envelopes remain because the planner does not track
those joint positions.

`plugins.arm_point.collision.enabled` defaults to `true`. Setting it to `false`
skips collision checking during both planning and execution, without loading
the collision meshes. The URDF still supplies the kinematics; motion permission,
joint and lifting limits, and feedback checks continue to apply.

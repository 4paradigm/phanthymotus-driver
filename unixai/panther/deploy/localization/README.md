# Panther Host Localization

`controlled_spatial` uses the host-side localization chain below when
`static_map_mode` is enabled:

```text
wheel odometry + IMU
        -> EKF
        -> map_server + AMCL
        -> fixed map -> odom
        -> controlled_spatial
```

The files in this directory are host deployment assets. They are copied into
the image under `/deploy/localization/`, but they are not installed by the
container entrypoint. Install them from a cloned repository on the robot:

```bash
cd unixai/panther/deploy/localization
sudo bash ./install_host_localization.sh \
  --map-name panther_3f_corridorj_ekf_20261209 \
  --apply-nav2-policy
```

The default installation matches the single-front-lidar Panther:

```bash
sudo bash ./install_host_localization.sh \
  --map-name <map_name> \
  --lidar-mode front \
  --apply-nav2-policy
```

For a dual-lidar Panther, opt in explicitly:

```bash
sudo bash ./install_host_localization.sh \
  --map-name <map_name> \
  --lidar-mode dual \
  --apply-nav2-policy
```

The selected mode is written to
`/home/unix_ai/config/panther_lidar_mode`. In `front` mode only
`/lidar_front/scan` is launched. In `dual` mode both front and rear launch files
are started. Leave `controlled_spatial.single_lidar_topic` set to
`/lidar_front/scan` for front-only robots; clear it only when the vendor
dual-lidar merger is healthy.

The map manifest must already exist at:

```text
/opt/phanthy-motus/data/maps/<map_name>/<map_name>.yaml
```

The installer:

- installs EKF and AMCL configuration under `/home/unix_ai/config/`
- installs the mode manager under `/usr/local/libexec/`
- installs the Panther systemd units under `/etc/systemd/system/`
- installs the `slam.service` EKF ordering drop-in
- overrides `slam.service` to a foreground launcher with
  `Type=simple`, failure restart and control-group cleanup
- backs up replaced files with a `.bak.<timestamp>` suffix
- enables, but does not start, the EKF, static localization, and mode-manager services
- installs but explicitly disables `panther-mapping-slam.service`; the mode
  manager starts it only when `start_mapping` requests mapping mode
- writes `static_map.path` for the selected map
- atomically seeds `/opt/phanthy-motus/data/localization_control/state.json`
  with `{"mode":"static","map_name":"<map_name>"}` so the driver starts on the
  installer-selected map rather than the hard-coded config default
- requires an explicit Nav2 policy choice on every installation:
  `--apply-nav2-policy` applies the reviewed policy with a separate backup
  directory, while `--skip-nav2-policy` intentionally leaves vendor Nav2 files
  unchanged

Mapping SLAM is intentionally not enabled at boot. Static AMCL and mapping SLAM
are mutually exclusive, and mapping is an on-demand operation owned by
`panther-localization-mode-manager.service`. If the manager is unavailable,
`start_mapping` remains unavailable until the manager is started; this is a
fail-closed behavior rather than an implicit static-to-mapping transition.
The installer changes boot enablement only; it does not stop an already active
mapping process.

The Nav2 policy is applied by the same installer only when requested:

```bash
sudo bash ./install_host_localization.sh \
  --map-name <map_name> \
  --lidar-mode front \
  --apply-nav2-policy
```

The installer dry-runs the policy patch first, then applies it with a backup
under `/home/unix_ai/panther_runtime_backups/nav2_policy_<timestamp>/`.
`--skip-nav2-policy` is an explicit acknowledgement that the vendor Nav2
configuration remains unchanged and must not be described as policy-hardened.

Use `--skip-slam-start` only when the robot's vendor `slam_start.sh` must
remain unchanged and it already contains `slam:=false`. The installer refuses
that option when the existing launcher may start vendor SLAM, because vendor
SLAM and the static AMCL graph would conflict. In that case use the default
installation, which installs the audited single-lidar launcher, or update the
vendor launcher first.

The vendor-named `slam.service` in this Panther deployment is the launcher for
the lidar, Nav2 and BT graph. It is not the actual mapping SLAM node. Actual
localization ownership is:

```text
static mode:  panther-static-localization.service -> map_server + AMCL
mapping mode: panther-mapping-slam.service        -> vendor SLAM
```

Review the service files and the robot's ROS environment before starting:

```bash
systemctl start panther-ekf.service
systemctl start panther-localization-mode-manager.service
systemctl start panther-static-localization.service
```

The host must provide `/opt/ros/humble`, the vendor controller and Nav2 launch,
and the map/DB data under `/opt/phanthy-motus/data`.

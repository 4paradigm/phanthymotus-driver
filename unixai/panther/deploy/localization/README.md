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
sudo bash ./install_host_localization.sh --map-name panther_3f_corridorj_ekf_20261209
```

The map manifest must already exist at:

```text
/opt/phanthy-motus/data/maps/<map_name>/<map_name>.yaml
```

The installer:

- installs EKF and AMCL configuration under `/home/unix_ai/config/`
- installs the mode manager under `/usr/local/libexec/`
- installs the Panther systemd units under `/etc/systemd/system/`
- installs the `slam.service` EKF ordering drop-in
- backs up replaced files with a `.bak.<timestamp>` suffix
- enables, but does not start, the services
- writes `static_map.path` for the selected map

Use `--skip-slam-start` when the robot's vendor `slam_start.sh` must remain
unchanged. The localization units and service drop-in are still installed.

Review the service files and the robot's ROS environment before starting:

```bash
systemctl start panther-ekf.service
systemctl start panther-localization-mode-manager.service
systemctl start panther-static-localization.service
```

The host must provide `/opt/ros/humble`, the vendor controller and Nav2 launch,
and the map/DB data under `/opt/phanthy-motus/data`.

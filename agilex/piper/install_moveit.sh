#!/usr/bin/env bash
# Resolve the ROS dependency graph, but ship only runtime packages. Installing
# these debs normally runs libc-bin postinst under ARM64 emulation in CI.
set -eo pipefail
export LC_ALL=C

# Humble packages have different rebuild timestamps on amd64 and arm64.
if [ "$(dpkg --print-architecture)" = arm64 ]; then
    packages=(
        ros-humble-moveit-simple-controller-manager=2.5.10-1jammy.20261106.233940
        ros-humble-moveit-msgs=2.2.3-1jammy.20261106.144937
        ros-humble-moveit-ros-move-group=2.5.10-1jammy.20261107.004435
        ros-humble-moveit-planners-ompl=2.5.10-1jammy.20261107.003434
        ros-humble-moveit-kinematics=2.5.10-1jammy.20261107.003432
        ros-humble-ompl=1.7.0-4jammy.20261027.201542
    )
else
    packages=('ros-humble-moveit-simple-controller-manager=2.5.10-1jammy.*'
              'ros-humble-moveit-msgs=2.2.3-1jammy.*'
              'ros-humble-moveit-ros-move-group=2.5.10-1jammy.*'
              'ros-humble-moveit-planners-ompl=2.5.10-1jammy.*'
              'ros-humble-moveit-kinematics=2.5.10-1jammy.*'
              'ros-humble-ompl=1.7.0-4jammy.*')
fi

work=$(mktemp -d)
cd "$work"
# Inst lines contain "name [old-version] (new-version ...)" on upgrades.
# LLVM is pulled in for OpenMP offload tooling, not CPU libomp.so.5.
apt-get -s --no-install-recommends install "${packages[@]}" |
    awk '$1 == "Inst" && $2 !~ /(-dev|^(gcc|g[+][+]|gfortran|cpp)-[0-9]+|^libllvm[0-9]+)(:.*)?$/ {
        split($0, fields, "[(]")
        split(fields[2], version, " ")
        if (version[1] == "") exit 1
        print $2 "=" version[1]
    }' > runtime.list
xargs -r apt-get -o Acquire::Retries=2 -o Acquire::http::Timeout=30 download < runtime.list
rm runtime.list
# Keep Jammy's /lib -> usr/lib symlink when unpacking packages like liblzma5.
shopt -s nullglob
for package in *.deb; do
    dpkg-deb --fsys-tarfile "$package" |
        tar --keep-directory-symlink --no-overwrite-dir \
            --exclude='*.a' --exclude='./opt/ros/humble/include' -xf - -C /
    rm "$package"
done
rmdir "$work"

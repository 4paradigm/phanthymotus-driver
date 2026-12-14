#!/usr/bin/env bash
# 在容器内已加载 ROS Humble 的环境中执行。只有准备成功才允许调用方加载 install/local_setup.bash。
set -eo pipefail

messages="${A3_JOINT_MSG_DIR:-/opt/agibot/share/ros2_package/aima_protocol_ros2_package/share/joint_msgs/msg}"
workspace="${A3_JOINT_MSG_CACHE_ROOT:-/tmp}/a3_joint_msgs_ws"
recipe="$(cd -- "$(dirname -- "$0")" && pwd)/$(basename -- "$0")"
check='from joint_msgs.msg import JointCommand'

warn() {
    printf '[warn] joint_msgs 准备失败，%s。PNC 实时监控不可用，预览和其他卡可继续启动。\n' "$1" >&2
    exit 1
}

# 只维护脚本自行创建的私有工作区。旧缓存未核验前不暴露给启动脚本。
if [[ -e "$workspace" || -L "$workspace" ]]; then
    [[ -d "$workspace" && -O "$workspace" && ! -L "$workspace" && -f "$workspace/.managed" ]] ||
        warn "请检查工作区 $workspace 的所有者和来源"
    if [[ -L "$workspace/install" ]]; then
        unlink "$workspace/install"
    elif [[ -e "$workspace/install" ]]; then
        warn "工作区内已有非受管的 install 目录"
    fi
fi
if python3 - "$workspace" 2>/dev/null <<'PY'
from pathlib import Path
import sys
import joint_msgs.msg
from joint_msgs.msg import JointCommand

# 同一个 shell 再次调用时，已 source 的旧缓存也可能在 PYTHONPATH 中。
sys.exit(Path(sys.argv[1]).resolve() in Path(joint_msgs.msg.__file__).resolve().parents)
PY
then
    exit 0
fi
[[ -s "$messages/JointCommand.msg" ]] || warn "缺少官方定义 $messages/JointCommand.msg，请检查只读挂载"

# 缓存同时绑定接口文件名、原文字节和生成规则。只接受 ROS 消息文件，不执行宿主的构建脚本。
fingerprint() {
    python3 - "$1" "$recipe" <<'PY'
import hashlib
from pathlib import Path
import re
import sys

digest = hashlib.sha256(Path(sys.argv[2]).read_bytes())
digest.update(sys.implementation.cache_tag.encode())
for path in sorted(Path(sys.argv[1]).glob("*.msg")):
    if not re.fullmatch(r"[A-Z][A-Za-z0-9]*\.msg", path.name) or path.is_symlink() or not path.is_file():
        raise SystemExit(f"无效的消息文件 {path}")
    digest.update(path.name.encode() + b"\0" + hashlib.sha256(path.read_bytes()).digest())
print(digest.hexdigest())
PY
}

verify() (
    source "$workspace/generated/install/local_setup.bash" && python3 -c "$check"
)

source_hash="$(fingerprint "$messages")" || warn "消息定义不可用"
if [[ ! -d "$workspace" ]]; then
    mkdir -m 700 "$workspace"
    touch "$workspace/.managed"
fi
cd "$workspace"
[[ -O . && -f .managed && ! -L generated ]] || warn "构建目录不受本脚本管理"
if [[ -f generated/.source_hash && "$(<generated/.source_hash)" == "$source_hash" ]] && verify; then
    ln -s generated/install install
    exit 0
fi

rm -rf -- generated
mkdir -p generated/src/joint_msgs/msg
cd generated
cp -- "$messages"/*.msg src/joint_msgs/msg/
cat > src/joint_msgs/package.xml <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>joint_msgs</name>
  <version>0.0.0</version>
  <description>Container-local ROS interfaces for the A3 PNC command monitor.</description>
  <maintainer email="dev@example.com">phanthymotus</maintainer>
  <license>See the vendor joint_msgs license</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <depend>std_msgs</depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export><build_type>ament_cmake</build_type></export>
</package>
XML
cat > src/joint_msgs/CMakeLists.txt <<'CMAKE'
cmake_minimum_required(VERSION 3.8)
project(joint_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
file(GLOB messages RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}" "msg/*.msg")
rosidl_generate_interfaces(${PROJECT_NAME} ${messages} DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
CMAKE

[[ "$(fingerprint src/joint_msgs/msg)" == "$source_hash" ]] || warn "复制过程中消息定义发生变化"
MAKEFLAGS="-j2" CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src --packages-select joint_msgs \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release || warn "Humble 接口编译失败"
verify || warn "生成的 JointCommand 无法加载"
[[ "$(fingerprint "$messages")" == "$source_hash" ]] || warn "编译过程中消息定义发生变化"
printf '%s\n' "$source_hash" > .source_hash
ln -s generated/install "$workspace/install"

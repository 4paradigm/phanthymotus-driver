# A3 行为验证工程镜像

本目录仅供工程验证。默认显示帮助，不启动 A3 daemon，也不启用运动输出。
类型预检必须同时导入消息类及其原生类型支持；仅 `get_message()` 成功不代表 ROS ABI 可用。

## 1. 构建主机：独立构建

在具有 Docker 的 Linux ARM64 构建主机执行，当前目录必须为包含本次修改的仓库根目录。
`A3_RUNTIME_IMAGE` 必须是兼容的 A3 runtime 镜像，含 Humble、CPython 3.10、数值依赖及 `/tmp/a3_ws/install`，优先使用 digest。
工程 Dockerfile 会覆盖全部当前 teleop 模块及 T3D0 模型，重新运行无运动镜像自检，因此不必等待新的 production 镜像。
此前已构建的 `release.261208.f5171b5` 可作为候选，仍须检查 ADU 本地镜像和构建结果，不能据旧标签宣称本批构建已通过。
不要填写尚未构建的标签。此命令不推送镜像。

```bash
export A3_RUNTIME_IMAGE='<已构建且验证通过的本次 production 镜像引用>'
docker image inspect "$A3_RUNTIME_IMAGE" \
  --format 'ID={{.Id}} OS={{.Os}} Arch={{.Architecture}} Digests={{json .RepoDigests}}'
docker build --platform linux/arm64 \
  --build-arg A3_RUNTIME_IMAGE="$A3_RUNTIME_IMAGE" \
  -f agibot/A3/engineering/Dockerfile \
  -t a3-pico-engineering:local .
docker run --rm --network none a3-pico-engineering:local --help
```

若构建主机不是 ADU，按现有镜像传输流程将构建产物送到 ADU。下面命令要求该镜像已存在于 ADU。
独立 Dockerfile 的上下文是仓库根目录；A3 主 Dockerfile 的上下文由仓库构建流程准备，两者不能混用。

## 2. ADU：无网络类型预检

只读挂载已经确认的官方 SDK 路径。以下示例使用 `/agibot`；该路径不存在时先核查真实 SDK 位置，不创建空目录代替。
不需要停止正式 A3、Core、PICO 或厂商运控。

```bash
test -d /agibot
docker run --rm --network none \
  --mount type=bind,src=/agibot,dst=/opt/agibot,readonly \
  a3-pico-engineering:local --check-types
```

成功结果必须包含 `pnc_type_support_loaded: true`、`output_started: false`。
缺包或 ABI 不兼容时退出 42，并显示原始异常。记录异常及 SDK 位置后修复工程依赖，不进入输出试验。
没有官方可编译 IDL 或适配当前 Python/ROS 的官方二进制包时，搜索目录不会使类型支持自动可用。

## 3. ADU：短只读记录

先将 `DDS_PROFILE` 设为此前只读测试已确认的 FastDDS XML 绝对路径。
`RESULTS` 使用已有可写目录；工具创建新的运行子目录。绑定挂载失败时不改用 privileged。

```bash
export DDS_PROFILE='<ADU 已验证的 FastDDS XML 绝对路径>'
export RESULTS='<ADU 已有的结果目录绝对路径>'
test -f "$DDS_PROFILE"
test -d "$RESULTS"
RUN="readonly-$(date -u +%Y%m%dT%H%M%SZ)"
docker run --rm --network host \
  --mount type=bind,src=/agibot,dst=/opt/agibot,readonly \
  --mount "type=bind,src=$DDS_PROFILE,dst=/work/agibot/A3/dds-profile.xml,readonly" \
  --mount "type=bind,src=$RESULTS,dst=/results" \
  a3-pico-engineering:local \
  --output "/results/$RUN" --seconds 10
```

此命令没有 `--enable-output`，不会建立工程运动发送器。
核查 `summary.json`、记录器退出状态、关节时效、急停解码及 `pnc_monitor`。
类型预检通过仍不能代替 DDS 收包验证。

## 4. 真实输出的剩余门槛

只读结果通过后，按现场执行规程完成受保护同姿态、HOLD、CUT 及控制源恢复验证。
输出仍要求显式声明支撑、独立急停人员、motion_player 已停止，并人工输入 START。
HOLD 仅保持末成功参考，不能延长 START 的总预算。CUT 仅停止新写入，机械停止结果仍待实测。
本工程镜像不会自动启动或恢复 motion_player，也不会将真实输出接入 PICO 画布卡。

### 4.1 最小整合只读复测（覆盖记录器代码）

旧记录器退出时SIGSEGV，且反馈与PD独立raw对照都出现 `sequence size exceeds remaining buffer`。新记录器对标准消息采用raw订阅，在Python回调内显式反序列化；直接设置ROS订阅`raw=True`，API需实机确认。该设计保留独立PD原始监视，并在清理时先停止并join低频模式线程，再逐个销毁订阅、节点和ROS上下文。测试不发运动。

先将 Mac 当前 `agibot/A3/teleop_behavior.py` 上传为 `$HOME/a3-teleop-behavior-final.py`。然后在ADU执行：

```bash
PATCH="$HOME/a3-teleop-behavior-final.py"
DDS_PROFILE=/opt/phanthy-motus/data/a3-relay/dds-profile.xml
RESULTS="$HOME/a3-pico-engineering-results"
RUN="readonly-final-$(date -u +%Y%m%dT%H%M%SZ)"
test -r "$PATCH" && test -r "$DDS_PROFILE" && test -d "$RESULTS"

docker run --rm --network host \
  --mount "type=bind,src=$PATCH,dst=/work/agibot/A3/teleop_behavior.py,readonly" \
  --mount "type=bind,src=$DDS_PROFILE,dst=/work/agibot/A3/dds-profile.xml,readonly" \
  --mount "type=bind,src=$RESULTS,dst=/results" \
  a3-pico-engineering:humble-types \
  --output "/results/$RUN" --seconds 10

python3 -m json.tool "$RESULTS/$RUN/summary.json"
```

这是修订后的原记录器整合复测，不再运行四个对照子进程。若仍有 `sequence` native报错，或summary.error非空、recorder_exitcode非0，停止继续，收集结果并检查Distro/type hash/QoS，不尝试输出。
期望summary.error为null、recorder_exitcode为0，观察至少10秒、RECORDER正常退出。`pnc_monitor=true`表示类型支持及订阅建立；PD是否实际到达须在`observations.jsonl`里看到`observed_external_pnc_command`事件。

## 5. Mac 无 Docker：源码包传至 ADU

在 Mac 仓库根目录执行 `python3 agibot/A3/engineering/build_bundle.py`。
生成 `agibot/A3/engineering/dist/a3-pico-engineering-source.tar.gz`，包含当前 teleop 模块、模型、工程入口及逐文件 SHA-256 清单；不包含用户配置或配对凭据。
包内保留仓库相对路径，解压目录可以直接作为独立工程 Dockerfile 的构建上下文。
此操作仅构建独立工程镜像，不替换现有 daemon，不占 MCP 15719，不停止 PICO、Core 或厂商服务。

## 6. 从机上官方消息定义构建 Humble 类型支持

机上已找到的官方 joint_msgs 为 Jazzy / Python 3.12 安装。不要将其共享库直接放入 Humble / Python 3.10 镜像。
独立 `Dockerfile.humble-types` 基于已成功构建的 `a3-pico-engineering:local`，用容器自带生成器重新编译官方 `.msg`。
保留官方 package.xml，CMake 构建文件由本目录提供；消息字段保持原样，依赖按官方 package.xml 使用 std_msgs。
构建会检验原生类型支持及空消息序列化往返，不初始化 ROS 节点。完整官方消息内容尚需以实际构建验证。

在 ADU 解压最新版源码包后执行。以下命令复制官方定义到用户目录，不修改 `/opt/agibot`：

```bash
ENGINEERING_CONTEXT="$HOME/a3-pico-engineering"
OFFICIAL_PACKAGE=/opt/agibot/share/ros2_package/aima_protocol_ros2_package/share/joint_msgs
test -f "$OFFICIAL_PACKAGE/msg/JointCommand.msg" && \
  mkdir -p "$ENGINEERING_CONTEXT/official-joint-msgs/msg" && \
  cp "$OFFICIAL_PACKAGE/package.xml" "$ENGINEERING_CONTEXT/official-joint-msgs/package.xml" && \
  cp "$OFFICIAL_PACKAGE"/msg/*.msg "$ENGINEERING_CONTEXT/official-joint-msgs/msg/" && \
  docker build --network none --platform linux/arm64 \
    -f "$ENGINEERING_CONTEXT/agibot/A3/engineering/Dockerfile.humble-types" \
    -t a3-pico-engineering:humble-types "$ENGINEERING_CONTEXT"
```

构建失败时不绕过类型检查。构建成功后：

```bash
docker run --rm --network none a3-pico-engineering:humble-types --check-types
```

不再挂载宿主 Jazzy 安装，避免加载错误 ABI。构建源摘要保存在镜像 `/tmp/a3_joint_msgs_ws/official-source.sha256`。
类型预检通过后只读记录使用 `a3-pico-engineering:humble-types`，保留已经验证的 DDS profile 挂载。

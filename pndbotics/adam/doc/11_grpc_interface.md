# Adam Pro 传统 MPC 运动控制

## 控制域检查

默认仅接受控制域 0。实验配置 `plugins.loco_mpc.allow_domain_1_walk` 默认为
`false`，仅在模拟服务上验证。打开时，控制域 1 只允许在已处于 Walk 时尝试
SetSpeed，不自动进入 Walk。此选项不会切换控制域，也不判断 RL Demo 是否运行。
两次状态查询返回的控制域必须一致，状态转换期间控制域发生变化时取消本次移动。
控制域 1 下固件是否支持传统速度接口尚未确认。

`preview_move` 只读模拟忽略控制域时的步态判断。返回的下一步不代表实际授权，
也不会发出模式或速度指令。

## 默认配置

当前驱动使用[厂商 MPC 协议](https://github.com/pndbotics/pnd_grpc/blob/766e60691bfecd83c6e6d9ab29486a1dd21ade0b/mpc_client/proto/adam_control.proto)，接口说明见[厂商文档](https://wiki.pndbotics.com/robot/grpc_interface_mpc/)。下方旧版示例仅作历史参考。

默认部署为 `GRPC_API=mpc`、`GRPC_PORT=6666`。更新镜像时需同步更新服务环境，旧容器的 `GRPC_API=rl` 会覆盖配置文件。MPC 不注册 RL motion 卡，也不会调用 SetControlMode。原有 RL 部署需显式配置 rl 和 50051，启用 loco 并按需启用 motion。

- 上线前先只读核实 GetControlState 成功且 domain_id 为 0，GetRobotState 返回 current_control_mode 为 0、fsm_name 和 mode_enable_list。旧固件缺少上述接口时请核对版本，不回退到 RL。
- loco_mpc.move 仅接受 Walk 或允许转入 Walk 的 Stand。进入 Walk 后才发速度。驱动不代做启动、起身、清错或复位。禁止与其他运动控制者同时使用。
- duration_s 必填，范围 0.1–5 秒。SetSpeed 使用厂商限时模式，驱动到时另发零速度。网络中断可能导致运动持续至厂商时限。控制域 0 的定时移动在零速度确认后重新核对控制域，若仍在 Walk 且允许 Stand，则请求一次 Stand。等待约 5 秒，只有同时读到 Stand 和低速反馈才报告完成。切换被拒、控制域变化或超时均报告失败。手动停止、项目取消和实验性控制域 1 仅发零速度，不切换模式。Stand 回读不能证明机身没有受外力移动。loco_mpc.stop 不能替代实体急停。
- 测试通过并不代表已适配现场固件。真机验收应由现场人员按厂商安全流程进行，确认实体急停可用、场地净空及控制权独占。

## 定时移动的停止反馈

`duration_s` 从首次请求速度时开始计时。控制器没有任意秒数的速度参数，驱动按单调时钟安排零速请求。首次速度请求的等待上限为时长和 1 秒中的较小值，超时也尝试发零速。定时器调度、网络和步态调整均可能带来延迟，不能保证物理停稳时间。

控制域 0 下，归零请求成功后读取控制器的 `x_vel`、`y_vel` 和 `yaw_vel`。平移合速度超过 0.02 m/s 或角速度绝对值超过 0.03 rad/s 时，若仍为 Walk 且尚未请求 Stand，最多补发一次零速并重新检查状态。这是驱动采用的反馈容差，未经真机标定。若已回到 Stand 但速度持续超限，返回 `VELOCITY_TIMEOUT`。协议中未填充的速度标量可能默认为 0，反馈不能替代独立位移测量。

用动作编号查找 `[loco_mpc]` 的 `timed stop` 日志。各时间均相对于首次速度请求，以毫秒计。`zero_sent_ms` 和 `zero_reply_ms` 分别为调用零速接口和收到结果的时间，`first_velocity` 为首次回读的三轴速度，`zero_retry_ms` 仅在补发时出现，`first_low_speed_ms` 为首次观测到低速的时间，`stand_request_ms` 为请求站立时间，`finish_ms` 为结束确认时间。

## 旧版客户端资料

> Source: https://wiki.pndbotics.com/robot/grpc_interface/

上层运动控制开发基于PNDbotics机器人控制系统开发，通过调用底层运动控制接口可实现上层运动控制功能，也可基于开放接口及内置运动规划控制算法进行个性化开发。上层运动控制实现方式为grpc，用户可根据例程自定义客户端调用相关进行机器人控制及开发，服务端暂不支持二次开发。

## 接口定义文件 proto

```protobuf
syntax = "proto3";

package adam_control;

// Define services
service RobotControl {
  rpc SetMode (SetModeRequest) returns (SetModeResponse);
  rpc SetStandMotion (SetStandMotionRequest) returns (SetStandMotionResponse);
  rpc SetStandCarryBox (SetCarryBoxRequest) returns (SetCarryBoxResponse);
  rpc SetStandAction (SetActionRequest) returns (SetActionResponse);
  rpc SetStandDynamic (SetDynamicStandRequest) returns (SetDynamicStandResponse);
  rpc SetSpeed (SetSpeedRequest) returns (SetSpeedResponse);
  rpc AutoUnigaitCOM (SetUnigaitCOMRequest) returns (SetUnigaitCOMResponse);
  rpc SetErrorClear (SetErrorClearRequest) returns (SetErrorClearResponse);
  rpc GetStandList (GetStandListRequest) returns (GetStandListResponse);
  rpc GetRobotState (GetRobotStateRequest) returns (GetRobotStateResponse);
}
```

## 客户端示例

### 依赖安装及编译

下载 [client示例工程](https://wiki.pndbotics.com/assets/sdk/pndbotics_grpc_client_v1.0.0.zip)

#### 克隆 gRPC 仓库

```bash
git clone -b v1.46.3 https://github.com/grpc/grpc
cd grpc
git submodule update --init

# python install
pip install grpcio-tools
```

#### 构建和安装 gRPC

```bash
mkdir -p cmake/build
cd cmake/build
cmake ../..
make -j$(nproc)
sudo make install
```

#### 安装 Protocol Buffers

```bash
sudo apt-get install -y protobuf-compiler
sudo apt-get install -y libprotobuf-dev
```

#### 安装 nlohmann json

```bash
sudo apt-get install nlohmann-json3-dev
```

### Client说明

Client包为客户端示例工程，其中：
- `proto` 文件夹中包含定义完毕的运控端控制相关功能的协议文件
- `include` 文件夹中包含使用protobuf根据.proto文件生成的grpc相关的源文件以及头文件，后续可直接根据生成的api接口进行复写以及调用
- `src` 文件夹中为 C++ 客户端示例代码
- `python` 文件夹中为 python 客户端示例代码

### 客户端IP

在连接机器人服务端之前，请先修改 `Client/ip_config.json` 中的服务端ip，即对应的机器人主机ip。(C++ 版本客户端请在修改ip之后请重新编译)

> **注意**: 由于服务端端口号固定为 `6666`，所以请勿修改客户端中端口号。

```json
{
  "server": {
    "ip": "xx.xx.xx.xx"
  }
}
```

### 客户端编译运行

客户端下有三个脚本文件：
- `build.sh`: grpc代码生成与 C++ 客户端编译
- `run.sh`: 客户端运行，可选择 C++ 或 Python 版本
- `clean.sh`: 清理编译文件

```bash
###### Compile & Build ######
cd Client
chmod +x build.sh
./build.sh

###### Run ######
chmod +x run.sh
./run.sh
# When using the run.sh script to start a client, add parameters to select the type:
# Example: ./run.sh bin && ./run.sh python

###### Clean ######
chmod +x clean.sh
./clean.sh
```

### 客户端代码&接口调用说明

`Client` 包中给出了 python 以及 C++ 两种客户端实现方式，使用proto文件中定义的接口实现对应的控制功能，用户可参考客户端示例代码进行客户端或者调用api的复写。

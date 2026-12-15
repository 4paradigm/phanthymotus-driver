# Jetson joints + expression 集成部署

本分支整合 #687 与 #688，供两张卡共同验收。本 ROS 2-only 修订尚未部署。

## 工具与归属

- 默认入口保留 upstream 的 battery、姿态预设、麦克风与 locomotion 卡；新增 joints、model、expression。
- Jetson 专用入口提供 joints、其配套 model 资源及 expression，不注册 battery。
- 本次验收对象仅为 joints 与 expression。model 为 joints 骨架渲染所需资源，不作为独立贡献申报。官方 URDF 由操作者安装，不随代码或镜像分发。

## 网络与数据前提

关节卡只使用 ROS 2，不包含 iceoryx reader 或双传输仲裁。Q1 必须通过受支持的遥测出口或只读桥接发布 JointStateArray 与 Imu，且与 Jetson 时钟同步。无源数据时显示 waiting/stale，不冒充实时。

Core DDS 固定挂载 `/opt/phanthy-motus/dds-local.xml`。SDK worker 根据 `Q1_ROBOT_IP` 生成仅绑定直连有线网卡的 profile，不替换 Core 的回环隔离配置。

## 配置

在 deploy 目录的 .env 填写：

```dotenv
Q1_IMAGE=填入本集成分支构建的镜像
AGENT_CORE_URL=https://127.0.0.1:15678
Q1_ROBOT_IP=10.1.1.100
Q1_MODEL_DIR=/Jetson实际路径/official-q1-model
```

模型目录应有 q1_v3.urdf。model 只返回 link/joint/origin/axis/limit 等运动学信息，剥离 visual、mesh、collision、inertial。没有模型时返回 missing_skeleton_model，不把通用回退骨架当作 Q1 模型。

默认端口 15748、命名空间 primebot_q1，机器人域 0、Core 域 42，按现场情况调整 config.jetson.yaml。可覆盖 Q1_JOINT_TOPIC、Q1_IMU_TOPIC、Q1_EXPRESSION_SERVICE，消息类型须保持兼容。

准备验收后再执行：

```bash
docker compose --env-file .env -f compose.jetson.yaml config
docker compose --env-file .env -f compose.jetson.yaml up -d
```

SDK profile 由 `Q1_ROBOT_IP` 自动生成，并验证路由走直连有线接口；不要挂载任意机器人 profile 覆盖此检查。Core DDS 仍使用固定的本地回环 profile。容器名固定 embodied-primebot-q1，同机部署前须协调该名字的现有使用者。Core 与 Driver 默认同机，注册地址使用 localhost；跨主机 Core 需另行配置注册地址、鉴权和数据域。

## 验收

确认 joints 为 live、22 关节随动，断流后不继续标 live，model 来自实际 Q1 官方模型。expression 确认请求被接受并人工核对屏幕；厂商没有动画完成信号，不宣称播放完成。离线测试不能代替新集成镜像的真机验收。

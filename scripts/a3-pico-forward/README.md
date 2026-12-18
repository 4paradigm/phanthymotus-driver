# A3 PICO 入口转发

在本机运行 `forward.sh`。脚本通过 SSH 将 `hdu_forward.py` 送到 HDU 的 Python 3.8+ 执行，只监听指定的 HDU IPv4 地址和 TCP 端口 15743，透明转至 ADU 的 `10.42.10.11:15743`。HTTPS 和 WSS 共用这条通道，TLS 由 ADU 终止。

TCP 15743 位于驱动端口区间。HDU 在独立主机上转发 PICO 的同号入口，不在 ADU 的驱动端口表中另占一个端口。部署端检查 HDU 指定地址的 15743 是否空闲，避免与同机已有服务冲突。

ADU 的 PICO 驱动应通过 `PICO_PUBLIC_HOST` 或 `pico.public_host` 公布头显可访问的 HDU 地址，已配对的证书须包含该地址。转发验证只覆盖配对入口，实时位姿走 WebRTC 的 `teleop-pose` 数据通道。若能配对但收不到位姿，请另查头显与 ADU 的 ICE 连通性。

## HDU 开机自启

HDU 上的 systemd 服务仅转发一个 IPv4 地址的 TCP 15743。由 `agi` 账号运行，开机不需要 Mac 登录。HDU 网卡地址未就绪或中继异常退出时，systemd 每 5 秒重试。ADU 可以稍后启动，每次有客户端连接时中继才连接 ADU。该服务不启动遥操、改写 PICO 配置或管理 `motion_player`。

将 `hdu_forward.py` 和 `a3-pico-forward@.service` 复制到 HDU 上的同一个目录，以 `agi` 登录 HDU 后在该目录执行。先用 `ip -4 addr` 核对头显可达的 HDU 地址，替换下面的占位值。

```bash
ip='<HDU_IP>'
unit="a3-pico-forward@${ip}.service"
sudo install -D -m 0644 hdu_forward.py /usr/local/lib/a3-pico-forward/hdu_forward.py
sudo install -m 0644 a3-pico-forward@.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable "$unit"
sudo systemctl is-enabled "$unit"
```

已有手动转发时可保留当前连接，待下次开机由 systemd 接管。要立即切换，先确认头显已断开，再执行下列命令。无手动转发时可跳过第一行。若 15743 已被其他程序占用，请先检查端口归属。

```bash
python3 hdu_forward.py stop
sudo systemctl start "$unit"
systemctl is-active "$unit"
python3 hdu_forward.py status
```

从 Mac 用下文的 CA 校验 `https://<HDU_IP>:15743/onboarding` 应返回 HTTP 200。若中继正常但 ADU 没监听 15743，可在 `teleop_device` 齿轮页保留原配置、留空 PIN 后保存，或等正常启动画布时由驱动开启监听。配对页可访问只验证了 HTTPS 转发。

查看日志用 `journalctl -u "$unit" -n 30`。当前会话内停止、重启分别用 `sudo systemctl stop "$unit"`、`sudo systemctl start "$unit"`。取消开机自启并停止用 `sudo systemctl disable --now "$unit"`。更换 HDU 地址时先停用旧实例，再核对 PICO 公布地址和证书。

## 从 Mac 手动启停

先在本机核验 HDU 的 SSH 主机密钥并配置 `known_hosts`。远端主机名的首段应为 `hdu`。在脚本所在目录，将下面的占位内容替换为现场配置。

```bash
export A3_HDU_IP='<头显可达的 HDU IPv4 地址>'
export A3_HDU_SSH='<本机 SSH 配置中的 HDU 别名>'
export A3_PICO_CA='<本机 PICO CA 文件路径>'

./forward.sh start
./forward.sh status
./forward.sh stop
```

- `A3_HDU_SSH` 可省略，默认直接用 HDU 的 IP 登录。也可使用 `./forward.sh start <HDU_IP> <CA_FILE>` 传入地址和 CA 路径。命令行参数优先。
- `start` 用本机 CA 校验 `https://<HDU_IP>:15743/onboarding` 并要求 HTTP 200。ADU 的服务证书须覆盖该 IP。若验证失败，受管转发可能已启动，可查状态或停止。CA 文件留在本机。
- `status` 只查受管进程，运行时返回 0，未运行返回 3。`stop` 可重复执行。两者都无需 CA。
- 使用原脚本相同的 HDU 登录用户，沿用 `~/.local/state/a3-pico-forward/control.sock` 和 `launch.lock`。已有受管转发不会重复启动，其他服务占用端口时新转发会退出。更换监听地址前先停止旧转发。后台异常见同目录的 `relay.log`。
- 手动后台进程自动轮转 `~/.local/state/a3-pico-forward/relay.log`。每份最多 1 MiB，保留当前文件和最近 3 份归档（`.1` 最新，`.3` 最早），新建文件权限为 `0600`。无需另装 logrotate，也不要同时对同一路径使用外部轮转。旧版手动进程要在头显断开后执行一次 `stop`、`start` 才会采用新逻辑。旧版已产生的超大日志不会被主动截断。
- 自启服务继续由 systemd 管理标准输出和错误输出，不写上述日志文件。

## 独立安全检查

转发运行在 HDU 宿主机，A3 驱动镜像测试不覆盖此服务。检查时将以下三项分开。

| 范围 | 已核对的行为 | 现场核对项 |
|---|---|---|
| 登录与凭据 | 手动脚本要求 SSH 主机密钥匹配，禁用代理、X11 和配置中的端口转发。SSH 标准输入只传 Python 源码。CA 在本机供 curl 校验，HTTPS 仅接受 HTTP 200，不跟随跳转。 | 核实 SSH 目标别名、主机密钥、CA 及证书所含的 HDU 地址。使用可信的本机 SSH 配置。 |
| 监听与流量 | 仅在指定的单个 HDU IPv4 地址监听 TCP 15743，上游固定为 ADU `10.42.10.11:15743`。转发器不解密流量，客户端不能选择目标。 | 使用 `ss -lntp 'sport = :15743'` 核实绑定地址和进程。检查网络访问策略与 ADU 端的配对认证。 |
| 进程与控制 | systemd 模板使用 `agi`、`UMask=0077`、`NoNewPrivileges=yes`。本机 Unix 控制套接字仅支持 `status`、`stop`，位于当前用户的私有目录。 | 核实安装文件和上级目录由管理员维护，检查实际生效的单元配置及控制目录权限。 |

**边界**　指定监听地址只能选择本机接口，不能限制客户端来源。转发器没有按来源过滤、连接数上限或长连接空闲超时。部署时应由网络策略限制可达的头显网段，按现场容量配置连接保护。HTTPS 校验失败会返回非零，已存在的监听可能继续运行。先核对状态与归属，避免误停现有会话。配对入口验证不覆盖 WebRTC 位姿数据。

### 离线复核

在本目录运行 `python3 -B -m unittest discover -v`。[安全检查](test_security.py)使用临时目录和模拟 SSH、curl，覆盖凭据边界、参数拒绝、证书失败、重定向、监听限制、控制目录和服务权限。[转发测试](test_forward.py)仅使用本机回环地址、随机端口和临时 Unix 套接字。日志测试覆盖单次写入 6 MiB 中文文本、归档数量与权限、拒绝日志符号链接和 systemd 前台模式不创建手动日志。

2026 年 12 月 17 日在无外网、无设备的非特权容器中，8 项安全检查、7 项转发测试均通过。另用隔离回环上游和临时证书核对 TLS 1.3 证书及载荷、单地址绑定、双向各 131,084 字节透传、控制命令和权限。模板通过 `systemd-analyze verify` 离线检查。未操作现场服务，也未据此认定现场访问策略、真实证书或开机自启已经验收。

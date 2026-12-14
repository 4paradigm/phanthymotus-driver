# A3 PICO 入口转发

在本机运行 `forward.sh`。脚本通过 SSH 将 `hdu_forward.py` 送到 HDU 的 Python 3.8+ 执行，只监听指定的 HDU IPv4 地址和 TCP 端口 15743，透明转至 ADU 的 `10.42.10.11:15743`。HTTPS 和 WSS 共用这条通道，TLS 由 ADU 终止。

ADU 的 PICO 驱动应通过 `PICO_PUBLIC_HOST` 或 `pico.public_host` 公布头显可访问的 HDU 地址，已配对的证书须包含该地址。转发验证只覆盖配对入口，实时位姿走 WebRTC 的 `teleop-pose` 数据通道。若能配对但收不到位姿，请另查头显与 ADU 的 ICE 连通性。

## 启停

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

## 离线验证

`python3 -B test_forward.py -v` 使用本机回环随机端口、临时 Unix 套接字和模拟的 SSH、curl。覆盖双向传输、重复启停、占用冲突和参数传递。

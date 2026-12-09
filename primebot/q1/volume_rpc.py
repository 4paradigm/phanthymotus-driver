"""Q1 volume control for vendor DDS and board-local Pulse output."""

import json
import os
from pathlib import Path
from subprocess import CalledProcessError, TimeoutExpired, run
import sys
from threading import Lock


class SpeakerError(Exception):
    pass


class RobotVolume:
    def __init__(self, domain, profile, timeout, *, pulse_sink=""):
        self.domain, self.profile, self.timeout = domain, profile, timeout
        self.pulse_sink = pulse_sink
        self.lock = Lock()

    def call(self, level):
        if not self.lock.acquire(blocking=False):
            raise SpeakerError("音量接口正在处理上一次请求")
        try:
            if self.pulse_sink:
                return self._call_pulse(level)
            return self._call_sdk(level)
        finally:
            self.lock.release()

    def _call_pulse(self, level):
        def pactl(*arguments):
            try:
                return run(["pactl", *arguments], capture_output=True, encoding="utf-8",
                           timeout=self.timeout, check=True).stdout
            except TimeoutExpired as exc:
                raise SpeakerError("Q1 本机音量接口超时，请先读取当前音量") from exc
            except CalledProcessError as exc:
                raise SpeakerError(f"Q1 本机音量接口失败：{exc.stderr.strip()[-240:]}") from exc

        if level is not None:
            pactl("set-sink-volume", self.pulse_sink, f"{level}%")
        try:
            sinks = json.loads(pactl("--format=json", "list", "sinks"))
            sink = next(item for item in sinks if item["name"] == self.pulse_sink)
            peak = max(channel["value"] for channel in sink["volume"].values())
            return round(100 * peak / 65536)  # PulseAudio PA_VOLUME_NORM.
        except (KeyError, ValueError, StopIteration, TypeError) as exc:
            raise SpeakerError(f"Q1 无法读取扬声器音量：{self.pulse_sink}") from exc

    def _call_sdk(self, level):
        # The canvas DDS profile may be restricted to loopback. Keep the robot's
        # vendor profile in another process so neither profile affects the other.
        env = os.environ.copy()
        env["ROS_LOCALHOST_ONLY"] = "0"
        env["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
        for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
            env.pop(key, None)
        command = [sys.executable, str(Path(__file__).resolve()), str(self.domain), str(self.timeout),
                   self.profile or "", str(level) if level is not None else ""]
        try:
            result = run(command, env=env, capture_output=True, encoding="utf-8", timeout=self.timeout * 2 + 8)
        except TimeoutExpired as exc:
            raise SpeakerError("Q1 音量接口超时，设置结果未知，请先读取当前音量") from exc
        if result.returncode:
            raise SpeakerError(f"Q1 音量服务进程失败：{result.stderr.strip()[-300:]}")
        try:
            reply = json.loads(result.stdout.splitlines()[-1])
        except (ValueError, IndexError) as exc:
            raise SpeakerError("Q1 音量服务未返回可读结果") from exc
        if "error" in reply:
            raise SpeakerError(reply["error"])
        level = reply.get("volume")
        if type(level) is not int or not 0 <= level <= 100:
            raise SpeakerError("Q1 音量服务返回了无效音量")
        return level


def volume_service(domain, timeout, profile, level):
    from contextlib import contextmanager
    import rclpy
    from aimdk_msgs.msg import CommonState
    from aimdk_msgs.srv import GetVolume, SetVolume
    from rclpy.signals import SignalHandlerOptions
    from sdk_network import vendor_node

    @contextmanager
    def plain_node():
        rclpy.init(args=[], domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("motus_q1_volume", start_parameter_services=False)
        try:
            yield node
        finally:
            node.destroy_node()
            rclpy.try_shutdown()

    if profile and profile != "-":
        if not Path(profile).is_file():
            raise SpeakerError(f"缺少 Q1 Fast DDS 配置：{profile}")
        os.environ["Q1_FASTDDS_PROFILE"] = profile
    try:
        ctx = plain_node() if profile == "-" else vendor_node("motus_q1_volume", domain)
        with ctx as node:
            srv = GetVolume if level is None else SetVolume
            name = srv.__name__
            client = node.create_client(srv, f"/aimdk_5Fmsgs/srv/{name}")
            if not client.wait_for_service(timeout_sec=timeout):
                raise SpeakerError(f"未发现 Q1 {name} 服务，请检查机器人的 ROS 域、开发者模式和网络")
            request = srv.Request()
            request.request.header.stamp = node.get_clock().now().to_msg()
            if level is not None:
                request.audio_volume = level
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
            if not future.done():
                raise SpeakerError(f"{name} 响应超时，结果未知")
            response = future.result()
            common = response.response
            if common.header.code or common.status.value in (
                CommonState.FAILURE, CommonState.ABORTED, CommonState.TIMEOUT, CommonState.INVALID
            ):
                raise SpeakerError(f"Q1 {name} 拒绝请求：{common.message or common.header.code}")
            return response.audio_volume
    except RuntimeError as exc:
        raise SpeakerError(f"Q1 网络未就绪：{exc}") from exc


if __name__ == "__main__":
    domain, timeout, profile, volume = sys.argv[1:]
    try:
        payload = {"volume": volume_service(int(domain), float(timeout), profile, int(volume) if volume else None)}
    except SpeakerError as exc:
        payload = {"error": str(exc)}
    print(json.dumps(payload, ensure_ascii=True))

"""Isolated vendor DDS client. Only LedStripCommand can be issued here."""
import os
import time
from pathlib import Path

from led import SERVICE, WORKER_TIMEOUT_S, result


def response_result(response):
    if response is None:
        return result("unknown", "服务返回空响应，灯效结果未知；不自动重试",
                      accepted=None, command_sent=True)
    header = response.header
    code, status = int(header.header.code), int(header.status.value)
    accepted = code == 0 and status == 1
    return result("accepted" if accepted else "rejected",
                  "官方服务已接受灯效请求；需现场确认显示" if accepted else "官方服务未接受灯效请求",
                  accepted=accepted, command_sent=True,
                  response={"code": code, "status": status, "message": header.message})


class LedTransport:
    def __init__(self, domain, stopping):
        from ament_index_python.packages import get_package_share_directory
        import rclpy
        from aimdk_msgs.srv import LedStripCommand

        profile = Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml"
        for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
            os.environ[key] = os.environ.get("Q1_FASTDDS_PROFILE", str(profile))
        self.rclpy, self.stopping = rclpy, stopping
        self.service_type = LedStripCommand
        rclpy.init(domain_id=domain)
        self.node = rclpy.create_node(f"q1_led_{os.getpid()}", start_parameter_services=False)
        self.client = self.node.create_client(LedStripCommand, SERVICE)

    def info(self):
        # Discovery only; there is no official readback service for this strip.
        return {"service_ready": self.client.service_is_ready()}

    def execute(self, command, deadline):
        sent, future = False, None
        deadline = min(deadline, time.monotonic() + WORKER_TIMEOUT_S)
        try:
            end = min(deadline, time.monotonic() + 1)
            while not self.client.service_is_ready() and time.monotonic() < end and not self.stopping.is_set():
                self.rclpy.spin_once(self.node, timeout_sec=.05)
            if not self.client.service_is_ready():
                return result("unavailable", "LedStripCommand 服务不可用，本次未发送灯效")
            # Official endpoint matching can lag discovery. This only spins;
            # it does not resend commands or periodically refresh the LED.
            match_until = min(deadline, time.monotonic() + .2)
            while time.monotonic() < match_until and not self.stopping.is_set():
                self.rclpy.spin_once(self.node, timeout_sec=.02)
            if self.stopping.is_set() or time.monotonic() >= deadline:
                return result("rejected", "请求已取消或过期，本次未发送灯效")
            request = self.service_type.Request()
            request.request.header.stamp = self.node.get_clock().now().to_msg()
            for name, value in command.items():
                setattr(request, name, value)
            # Be conservative if call_async raises after sending to middleware.
            sent = True
            future = self.client.call_async(request)
            end = min(deadline, time.monotonic() + WORKER_TIMEOUT_S)
            while not future.done() and time.monotonic() < end and not self.stopping.is_set():
                self.rclpy.spin_once(self.node, timeout_sec=.05)
            if not future.done():
                return result("unknown", "灯效请求已发送但未收到响应，结果未知；不自动重试",
                              accepted=None, command_sent=True)
            return response_result(future.result())
        except Exception as exc:
            return result("unknown" if sent else "unavailable", f"灯光接口异常：{type(exc).__name__}；不自动重试",
                          accepted=None if sent else False, command_sent=None if sent else False)
        finally:
            if future is not None and not future.done():
                future.cancel()
                self.client.remove_pending_request(future)

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def run_worker(domain, channel, stopping):
    from common import logsafe
    logsafe.install(check_fd=False)
    transport = None
    try:
        transport = LedTransport(domain, stopping)
        channel.send({"event": "ready"})
        while not stopping.is_set() and transport.rclpy.ok():
            transport.rclpy.spin_once(transport.node, timeout_sec=.05)
            if channel.poll():
                request = channel.recv()
                command = request["command"]
                data = transport.info() if command is None else transport.execute(command, request["deadline"])
                channel.send({"event": "result", "data": data})
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        try:
            channel.send({"event": "error", "message": f"灯光 DDS 错误：{type(exc).__name__}"})
        except (OSError, EOFError):
            pass
    finally:
        if transport is not None:
            transport.close()
        channel.close()

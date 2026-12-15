"""Non-blocking Q1 chest-light client on the shared vendor DDS node."""
import time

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
    def __init__(self, node, send):
        from aimdk_msgs.srv import LedStripCommand

        self.node = node
        self.send = send
        self.service_type = LedStripCommand
        self.client = node.create_client(LedStripCommand, SERVICE)
        self.pending = None

    def handle(self, rid, command, deadline):
        """Submit once and let the link's normal spin service the response."""
        submitted = False
        try:
            ready = self.client.service_is_ready()
            if command is None:
                data = {"service_ready": ready}
            elif self.pending is not None:
                data = result("busy", "上一个灯光请求正在处理，本次未排队")
            elif not ready:
                data = result("unavailable", "LedStripCommand 服务不可用，本次未发送灯效")
            else:
                request = self.service_type.Request()
                request.request.header.stamp = self.node.get_clock().now().to_msg()
                for name, value in command.items():
                    setattr(request, name, value)
                now = time.monotonic()
                if now >= deadline:
                    data = result("rejected", "请求已过期，本次未发送灯效")
                else:
                    submitted = True
                    future = self.client.call_async(request)
                    self.pending = (rid, future, min(deadline, now + WORKER_TIMEOUT_S))
                    return
        except Exception as exc:
            data = result("unknown" if submitted else "unavailable", f"灯光接口异常：{type(exc).__name__}",
                          accepted=None if submitted else False, command_sent=None if submitted else False)
        self.send(("reply", rid, data))

    def tick(self):
        if self.pending is None:
            return
        rid, future, deadline = self.pending
        try:
            if time.monotonic() >= deadline:
                if not future.done():
                    future.cancel()
                    self.client.remove_pending_request(future)
                data = result("unknown", "灯效请求已发送，未在时限内确认回执，不自动重试", accepted=None, command_sent=True)
            elif future.done():
                data = response_result(future.result())
            else:
                return
        except Exception as exc:
            data = result("unknown", f"灯光回执异常：{type(exc).__name__}", accepted=None, command_sent=True)
        self.pending = None
        self.send(("reply", rid, data))

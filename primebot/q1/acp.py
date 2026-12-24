"""Release Q1 completion reporting after the MCP request has been served."""
import logging
from threading import Thread

from common.snapshot_archive import acp_notify


def _report_completion(receiver, action_id, tool_name, action, on_terminal=None):
    # The vendor worker owns the only writer after acceptance. EOF also reports
    # a reader-process exit to Core, which is waiting in a separate process.
    with receiver:
        try:
            result = receiver.recv()
        except (EOFError, OSError):
            result = {"state": "failed", "busy": False, "action": action,
                      "message": "Q1 厂家连接在返回动作结果前退出"}
        finally:
            # Release local resources before waiting for Core to acknowledge ACP.
            if on_terminal is not None:
                try:
                    on_terminal(action_id)
                except Exception:
                    logging.getLogger(__name__).exception("Q1 terminal cleanup failed for %s", action_id)
    status = {"completed": "completed", "stopped": "cancelled", "failed": "error"}[result["state"]]
    acp_notify(action_id, status, result, tool_name, verify_ack=True)


class PipeAction(str):
    """An accepted action whose terminal result arrives on *receiver*.

    The runtime hands the action_id back through ``response_sent`` once the MCP
    reply carrying it is written; only then may the ACP event be sent. Each card
    subclasses it so its ``response_sent`` recognises only its own actions.
    """

    response_mark = "q1_action_accepted"

    def __new__(cls, action_id, receiver, tool_name, action):
        value = super().__new__(cls, action_id)
        value.completion = (receiver, action_id, tool_name, action)
        return value

    def notify_completion(self, on_terminal=None):
        args = (*self.completion, on_terminal)
        try:
            Thread(target=_report_completion, args=args, daemon=False).start()
        except RuntimeError:
            _report_completion(*args)


class LocoAction(PipeAction):
    """A locomotion action (``loco`` or ``loco_relative_move``)."""


class WaistAction(PipeAction):
    """A ``waist`` turn or center: reported back in BIPED_WALK_RUN, or on arrival while held."""

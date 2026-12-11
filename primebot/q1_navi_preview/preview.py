"""Q1 canvas card backed by ActuCore navi's local navigation policy."""

from .vendor.plugins.navi import NaviPlugin

CARD_NAME = "q1_navi_preview"
PLAN_TOPIC = "/primebot_q1/navi_preview/plan"
VIEW_TOPIC = "/primebot_q1/navi_preview/view"
PREVIEW_SCHEMA = "motus.navi_preview/1"


class NavigationPreview(NaviPlugin):
    def __init__(self, executor):
        super().__init__({"topic": PLAN_TOPIC, "view_topic": VIEW_TOPIC}, executor)

    @staticmethod
    def _preview_outputs():
        return [
            {"topic": PLAN_TOPIC, "format": "data/json", "desc": "Planned twist for inspection"},
            {"topic": VIEW_TOPIC, "format": "image/jpeg", "desc": "Navigation overlay"},
        ]

    def get_tools(self):
        definition, = super().get_tools()
        definition["name"] = CARD_NAME
        definition["description"] = "Q1 视觉导航预览。输出规划速度和调试画面。"
        definition["inputSchema"].pop("x-completion", None)
        definition["topic_out"] = self._preview_outputs()
        return [definition]

    def dispatch(self, action, args):
        return super().dispatch("info" if action == CARD_NAME else action, args)

    def _start_impl(self, args):
        if args.get("control_interface"):
            return self._error("导航预览卡不接受底盘控制接口")
        return super()._start_impl(args)

    def _role_of(self, topic):
        if topic.endswith("/camera_rgb"):
            return "image"
        return super()._role_of(topic)

    def _info(self):
        return {**super()._info(), "preview_only": True, "topic_out": self._preview_outputs()}

    def _navigate_to(self, args):
        result = super()._navigate_to(args)
        result.pop("action_id", None)
        return result

    def _post_acp(self, action_id, status, result):
        # A preview reports its outcome via info and the overlay.
        pass

    def _command_message(self, values, now, _obs_ms):
        self._seq += 1
        return {
            "schema": PREVIEW_SCHEMA,
            "seq": self._seq,
            "stamp_ms": int(now * 1000),
            "target": self._state.target,
            "planned_twist": list(values),
        }

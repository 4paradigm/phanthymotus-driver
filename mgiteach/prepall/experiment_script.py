"""Report a staged upload without opening, importing or running its contents."""
from pathlib import Path

from common import file_intake
from common.vendor_runtime import tool


class ScriptCard:
    name = PREFIX = "experiment_script"
    stopped = False

    def start(self):
        self.stopped = False

    def stop(self):
        self.stopped = True

    def get_tool(self):
        return tool(self.name, "processor", "Upload an experiment script to temporary driver storage only", {
            "type": "object", "required": ["action", "script_file"],
            "properties": {
                "action": {"type": "string", "enum": ["check_upload"]},
                "script_file": {
                    "type": "string", "format": "file", "uploadTo": "mcp",
                    "x-drop-file": True, "maxBytes": file_intake.DEFAULT_MAX_BYTES,
                    "description": "Drop or choose one script. Check upload only, never execute.",
                },
            },
        })

    def dispatch(self, action, args):
        if action == "config":
            return {"state": "unsupported"}
        if action in ("start", "stop", "info"):
            if action != "info":
                getattr(self, action)()
            return {"state": "idle" if self.stopped else "ready", "busy": False}
        if self.stopped or action != "check_upload":
            raise ValueError("脚本卡已停止或操作不支持")
        raw = args.get("script_file")
        if not isinstance(raw, str) or not raw:
            raise ValueError("请先上传实验脚本")
        path = Path(raw)
        root = Path(file_intake.DEFAULT_BASE_DIR).resolve()
        try:
            if not path.is_absolute() or path.resolve(strict=True) != path:
                raise ValueError
            parts = path.relative_to(root).parts
            if len(parts) != 3 or not parts[1].startswith("script-") or not path.is_file():
                raise ValueError
            size = path.stat().st_size
            if not 0 < size <= file_intake.DEFAULT_MAX_BYTES:
                raise ValueError
        except (OSError, RuntimeError, ValueError):
            raise ValueError("文件无效或已过期，请重新上传") from None
        return {"name": path.name, "bytes": size, "path": str(path), "message": "已暂存，未执行"}

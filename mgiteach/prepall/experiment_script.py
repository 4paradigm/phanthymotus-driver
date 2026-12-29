"""Report a staged upload without opening, importing or running its contents."""
from pathlib import Path
from threading import Lock
from uuid import uuid4

from common import file_intake
from common.vendor_runtime import tool


# All uploads enter through the single driver process's ThreadingHTTPServer.
_upload_lock = Lock()


def store_script(stream, filename, base_dir, *, max_bytes, subdir):
    # Client-generated subdirectories and dates must not bypass name conflicts.
    name = file_intake.safe_filename(filename).rstrip(".")
    key = name.casefold()
    with _upload_lock:
        for path in Path(base_dir).glob("*/script-*/*"):
            if path.name.rstrip(".").casefold() == key:
                raise file_intake.IntakeError("已有同名脚本，请改名后上传", status=409)
        return file_intake.store_stream(stream, name, base_dir, max_bytes=max_bytes,
                                        subdir="script-" + uuid4().hex)


def serve_script_upload(handler):
    return file_intake.serve_upload(handler, retention_days=0, store=store_script)


class ScriptCard:
    name = PREFIX = "experiment_script"
    stopped = False

    def start(self):
        self.stopped = False

    def stop(self):
        self.stopped = True

    def get_tool(self):
        return tool(self.name, "actuator", "Upload an experiment script to driver storage without overwriting existing scripts", {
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
            raise ValueError("文件无效或不存在，请重新上传") from None
        return {"name": path.name, "bytes": size, "path": str(path), "message": "已保存，未执行"}

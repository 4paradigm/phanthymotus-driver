"""Check staged uploads locally or submit an explicitly selected script to ISW."""
from pathlib import Path
from threading import Lock
from unicodedata import normalize
from uuid import uuid4

from common import file_intake
from common.vendor_runtime import tool
from schemas import RESOURCE_DECK, _str_select


# Estimated local bound: URL encoding can triple the file size. Not a measured ISW limit.
SCRIPT_MAX_BYTES = 2 * 1024

# All uploads enter through the single driver process's ThreadingHTTPServer.
_upload_lock = Lock()


def _check_available(root, name, current=None):
    key = normalize("NFC", name).casefold()
    for path in root.glob("*/script-*/*"):
        if path != current and normalize("NFC", path.name.rstrip(".")).casefold() == key:
            raise file_intake.IntakeError("已有同名脚本，请使用其他名称", status=409)


def store_script(stream, filename, base_dir, *, max_bytes, subdir):
    # Client-generated subdirectories and dates must not bypass name conflicts.
    name = file_intake.safe_filename(filename).rstrip(".")
    with _upload_lock:
        _check_available(Path(base_dir), name)
        return file_intake.store_stream(stream, name, base_dir, max_bytes=max_bytes,
                                        subdir="script-" + uuid4().hex)


def _script_size(path, root):
    try:
        parts = path.relative_to(root).parts
        if len(parts) != 3 or not parts[1].startswith("script-"):
            return None
        if path.resolve(strict=True) != path or not path.is_file():
            return None
        size = path.stat().st_size
        return size if 0 < size <= file_intake.DEFAULT_MAX_BYTES else None
    except (OSError, RuntimeError, ValueError):
        return None


def _upload_id(path):
    return path.parent.parent.name + "/" + path.parent.name


def _find_upload(root, args):
    # Caller holds the upload lock through lookup and mutation.
    for path in root.glob("*/script-*/*"):
        if path.name == args.get("name") and _upload_id(path) == args.get("upload_id"):
            if _script_size(path, root) is not None:
                return path
    raise ValueError("脚本不存在或已变更，请刷新列表")


def _delete_script(root, args):
    if args.get("confirm") is not True:
        raise ValueError("请先确认删除脚本")
    with _upload_lock:
        path = _find_upload(root, args)
        try:
            path.unlink()
        except OSError:
            raise ValueError("删除脚本失败，请刷新列表后重试") from None
        return {"deleted": path.name, "upload_id": _upload_id(path)}


def _rename_script(root, args):
    raw = args.get("new_name")
    name = normalize("NFC", raw.strip()) if isinstance(raw, str) else ""
    if (not name or name.endswith(".") or len(name.encode("utf-8")) > 200
            or file_intake.safe_filename(name, fallback="") != name):
        raise ValueError("请输入有效的文件名，不能包含路径或以点结尾，最长 200 字节")
    with _upload_lock:
        path = _find_upload(root, args)
        try:
            _check_available(root, name, current=path)
            path.rename(path.with_name(name))
        except file_intake.IntakeError as exc:
            raise ValueError(str(exc)) from None
        except OSError:
            raise ValueError("重命名失败，请刷新列表后重试") from None
        return {"name": name, "upload_id": _upload_id(path)}


def _scripts(root):
    with _upload_lock:
        files = []
        for path in root.glob("*/script-*/*"):
            size = _script_size(path, root)
            if size is not None:
                files.append((path, size))
        return files


class ScriptCard:
    name = PREFIX = "experiment_script"
    stopped = False

    def __init__(self, backend=None, acp_timeout=180):
        self.backend = backend
        self.acp_timeout = acp_timeout

    def response_sent(self, action_id):
        if self.backend is not None:
            self.backend.response_sent(action_id)

    def start(self):
        self.stopped = False

    def stop(self):
        self.stopped = True

    def get_tool(self):
        return tool(self.name, "actuator", "List, rename or delete uploaded scripts, check an upload or run a trusted script by filename.", {
            "type": "object", "required": ["action"],
            "x-action-params": {
                "check_upload": {"params": ["script_file"], "required": ["script_file"], "readOnly": True},
                "list": {"params": [], "required": [], "readOnly": True},
                "rename": {"params": ["name", "upload_id", "new_name"], "required": ["name", "upload_id", "new_name"]},
                "delete": {"params": ["name", "upload_id", "confirm"], "required": ["name", "upload_id", "confirm"]},
                "run_script": {"params": ["name"], "required": ["name"]},
            },
            "x-resource": RESOURCE_DECK,
            "x-is-dangerous": True,
            "x-completion": {"actions": ["run_script"], "timeout": self.acp_timeout},
            "properties": {
                "action": _str_select([
                    ("check_upload", "Check upload"),
                    ("list", "List uploaded scripts"),
                    ("run_script", "Run script on instrument"),
                    ("rename", "Rename a local upload"),
                    ("delete", "Delete a confirmed local upload"),
                ], "Only run_script sends content to ISW", default="check_upload"),
                "name": {"type": "string", "description": "Full uploaded filename including extension."},
                "new_name": {"type": "string", "description": "New filename including extension."},
                "upload_id": {"type": "string", "description": "Upload identifier returned by list."},
                "confirm": {"type": "boolean", "default": False, "description": "Explicit confirmation of deletion."},
                "script_file": {
                    "type": "string", "format": "file", "uploadTo": "mcp",
                    "x-drop-file": True, "maxBytes": SCRIPT_MAX_BYTES,
                    "description": "Drop or choose one script. Only run trusted files.",
                },
            },
        })

    def dispatch(self, action, args):
        if action == "config":
            return {"state": "unsupported"}
        if action in ("start", "stop", "info"):
            if action != "info":
                getattr(self, action)()
            configured = self.backend is not None and self.backend.is_configured()
            if not self.stopped and not configured:
                return {"state": "error", "configured": False, "busy": False,
                        "error": "尚未配置 ISW 地址，仅本地功能可用"}
            return {"state": "idle" if self.stopped else "ready", "configured": configured, "busy": False}
        if self.stopped or action not in ("check_upload", "list", "run_script", "rename", "delete"):
            raise ValueError("脚本卡已停止或操作不支持")
        root = Path(file_intake.DEFAULT_BASE_DIR).resolve()
        if action == "rename":
            return _rename_script(root, args)
        if action == "delete":
            return _delete_script(root, args)
        if action == "list":
            items = [{"name": path.name, "bytes": size, "date": path.parent.parent.name, "upload_id": _upload_id(path)}
                     for path, size in _scripts(root)]
            items.sort(key=lambda row: row["name"].casefold())
            items.sort(key=lambda row: row["date"], reverse=True)
            return {"total": len(items), "scripts": items}
        if action == "run_script" and "name" in args:
            name = args["name"]
            if not isinstance(name, str) or not name.strip() or "/" in name or "\\" in name:
                raise ValueError("请输入完整脚本文件名（含扩展名）")
            key = normalize("NFC", name.strip()).casefold()
            matches = [path for path, _ in _scripts(root) if normalize("NFC", path.name).casefold() == key]
            if not matches:
                raise ValueError("未找到该脚本，请刷新脚本列表并核对文件名")
            if len(matches) != 1:
                raise ValueError("存在多个同名脚本，无法执行")
            path = matches[0]
        else:
            # Older clients send the validated upload receipt instead of a name.
            raw = args.get("script_file")
            if not isinstance(raw, str) or not raw:
                raise ValueError("请输入脚本名称" if action == "run_script" else "请先上传实验脚本")
            path = Path(raw)
        size = _script_size(path, root)
        if size is None:
            raise ValueError("文件无效或不存在，请重新上传")
        # Keep older, larger uploads visible for local management only.
        if size > SCRIPT_MAX_BYTES:
            raise ValueError("脚本超过当前 2 KiB 限制，不能提交")
        if action == "run_script":
            if self.backend is None:
                raise ValueError("尚未配置 ISW")
            return self.backend.run_script(path)
        return {"name": path.name, "bytes": size, "path": str(path), "message": "已保存，未执行"}

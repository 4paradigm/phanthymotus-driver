"""Read-only JPEG monitor for saved S10 occupancy maps."""

import io
import threading
import time

from common.vendor_runtime import action_schema, tool


def grid_jpeg(data):
    from PIL import Image

    with Image.open(io.BytesIO(data), formats=["PPM"]) as grid:
        if grid.mode != "L" or grid.width * grid.height > 16 * 1024 * 1024:
            raise ValueError("INVALID_GRID")
        grid.thumbnail((1280, 1280), Image.Resampling.NEAREST)
        output = io.BytesIO()
        grid.save(output, "JPEG", quality=93)
        return output.getvalue()


class SavedMapView:
    PREFIX = "map_view"

    def __init__(self, source, namespace, nodes):
        self.source = source
        self.nodes = nodes
        self.outputs = [{"topic": "/" + "/".join(filter(None, (namespace.strip("/"), self.PREFIX))),
                         "format": "image/jpeg"}]
        self._lock = threading.Lock()
        self._cancel = threading.Event()
        self._thread = None
        self._publisher = None
        self._requested = ""
        self._map = None
        self._error = None

    def get_tool(self):
        schema = action_schema({"start": (["map_name"], "Preview a saved occupancy map"),
                                "stop": ([], "Stop the preview"), "info": ([], "Preview status")},
                               {"map_name": {"type": "string", "description": "Exact saved map name; blank follows the active map."}})
        return tool(self.PREFIX, "sensor", "S10 Pro saved occupancy map (2D)", schema, topic_out=self.outputs)

    def start(self):
        pass

    def stop(self):
        with self._lock:
            self._cancel.set()
            self._map = None
            self._error = None

    def dispatch(self, action, args):
        if action == "stop":
            self.stop()
        with self._lock:
            if action in ("start", self.PREFIX):
                name = args.get("map_name", "")
                if not isinstance(name, str):
                    return {"ok": False, "code": "INVALID_MAP_NAME"}
                if self.nodes is None:
                    return {"ok": False, "code": "ROS_UNAVAILABLE"}
                if self._thread and self._thread.is_alive():
                    if self._cancel.is_set() or self._requested != name.strip():
                        return {"ok": False, "code": "PREVIEW_BUSY", "error": "Stop the preview and retry shortly."}
                else:
                    from sensor_msgs.msg import CompressedImage

                    if self._publisher is None:
                        self._publisher = self.nodes.bridge.create_publisher(
                            self.PREFIX, self.outputs[0]["topic"], CompressedImage)
                    self._requested = name.strip()
                    self._cancel.clear()
                    self._thread = threading.Thread(target=self._stream, args=(CompressedImage,), daemon=True)
                    self._thread.start()
            elif action not in ("stop", "info"):
                return {"ok": False, "code": "INVALID_ACTION"}
            running = bool(self._thread and self._thread.is_alive() and not self._cancel.is_set())
            return {"state": "running" if running else "stopped", "map_name": self._map,
                    "error": self._error, "topic_out": self.outputs}

    def _stream(self, message_type):
        refresh_at = 0
        jpeg = None
        name = None
        while not self._cancel.is_set():
            if time.monotonic() >= refresh_at:
                error = None
                try:
                    name, data = self.source.saved_grid(self._requested)
                    jpeg = grid_jpeg(data)
                except ValueError as exc:
                    error = str(exc) if str(exc) in {"MAP_UNAVAILABLE", "INVALID_MAP_NAME", "GRID_UNAVAILABLE"} else "INVALID_GRID"
                except (OSError, SyntaxError):
                    error = "INVALID_GRID"
                if error:
                    name, jpeg = None, None
                refresh_at = time.monotonic() + 10
                with self._lock:
                    if self._cancel.is_set():
                        return
                    self._map, self._error = name, error
            if jpeg is not None:
                with self._lock:
                    if self._cancel.is_set():
                        return
                    frame = message_type()
                    stamp = time.time_ns()
                    frame.header.frame_id = "map"
                    frame.header.stamp.sec, frame.header.stamp.nanosec = divmod(stamp, 10**9)
                    frame.format, frame.data = "jpeg", jpeg
                    self._publisher.publish(frame)
            self._cancel.wait(1)

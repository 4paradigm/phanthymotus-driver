"""Isolated ROS2 process for Q5 D455 capture and media encoding."""

from __future__ import annotations

import copy
import multiprocessing as mp
import os
import queue
import threading
import time
import uuid

import camera_specs
import head_body_mount


class CameraWorker:
    """Keep camera subscriptions/NumPy work out of the Q5 control process."""

    def __init__(self, configs: dict):
        self._ctx = mp.get_context("spawn")
        self._commands = self._ctx.Queue()
        self._media = self._ctx.Queue(maxsize=12)
        self._camera_info_queue = self._ctx.Queue(maxsize=4)
        self._configs = copy.deepcopy(configs or {})
        self._namespace = str(self._configs.get("namespace") or "q5")
        self._mount_epoch = str(self._configs.get("mount_epoch") or uuid.uuid4().hex)
        self._configs["mount_epoch"] = self._mount_epoch
        self._body_mount_topic = f"/{self._namespace}/camera/depth/body_mount"
        self._process = None
        self._running = False
        # Parent-process cache of the same JPEG frames forwarded to the media
        # bridge. Other cards can consume this proven camera path instead of
        # adding a separate raw ROS subscription.
        self._latest_frames = {}
        self._frame_sequences = {}
        self._latest_camera_info = None
        self._latest_body_mount_status = None
        plugins_cfg = self._configs.get("plugins") or {}
        rgb_cfg = plugins_cfg.get("camera_rgb") or {}
        remote_start = rgb_cfg.get("remote_start") if isinstance(rgb_cfg, dict) else {}
        if not isinstance(remote_start, dict):
            remote_start = {}
        self._color_profile = str(remote_start.get("color_profile") or "")
        depth_cfg = plugins_cfg.get("camera_depth") or {}
        self._depth_frame_id = str(
            (depth_cfg.get("frame_id") if isinstance(depth_cfg, dict) else None)
            or head_body_mount.DEFAULT_CHILD_FRAME
        )
        self._frame_ready = threading.Condition()

    def latest_camera_info(self) -> dict | None:
        with self._frame_ready:
            return dict(self._latest_camera_info) if self._latest_camera_info else None

    def color_profile(self) -> str:
        return self._color_profile

    def namespace(self) -> str:
        return self._namespace

    def mount_epoch(self) -> str:
        return self._mount_epoch

    def body_mount_topic(self) -> str:
        return self._body_mount_topic

    def depth_frame_id(self) -> str:
        return self._depth_frame_id

    def latest_body_mount_status(self) -> dict | None:
        with self._frame_ready:
            return (
                dict(self._latest_body_mount_status)
                if self._latest_body_mount_status else None
            )

    def start(self):
        if self._running:
            return
        self._process = self._ctx.Process(
            target=_run_camera_worker,
            args=(self._commands, self._media, self._camera_info_queue, self._configs),
            name="q5_camera_worker", daemon=True,
        )
        self._process.start()
        self._running = True
        print(f"[CameraWorker] subprocess started -> pid={self._process.pid}", flush=True)

    def command(self, kind: str, action: str):
        if self._running:
            try:
                self._commands.put_nowait({"kind": kind, "action": action})
            except Exception:
                pass

    def _record_camera_info(self, intrinsics) -> None:
        if isinstance(intrinsics, dict):
            with self._frame_ready:
                self._latest_camera_info = dict(intrinsics)
                self._frame_ready.notify_all()

    def drain(self, sender):
        """Forward only the newest frame per stream to the media bridge."""
        if getattr(self, "_camera_info_queue", None) is not None:
            while True:
                try:
                    item = self._camera_info_queue.get_nowait()
                except queue.Empty:
                    break
                if isinstance(item, dict):
                    self._record_camera_info(item.get("intrinsics"))
        newest = {}
        while True:
            try:
                frame = self._media.get_nowait()
            except queue.Empty:
                break
            if not isinstance(frame, dict) or not frame.get("kind"):
                continue
            if frame.get("kind") == "camera_info":
                self._record_camera_info(frame.get("intrinsics"))
                continue
            newest[frame["kind"]] = frame
        for frame in newest.values():
            kind = frame["kind"]
            with self._frame_ready:
                self._latest_frames[kind] = frame
                self._frame_sequences[kind] = self._frame_sequences.get(kind, 0) + 1
                if kind == "depth_zlib" and isinstance(frame.get("body_mount_status"), dict):
                    self._latest_body_mount_status = dict(frame["body_mount_status"])
                self._frame_ready.notify_all()
            sender(frame)

    def wait_for_frame(self, kind: str, after_sequence: int | None = None,
                       timeout_s: float = 5.0):
        """Return a current worker frame and its monotonically increasing sequence.

        ``after_sequence`` requests a later frame, which is used by recording
        to avoid repeatedly writing the same cached JPEG.
        """
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        with self._frame_ready:
            if after_sequence is None and kind in self._latest_frames:
                return self._latest_frames[kind], self._frame_sequences.get(kind, 0)
            baseline = self._frame_sequences.get(kind, 0) if after_sequence is None else after_sequence
            while self._frame_sequences.get(kind, 0) <= baseline:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None, self._frame_sequences.get(kind, 0)
                self._frame_ready.wait(timeout=remaining)
            return self._latest_frames.get(kind), self._frame_sequences.get(kind, 0)

    def stop(self):
        if not self._running:
            return
        try:
            self._commands.put_nowait("shutdown")
            self._process.join(timeout=5)
        except Exception:
            pass
        if self._process and self._process.is_alive():
            self._process.terminate()
            self._process.join(timeout=2)
        self._running = False
        print("[CameraWorker] subprocess stopped", flush=True)


class CameraProxy:
    def __init__(self, config, worker: CameraWorker, kind: str):
        self._config = config
        self._worker = worker
        self._kind = kind
        self._running = False
        self._topic = str(config.get("topic", ""))
        self._format = {"rgb": "image/jpeg", "depth": "image/depth-zlib",
                        "pointcloud": "sensor/pointcloud"}[kind]

    def get_tool(self):
        card = {"rgb": "camera_rgb", "depth": "camera_depth",
                "pointcloud": "camera_pointcloud"}[self._kind]
        return {
            "name": card, "type": "sensor", "multiInstance": False,
            "description": "Q5 D455 live camera stream (isolated camera worker).",
            "inputSchema": {"type": "object", "properties": {
                "action": {"type": "string", "enum": ["start", "stop", "info"]},
            }, "required": ["action"], "additionalProperties": False},
            "topic_out": [{"topic": self._topic, "format": self._format}],
        }

    def start(self):
        if not self._running:
            self._worker.command(self._kind, "start")
            self._running = True

    def stop(self):
        if self._running:
            self._worker.command(self._kind, "stop")
            self._running = False

    def dispatch(self, action, args):
        del args
        if action == "start":
            self.start()
        elif action == "stop":
            self.stop()
        if action in ("start", "stop", "info"):
            result = {
                "state": "running" if self._running else "idle",
                "worker": "q5_camera_worker",
                "topic_out": [{"topic": self._topic, "format": self._format}],
            }
            if self._kind in ("rgb", "depth"):
                card = "camera_rgb" if self._kind == "rgb" else "camera_depth"
                extra = {}
                if self._kind == "depth":
                    extra = {
                        "namespace": self._worker.namespace(),
                        "mount_topic": self._worker.body_mount_topic(),
                        "mount_epoch": self._worker.mount_epoch(),
                        "frame_id": self._worker.depth_frame_id(),
                    }
                    result["body_mount_status"] = self._worker.latest_body_mount_status() or {
                        "topic": self._worker.body_mount_topic(),
                        "mode": "dynamic",
                        "parent_frame": head_body_mount.DEFAULT_PARENT_FRAME,
                        "child_frame": self._worker.depth_frame_id(),
                        "epoch": self._worker.mount_epoch(),
                        "status": "unavailable",
                        "reason": "waiting for first depth frame",
                        "accuracy_validated": False,
                    }
                declarations = camera_specs.safe_declare(
                    card,
                    self._topic,
                    self._format,
                    intrinsics=self._worker.latest_camera_info(),
                    color_profile=self._worker.color_profile(),
                    **extra,
                )
                if declarations:
                    result["camera_info"] = declarations
            return result
        return None


class _WorkerClient:
    """Thread-safe queue publisher for the isolated camera subprocess."""

    def __init__(self, media, camera_info_queue):
        self._media = media
        self._camera_info_queue = camera_info_queue
        self._lock = threading.Lock()

    @staticmethod
    def _put_dropping_oldest(target_queue, item) -> None:
        try:
            target_queue.put_nowait(item)
        except Exception:
            try:
                target_queue.get_nowait()
            except Exception:
                pass
            try:
                target_queue.put_nowait(item)
            except Exception:
                pass

    def publish_media(self, frame):
        with self._lock:
            if isinstance(frame, dict) and frame.get("kind") == "camera_info":
                self._put_dropping_oldest(self._camera_info_queue, frame)
            else:
                self._put_dropping_oldest(self._media, frame)

    def snapshot(self):
        return {"joints": {}}


def _run_camera_worker(commands, media, camera_info_queue, configs):
    # ``spawn`` starts a fresh interpreter, so it does not inherit the parent
    # process's atomic Docker-log writer.
    from common import logsafe
    logsafe.install(check_fd=False)
    os.environ["ROS_DOMAIN_ID"] = str(os.environ.get("ROS_DOMAIN_ID", "211"))
    os.environ["RMW_IMPLEMENTATION"] = os.environ.get("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
    import rclpy
    import rclpy.executors
    from legacy_device import CameraDepthPlugin, CameraPointCloudPlugin, CameraRgbPlugin

    rclpy.init()
    executor = rclpy.executors.MultiThreadedExecutor(num_threads=3)
    client = _WorkerClient(media, camera_info_queue)
    namespace = str(configs.get("namespace", "q5"))
    mount_epoch = configs.get("mount_epoch")
    joint_state_unit = str(configs.get("joint_state_position_unit") or "radians")
    classes = {"rgb": CameraRgbPlugin, "depth": CameraDepthPlugin,
               "pointcloud": CameraPointCloudPlugin}
    plugins = {}
    config_names = {"camera_rgb": "rgb", "camera_depth": "depth",
                    "camera_pointcloud": "pointcloud"}
    for config_name, config in configs.get("plugins", {}).items():
        kind = config_names.get(config_name)
        if kind in classes:
            plugin_cfg = dict(config or {})
            if kind == "depth":
                if mount_epoch:
                    plugin_cfg.setdefault("mount_epoch", mount_epoch)
                plugin_cfg.setdefault("joint_state_position_unit", joint_state_unit)
            plugins[kind] = classes[kind](plugin_cfg, namespace, executor, client)
    for plugin in plugins.values():
        try:
            plugin.start()
        except Exception as exc:
            print(f"[CameraWorker] {type(plugin).__name__} start failed: {exc}", flush=True)

    running = True
    while running and rclpy.ok():
        try:
            while True:
                command = commands.get_nowait()
                if command == "shutdown":
                    running = False
                    break
                plugin = plugins.get(command.get("kind")) if isinstance(command, dict) else None
                if plugin is not None:
                    (plugin.start if command.get("action") == "start" else plugin.stop)()
        except queue.Empty:
            pass
        executor.spin_once(timeout_sec=0.02)
    for plugin in plugins.values():
        plugin.stop()
    executor.shutdown()
    rclpy.shutdown()

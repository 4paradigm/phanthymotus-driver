"""A3 snapshot card: reads LatestFrameCache, writes JPEG, one result envelope."""

import contextlib
import importlib
import json
import os
import queue
import threading
import time
import urllib.request
from types import SimpleNamespace

import pytest

JPEG = b"\xff\xd8fakejpegpayload\xff\xd9"


class Clock:
    """Injectable monotonic clock so frame age is deterministic in tests."""

    def __init__(self, now=1000.0):
        self.now = now

    def __call__(self):
        return self.now


@pytest.fixture
def snapshot():
    return importlib.import_module("agibot.A3.vision_capture")


@pytest.fixture
def latest_frames():
    return importlib.import_module("agibot.A3.latest_frames")


def make_card(snapshot, latest_frames, tmp_path, frame=JPEG, frame_age=0.5, **config):
    clock = Clock()
    cache = latest_frames.LatestFrameCache(clock=clock)
    nodes = SimpleNamespace(latest_frames=cache)
    card = snapshot.VisionCapturePlugin(
        nodes, {"output_dir": str(tmp_path / "cap"), **config})
    if frame is not None:
        assert cache.put(snapshot.FRAME_KEY, frame)
        clock.now += frame_age
    return card, cache, clock


def test_capture_writes_jpeg_and_reports_paths(snapshot, latest_frames, tmp_path):
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    result = card.dispatch("capture_photo", {})
    assert result["ok"] is True
    assert result["state"] == "captured"
    assert result["filename"].startswith("chest_front_d457_rgb_")
    assert result["filename"].endswith(".jpg")
    assert result["mime"] == "image/jpeg"
    assert result["size"] == len(JPEG)
    assert 0 <= result["frame_age_s"] <= 1.0
    path = tmp_path / "cap" / "photos" / result["filename"]
    assert path.read_bytes() == JPEG
    # 无点号开头的临时文件残留
    assert not any(p.name.startswith(".") for p in (tmp_path / "cap" / "photos").iterdir())


def test_card_registers_its_stream_and_needs_the_cache(snapshot, latest_frames, tmp_path):
    card, cache, _ = make_card(snapshot, latest_frames, tmp_path)
    assert cache.is_registered(snapshot.FRAME_KEY)
    # 换一个没人登记的 key 不会进缓存：缓存只复制被消费的流。
    assert cache.put("camera_head_left_fisheye", JPEG) is False
    # 没有帧缓存属于接线错误，构建时就该炸，而不是运行期空转。
    with pytest.raises(AttributeError):
        snapshot.VisionCapturePlugin(SimpleNamespace(), {"output_dir": str(tmp_path)})


def test_stale_cache_is_unavailable_instead_of_saving_old_frame(snapshot, latest_frames, tmp_path):
    card, cache, clock = make_card(
        snapshot, latest_frames, tmp_path,
        frame_age=snapshot.DEFAULT_MAX_FRAME_AGE_S + 5)
    result = card.dispatch("capture_photo", {})
    assert result["ok"] is False
    assert result["state"] == "error"
    assert result["code"] == "CAMERA_UNAVAILABLE"
    assert "过期" in result["message"]
    # 旧帧不能落盘：调用方会把存档当“刚拍的”
    assert not (tmp_path / "cap" / "photos").exists()
    info = card.dispatch("info", {})
    assert info["ok"] is True
    assert info["frame_available"] is True   # 缓存里确实有帧
    assert info["frame_fresh"] is False      # 但它已经不是“现在”
    assert info["max_frame_age_s"] == snapshot.DEFAULT_MAX_FRAME_AGE_S
    # 流恢复（新的单调时间戳）后拍照恢复
    assert cache.put(snapshot.FRAME_KEY, JPEG)
    clock.now += 0.01
    assert card.dispatch("capture_photo", {})["ok"] is True


def test_frame_from_the_future_is_unavailable(snapshot, latest_frames, tmp_path):
    card, _, clock = make_card(snapshot, latest_frames, tmp_path, frame_age=0.0)
    clock.now -= 5.0  # 时钟回退：时间戳比“现在”还晚
    result = card.dispatch("capture_photo", {})
    assert result["code"] == "CAMERA_UNAVAILABLE"
    assert "时间戳异常" in result["message"]


def test_max_frame_age_is_configurable(snapshot, latest_frames, tmp_path):
    strict, _, _ = make_card(snapshot, latest_frames, tmp_path,
                             frame_age=0.5, max_frame_age_s=0.1)
    assert strict.dispatch("capture_photo", {})["code"] == "CAMERA_UNAVAILABLE"
    default, _, _ = make_card(snapshot, latest_frames, tmp_path / "default",
                              frame_age=0.5)
    assert default.dispatch("capture_photo", {})["ok"] is True


def test_bad_jpeg_never_enters_the_cache(snapshot, latest_frames, tmp_path):
    card, cache, _ = make_card(snapshot, latest_frames, tmp_path, frame=None)
    # 准入在缓存：半张 JPEG 存不进去，卡片看到的是“暂无可用帧”。
    assert cache.put(snapshot.FRAME_KEY, b"\xff\xd8half-only") is False
    assert cache.age(snapshot.FRAME_KEY) is None
    result = card.dispatch("capture_photo", {})
    assert result["code"] == "CAMERA_UNAVAILABLE"


def test_capture_without_frame_is_unavailable_not_hanging(snapshot, latest_frames, tmp_path):
    card, _, _ = make_card(snapshot, latest_frames, tmp_path, frame=None)
    result = card.dispatch("capture_photo", {})
    assert result["ok"] is False
    assert result["code"] == "CAMERA_UNAVAILABLE"
    assert result["state"] == "error"


def test_capture_custom_name_rules(snapshot, latest_frames, tmp_path):
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    ok = card.dispatch("capture_photo", {"image_name": "demo_1"})
    assert ok["ok"] is True
    assert ok["filename"] == "demo_1.jpg"
    # 同名再拍：拒绝且不覆盖
    dup = card.dispatch("capture_photo", {"image_name": "demo_1"})
    assert dup["code"] == "FILE_EXISTS"
    assert dup["state"] == "error"
    assert (tmp_path / "cap" / "photos" / "demo_1.jpg").read_bytes() == JPEG
    # 非法名字（路径分隔符/扩展名/非 ASCII）；空串=留空自动命名，不算非法
    for bad in ("../evil", "a/b", "with.jpg", "有中文", ".hidden"):
        result = card.dispatch("capture_photo", {"image_name": bad})
        assert result["code"] == "INVALID_ARGUMENT", bad
        assert result["state"] == "error", bad
    auto = card.dispatch("capture_photo", {"image_name": ""})
    assert auto["ok"] is True and auto["filename"] != ""


def test_list_orders_newest_first_and_skips_tempfiles(snapshot, latest_frames, tmp_path):
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    first = card.dispatch("capture_photo", {"image_name": "older"})
    time.sleep(0.02)
    second = card.dispatch("capture_photo", {})
    # 一个未发布的临时文件不应出现在 list 里
    (tmp_path / "cap" / "photos" / ".draft.tmp").write_bytes(b"x")
    listed = card.dispatch("list", {})
    assert listed["ok"] is True
    names = [f["filename"] for f in listed["files"]]
    assert names == [second["filename"], "older.jpg"]
    assert listed["files"][0]["channel_reply_path"].endswith(second["filename"])


def test_delete_lifecycle(snapshot, latest_frames, tmp_path):
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    saved = card.dispatch("capture_photo", {"image_name": "gone"})
    assert card.dispatch("delete", {"name": saved["filename"]})["ok"] is True
    assert card.dispatch("delete", {"name": saved["filename"]})["code"] == "NOT_FOUND"
    assert card.dispatch("delete", {"name": "no-such.jpg"})["code"] == "NOT_FOUND"
    assert card.dispatch("delete", {"name": "not-a-jpeg.png"})["code"] == "INVALID_ARGUMENT"
    assert card.dispatch("delete", {"name": None})["code"] == "INVALID_ARGUMENT"


def test_info_reports_frame_and_last_capture(snapshot, latest_frames, tmp_path):
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    info = card.dispatch("info", {})
    assert info["ok"] is True
    assert info["frame_available"] is True
    assert info["frame_fresh"] is True
    assert info["stream"] == "chest_front_d457_rgb"
    assert info["last_capture"] is None
    card.dispatch("capture_photo", {})
    info = card.dispatch("info", {})
    assert info["last_capture"]["status"] == "captured"


def test_unknown_action_returns_none(snapshot, latest_frames, tmp_path):
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    # MCP 层把 None 翻成 -32601 Unknown tool；卡内不要再造一个错误形状。
    assert card.dispatch("move_base", {}) is None
    # start/stop 是 bundle 生命周期，不在 action table 里，但 dispatch 仍应答。
    assert card.dispatch("start", {}) == {"ok": True, "state": "ready"}
    # 二期录像现在合法：同步返回 queued，不是 None。
    rv = card.dispatch("record_video", {})
    assert rv["ok"] is True
    assert rv["state"] == "queued"
    card.response_sent(rv["action_id"])


def test_tool_contract(snapshot, latest_frames):
    card, _, _ = make_card(snapshot, latest_frames, __import__("pathlib").Path("/tmp/unused-cap"))
    tool = card.get_tool()
    assert tool["name"] == "vision_capture"
    assert tool["type"] == "actuator"  # 与 go1/g1 的 vision_capture 分类一致
    actions = tool["inputSchema"]["properties"]["action"]["enum"]
    assert actions == ["capture_photo", "list", "delete", "info", "record_video"]
    assert "record_video" in actions  # 二期录像
    assert "position" not in tool["inputSchema"]["properties"]  # 一期单机位
    # additionalProperties=false，别名必须在 schema 里申报，否则 MCP 层直接拒绝。
    assert tool["inputSchema"]["properties"]["photo_name"]["deprecated"] is True
    # 拍照同步返回路径，不申报 x-completion；录像走异步 ACP（x-completion）
    assert "x-completion" in tool["inputSchema"]


def test_schema_and_dispatch_share_the_action_table(snapshot, latest_frames, tmp_path):
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    schema = card.get_tool()["inputSchema"]
    actions = schema["properties"]["action"]["enum"]
    assert actions == list(snapshot.ACTIONS)
    assert set(schema["x-action-params"]) == set(actions)
    declared = set(schema["properties"])
    for name, spec in schema["x-action-params"].items():
        assert set(spec["params"]) <= declared, name
        assert callable(getattr(card, snapshot.ACTIONS[name]["handler"]))


def test_channel_reply_path_follows_env(snapshot, latest_frames, tmp_path, monkeypatch):
    channel_root = tmp_path / "channel"
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", str(channel_root))
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    result = card.dispatch("capture_photo", {"image_name": "chan"})
    assert result["channel_reply_path"] == str(channel_root / "photos" / "chan.jpg")
    monkeypatch.delenv("PHANTHY_CHANNEL_OUTPUT_DIR")
    result = card.dispatch("capture_photo", {"image_name": "chan2"})
    # 未配置通道目录时回退 /work 默认值——路径仍是相对存档目录的结构
    assert result["channel_reply_path"].endswith(os.path.join("photos", "chan2.jpg"))


def test_photo_name_alias_is_accepted(snapshot, latest_frames, tmp_path):
    # 过渡期：用过 photo_name 的调用方（as2w 口径）不至于直接报错。
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    assert card.dispatch("capture_photo", {"photo_name": "legacy"})["filename"] == "legacy.jpg"


# -- 录像生命周期：编码换成桩，只验卡片的接线（单路、取消、一次终态） --

class FakeAV:
    """Stands in for av_recording; each call blocks until the test releases it."""

    class RecordingHost:
        def __init__(self, **kwargs):
            self.kwargs = kwargs

    def __init__(self, outcome=None):
        self.entered = threading.Event()
        self.release = threading.Event()
        self.outcome = outcome or {"ok": True, "media_type": "video"}
        self.seen = []

    def record_av(self, host, session):
        self.host = host
        self.seen.append(session)
        self.entered.set()
        while not self.release.wait(0.01):
            if session.cancelled:
                return {"ok": False, "code": "RECORD_CANCELLED", "message": "cancelled"}
        return dict(self.outcome)


@pytest.fixture
def acp(monkeypatch):
    """Capture ACP terminal events at the HTTP client, whoever sends them."""
    sent = queue.Queue()

    def capture(request, *args, **kwargs):
        sent.put(json.loads(request.data))
        return contextlib.nullcontext()

    monkeypatch.setattr(urllib.request, "urlopen", capture)
    return sent


def test_recording_is_queued_then_reported_once(snapshot, latest_frames, tmp_path, monkeypatch, acp):
    av = FakeAV()
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: av)
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    queued = card.dispatch("record_video", {})
    assert queued["ok"] is True and queued["state"] == "queued"
    assert queued["requested_duration_s"] == snapshot.DEFAULT_RECORD_DURATION_S
    assert queued["include_audio"] is True
    card.response_sent(queued["action_id"])
    assert av.entered.wait(3)
    assert av.seen[0].duration_s == snapshot.DEFAULT_RECORD_DURATION_S
    av.release.set()
    event = acp.get(timeout=3)
    assert event["action_id"] == queued["action_id"]
    assert event["status"] == "completed" and event["tool"] == "vision_capture"
    assert acp.empty()


def test_factory_forwards_the_core_executor(snapshot, latest_frames, tmp_path):
    cache = latest_frames.LatestFrameCache()
    nodes = SimpleNamespace(latest_frames=cache)
    executor = object()
    card = snapshot.make_vision_capture(
        nodes, {"output_dir": str(tmp_path / "cap")}, executor=executor)
    assert card._executor is executor


def test_card_taps_the_device_audio_stream(snapshot, latest_frames, tmp_path, monkeypatch, acp):
    av = FakeAV()
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: av)
    cache = latest_frames.LatestFrameCache()
    nodes = SimpleNamespace(
        latest_frames=cache,
        register_audio_tap=lambda: "tap",
        unregister_audio_tap=lambda tap: None)
    card = snapshot.VisionCapturePlugin(nodes, {"output_dir": str(tmp_path / "cap")})
    queued = card.dispatch("record_video", {})
    assert av.entered.wait(3)
    assert callable(av.host.kwargs["audio_tap_register"])
    assert callable(av.host.kwargs["audio_tap_unregister"])
    card.response_sent(queued["action_id"])
    av.release.set()
    acp.get(timeout=3)


def test_completed_recording_event_has_file_metadata(snapshot, latest_frames, tmp_path, monkeypatch, acp):
    clip = tmp_path / "cap" / "videos" / "video_20261202_120000_000000.mp4"
    clip.parent.mkdir(parents=True)
    clip.write_bytes(b"mp4")
    av = FakeAV({"ok": True, "media_type": "video", "file_path": str(clip)})
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: av)
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    queued = card.dispatch("record_video", {})
    card.response_sent(queued["action_id"])
    assert av.entered.wait(3)
    av.release.set()
    event = acp.get(timeout=3)
    assert event["status"] == "completed"
    assert event["result"]["filename"] == clip.name
    assert event["result"]["channel_reply_path"].endswith(
        os.path.join("videos", clip.name))


def test_second_recording_is_refused_while_one_runs(snapshot, latest_frames, tmp_path, monkeypatch, acp):
    av = FakeAV()
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: av)
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    first = card.dispatch("record_video", {})
    card.response_sent(first["action_id"])
    assert av.entered.wait(3)
    busy = card.dispatch("record_video", {})
    assert busy["code"] == "RECORD_IN_PROGRESS" and busy["action_id"] == first["action_id"]
    av.release.set()
    assert acp.get(timeout=3)["status"] == "completed"


def test_stop_cancels_the_recording(snapshot, latest_frames, tmp_path, monkeypatch, acp):
    av = FakeAV()
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: av)
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    queued = card.dispatch("record_video", {})
    card.response_sent(queued["action_id"])
    assert av.entered.wait(3)
    stopped = card.stop()
    assert stopped["ok"] is True and stopped["action_id"] == queued["action_id"]
    event = acp.get(timeout=3)
    assert event["status"] == "cancelled"
    assert event["result"]["code"] == "RECORD_CANCELLED"
    assert card.stop() == {"ok": True, "state": "idle"}


def test_audio_option_is_validated(snapshot, latest_frames, tmp_path):
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    assert card.dispatch("record_video", {"include_audio": False})["code"] == "AUDIO_REQUIRED"
    assert card.dispatch("record_video", {"include_audio": "yes"})["code"] == "INVALID_AUDIO_OPTION"


def test_early_failure_waits_for_the_dispatch_response(snapshot, latest_frames, tmp_path, monkeypatch, acp):
    """A worker that fails before the response is sent must not emit ACP first."""
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: None)
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    queued = card.dispatch("record_video", {})
    time.sleep(0.1)
    assert acp.empty()  # nothing may beat the dispatch response
    card.response_sent(queued["action_id"])
    event = acp.get(timeout=3)
    assert event["status"] == "error"
    assert event["result"]["code"] == "AV_RECORD_FAILED"


def test_record_av_callbacks_exist_on_the_plugin(snapshot, latest_frames, tmp_path):
    # 卡片用这些属性组 RecordingHost；改名会在真机录像时才炸。
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    for name in ("_output_dir", "_camera_topic", "_audio_topic", "_executor",
                 "_terminate_encoder", "_remove_partial"):
        assert hasattr(card, name), name
    assert card._camera_topic == "/agibot_a3/camera_chest_front_d457_rgb"
    assert card._audio_topic == "/agibot_a3/mic/audio"

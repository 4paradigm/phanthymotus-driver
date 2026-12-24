"""A3 snapshot card: reads LatestFrameCache, writes JPEG, one result envelope."""

import contextlib
import importlib
import io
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
    module = importlib.import_module("agibot.A3.vision_capture")
    made = []

    original = module.VisionCapturePlugin

    def tracking(*args, **kwargs):
        card = original(*args, **kwargs)
        made.append(card)
        return card

    module.VisionCapturePlugin = tracking
    yield module
    # 每条用例结束前停掉还在跑的录像线程并等它退出。ACP 事件在线程退出之前
    # 送达，用例拿到事件就结束的话，线程会在 monkeypatch 撤销后继续执行
    # _record_av，把真实的 av_recording 导入 sys.modules，让后面的录像绕开替身。
    for card in made:
        session = card._recorder._active
        if session is None or session.finished:
            continue
        card.stop()
        session.thread.join(3)
    module.VisionCapturePlugin = original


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


def call_over_mcp(card, arguments=None):
    """Call ``vision_capture`` the way Agent Core does: through the real runtime.

    Goes through DriverBundle and make_handler, so the reply is the JSON Agent
    Core reads and the completion gate is released by the runtime's own code.
    Returns ``(reply, raw_text)``.
    """
    from common.vendor_runtime import DriverBundle, make_handler

    bundle = DriverBundle([card])
    handler_type = make_handler(lambda: bundle, "a3-test", "agibot-a3")
    handler = handler_type.__new__(handler_type)
    handler.path = "/mcp"
    body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                       "params": {"name": "vision_capture",
                                  "arguments": {"action": "record_video", **(arguments or {})}}}).encode()
    handler.headers = {"Content-Length": str(len(body))}
    handler.rfile = io.BytesIO(body)
    handler.wfile = io.BytesIO()
    handler.send_response = lambda *args, **kwargs: None
    handler.send_header = lambda *args, **kwargs: None
    handler.end_headers = lambda: None
    handler.do_POST()
    raw = handler.wfile.getvalue().decode()
    text = json.loads(raw)["result"]["content"][0]["text"]
    return json.loads(text), text


def admit(card, arguments=None):
    """Queue a recording over MCP; the runtime releases the gate once written."""
    reply, _ = call_over_mcp(card, arguments)
    assert reply["state"] == "queued", reply
    return reply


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


def test_unknown_action_returns_none(snapshot, latest_frames, tmp_path, monkeypatch, acp):
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    # MCP 层把 None 翻成 -32601 Unknown tool；卡内不要再造一个错误形状。
    assert card.dispatch("move_base", {}) is None
    # start/stop 是 bundle 生命周期，不在 action table 里，但 dispatch 仍应答。
    assert card.dispatch("start", {}) == {"ok": True, "state": "ready"}
    # 二期录像现在合法：同步返回 queued，不是 None。
    av = FakeAV()
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: av)
    rv = admit(card)
    assert rv["ok"] is True
    # 等工作线程进入替身再结束用例；否则它可能在 monkeypatch 撤销后才执行
    # _record_av，把真实的 av_recording 导入 sys.modules，污染后面的用例。
    assert av.entered.wait(3)
    av.release.set()
    assert acp.get(timeout=3)["status"] == "completed"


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

    # The card builds these before the host; the stand-in only keeps their
    # arguments so a test can check what the card wired up.
    @staticmethod
    def RosNodeInput(**kwargs):
        return SimpleNamespace(kwargs=kwargs)

    AudioBurstAssembler = object
    RECORD_START_DELAY_S = 1.2

    def __init__(self, outcome=None):
        self.entered = threading.Event()
        self.release = threading.Event()
        self.outcome = outcome or {"ok": True, "media_type": "video"}
        self.seen = []

    def record_av(self, host, session, **kwargs):
        self.host = host
        self.kwargs = kwargs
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
    queued, raw = call_over_mcp(card)
    assert queued["ok"] is True and queued["state"] == "queued"
    assert queued["requested_duration_s"] == snapshot.DEFAULT_RECORD_DURATION_S
    assert queued["include_audio"] is True
    assert "response_mark" not in raw and "_release_completion_gate" not in raw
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
    admit(card)
    assert av.entered.wait(3)
    source = av.host.kwargs["source"].kwargs
    assert callable(source["audio_tap_register"])
    assert callable(source["audio_tap_unregister"])
    av.release.set()
    acp.get(timeout=3)


def test_completed_recording_event_has_file_metadata(snapshot, latest_frames, tmp_path, monkeypatch, acp):
    clip = tmp_path / "cap" / "videos" / "video_20261202_120000_000000.mp4"
    clip.parent.mkdir(parents=True)
    clip.write_bytes(b"mp4")
    av = FakeAV({"ok": True, "media_type": "video", "file_path": str(clip)})
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: av)
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    admit(card)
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
    first = admit(card)
    assert av.entered.wait(3)
    busy = card.dispatch("record_video", {})
    assert busy["code"] == "RECORD_IN_PROGRESS" and busy["action_id"] == first["action_id"]
    av.release.set()
    assert acp.get(timeout=3)["status"] == "completed"


def test_stop_cancels_the_recording(snapshot, latest_frames, tmp_path, monkeypatch, acp):
    av = FakeAV()
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: av)
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    queued = admit(card)
    assert av.entered.wait(3)
    stopped = card.stop()
    assert stopped["ok"] is True and stopped["action_id"] == queued["action_id"]
    # The stop reply names the recording but is not an admission: the runtime
    # must find nothing marked in it, or it would release the next one's gate.
    from common.vendor_runtime import marked_strings
    assert marked_strings(stopped) == []
    event = acp.get(timeout=3)
    assert event["status"] == "cancelled"
    assert event["result"]["code"] == "RECORD_CANCELLED"
    assert card.stop() == {"ok": True, "state": "idle"}


def test_audio_option_is_validated(snapshot, latest_frames, tmp_path, monkeypatch, acp):
    av = FakeAV()
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: av)
    card, _, _ = make_card(snapshot, latest_frames, tmp_path)
    # 只录视频现在是合法请求。
    accepted = admit(card, {"include_audio": False})
    assert accepted["include_audio"] is False
    assert av.entered.wait(3)
    assert av.seen[0].include_audio is False
    assert av.kwargs["collect_audio"] is False
    # The input source has to be told too: with its default it would still open
    # the mic subscription and the audio tap for a video-only take.
    assert av.host.kwargs["source"].kwargs["collect_audio"] is False
    av.release.set()
    acp.get(timeout=3)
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


def test_the_recorder_receives_what_the_card_wires(snapshot, latest_frames, tmp_path,
                                                  monkeypatch, acp):
    # 卡片把话题、输出目录和音频 tap 交给录像模块；接错要在这里炸，而不是
    # 等真机录像。断言的是卡片实际交出去的内容（经录像替身），不是私有属性名。
    av = FakeAV()
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: av)

    def register():
        return "tap"

    cache = latest_frames.LatestFrameCache(clock=Clock())
    nodes = SimpleNamespace(latest_frames=cache, register_audio_tap=register,
                            unregister_audio_tap=lambda tap: None)
    out = tmp_path / "cap"
    card = snapshot.VisionCapturePlugin(nodes, {"output_dir": str(out)})
    admit(card)
    assert av.entered.wait(3)
    host = av.host.kwargs  # FakeAV's RecordingHost keeps what the card passed
    source = host["source"].kwargs  # and the input source keeps the topics
    assert source["camera_topic"] == "/agibot_a3/camera_chest_front_d457_rgb"
    assert source["audio_topic"] == "/agibot_a3/mic/audio"
    assert host["output_dir"] == out
    assert source["audio_tap_register"] is register
    # Cleanup and encoder termination belong to the session and the slot now;
    # the card no longer forwards them.
    assert "remove_partial" not in host and "terminate_encoder" not in host
    av.release.set()
    assert acp.get(timeout=3)["status"] == "completed"


# -- 需求一/二：画质租约、拾音源探测 --

def jpeg_with_size(width, height):
    sof = b"\xff\xc0\x00\x11\x08" + height.to_bytes(2, "big") + width.to_bytes(2, "big")
    return b"\xff\xd8" + sof + b"\x03" + b"\xff\xd9"


HQ_CONFIG = {"enabled": True, "max_dimension": 1280, "quality": 70, "fps": 15,
             "min_width": 1000, "wait_s": 0.2, "lease_s": 60,
             "stream": "chest_front_d457_rgb"}


def test_relay_lease_is_reference_counted_and_expires(tmp_path):
    card_mod = importlib.import_module("agibot.A3.vision_capture")
    path = tmp_path / "relay" / "hq.json"
    now = [1000.0]
    lease = card_mod.RelayLease(
        path, "chest_front_d457_rgb",
        {"max_dimension": 1280, "quality": 70, "fps": 15.0},
        lease_s=30, clock=lambda: now[0])
    lease.acquire()
    payload = json.loads(path.read_text())
    assert payload["streams"]["chest_front_d457_rgb"]["max_dimension"] == 1280
    assert payload["expires_at"] == pytest.approx(1030.0)
    lease.acquire()                    # 拍照录像同时持有
    lease.release()
    assert path.exists()               # 录像还在用
    lease.release()
    assert not path.exists()           # 最后一个租约释放后才撤销


def test_photo_waits_for_hq_and_reports_dimensions(snapshot, latest_frames, tmp_path):
    cache = latest_frames.LatestFrameCache()
    nodes = SimpleNamespace(latest_frames=cache)
    hq_path = tmp_path / "relay.json"
    card = snapshot.VisionCapturePlugin(
        nodes, {"output_dir": str(tmp_path / "cap"),
                "hq": {**HQ_CONFIG, "request_path": str(hq_path)}})
    assert cache.put(snapshot.FRAME_KEY, jpeg_with_size(1280, 720))
    result = card.dispatch("capture_photo", {})
    assert result["ok"] is True
    assert result["quality"] == "hq"
    assert (result["image_width"], result["image_height"]) == (1280, 720)
    assert not hq_path.exists()


def test_photo_falls_back_to_preview_when_hq_does_not_arrive(
        snapshot, latest_frames, tmp_path):
    cache = latest_frames.LatestFrameCache()
    nodes = SimpleNamespace(latest_frames=cache)
    hq_path = tmp_path / "relay.json"
    card = snapshot.VisionCapturePlugin(
        nodes, {"output_dir": str(tmp_path / "cap"),
                "hq": {**HQ_CONFIG, "request_path": str(hq_path), "wait_s": 0.05}})
    assert cache.put(snapshot.FRAME_KEY, jpeg_with_size(384, 216))
    result = card.dispatch("capture_photo", {})
    assert result["ok"] is True
    assert result["quality"] == "preview"
    assert (result["image_width"], result["image_height"]) == (384, 216)


class FakeMicRpc:
    def __init__(self, source):
        self.source = source
        self.set_calls = []

    def get_mic_source(self):
        return {"header": {"code": "0"}, "mic_source": self.source}

    def set_mic_source(self, source):
        self.set_calls.append(source)
        self.source = source


class TapHost:
    """register_audio_tap hands out one pre-loaded queue per call."""

    def __init__(self, samples):
        self.samples = samples
        self.calls = 0

    def register_audio_tap(self):
        tap = queue.Queue()
        chunks = self.samples[self.calls] if self.calls < len(self.samples) else []
        self.calls += 1
        for chunk in chunks:
            tap.put((time.time_ns(), chunk))
        return tap

    def unregister_audio_tap(self, tap):
        pass


def mic_nodes(frame_module, source, samples):
    host = TapHost(samples)
    return SimpleNamespace(
        latest_frames=frame_module.LatestFrameCache(), rpc=FakeMicRpc(source),
        register_audio_tap=host.register_audio_tap,
        unregister_audio_tap=host.unregister_audio_tap)


FAST_MIC = {"mic_probe": {"enabled": True, "window_s": 0.02, "settle_s": 0}}
SILENCE = b"\0\0" * 160
SIGNAL = b"\x20\x00" * 160


def test_probe_keeps_a_live_source(snapshot, latest_frames, tmp_path):
    nodes = mic_nodes(latest_frames, 1, [[SIGNAL]])
    card = snapshot.VisionCapturePlugin(nodes, {"output_dir": str(tmp_path), **FAST_MIC})
    probe = card._probe_mic()
    assert probe["audio_state"] == "ok"
    assert probe["audio_source"] == "external"
    assert probe["audio_switched"] is False
    assert nodes.rpc.set_calls == []


def test_probe_never_switches_away_from_an_active_card(snapshot, latest_frames, tmp_path):
    nodes = mic_nodes(latest_frames, 1, [[SILENCE], [SIGNAL]])
    nodes._mic_key = "ext_mic"
    card = snapshot.VisionCapturePlugin(nodes, {"output_dir": str(tmp_path), **FAST_MIC})
    probe = card._probe_mic()
    assert probe["audio_state"] == "no_signal"
    assert probe["audio_source"] == "external"
    assert probe["audio_switched"] is False
    assert nodes.rpc.set_calls == []


def test_probe_switches_when_the_current_source_is_silent(snapshot, latest_frames, tmp_path):
    nodes = mic_nodes(latest_frames, 0, [[SILENCE], [SIGNAL]])
    card = snapshot.VisionCapturePlugin(nodes, {"output_dir": str(tmp_path), **FAST_MIC})
    probe = card._probe_mic()
    assert probe["audio_state"] == "ok"
    assert probe["audio_source"] == "external"
    assert probe["audio_switched"] is True
    assert nodes.rpc.set_calls == [1]


def test_probe_reports_no_signal_when_both_sources_are_silent(snapshot, latest_frames, tmp_path):
    nodes = mic_nodes(latest_frames, 0, [[SILENCE], [SILENCE]])
    card = snapshot.VisionCapturePlugin(nodes, {"output_dir": str(tmp_path), **FAST_MIC})
    probe = card._probe_mic()
    assert probe["audio_state"] == "no_signal"
    assert probe["audio_source"] == "none"
    # Neither microphone works: the HAL is put back, so ASR is not left on the other one.
    assert probe["audio_switched"] is False
    assert nodes.rpc.source == 0
    assert nodes.rpc.set_calls == [1, 0]


def test_probe_restores_the_source_when_the_switch_fails_halfway(
        snapshot, latest_frames, tmp_path):
    nodes = mic_nodes(latest_frames, 0, [[SILENCE]])
    real_set = nodes.rpc.set_mic_source

    def flaky_set(source):
        if source == 1:
            nodes.rpc.source = 1  # the HAL applies it, but the reply never arrives
            raise TimeoutError("rpc timeout")
        return real_set(source)

    nodes.rpc.set_mic_source = flaky_set
    card = snapshot.VisionCapturePlugin(nodes, {"output_dir": str(tmp_path), **FAST_MIC})
    probe = card._probe_mic()
    assert probe["audio_state"] == "no_signal"
    assert "rpc timeout" in probe["audio_switch_error"]
    # The HAL was left on the other microphone, so the probe puts it back.
    assert "audio_restore_error" not in probe
    assert nodes.rpc.source == 0
    assert nodes.rpc.set_calls == [0]


def test_recording_drops_audio_when_both_mics_are_silent(
        snapshot, latest_frames, tmp_path, monkeypatch, acp):
    av = FakeAV()
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: av)
    nodes = mic_nodes(latest_frames, 0, [[SILENCE], [SILENCE]])
    card = snapshot.VisionCapturePlugin(
        nodes, {"output_dir": str(tmp_path / "cap"), **FAST_MIC})
    admit(card)
    assert av.entered.wait(3)
    assert av.kwargs["collect_audio"] is False
    assert av.host.kwargs["source"].kwargs["collect_audio"] is False
    assert av.kwargs["audio_meta"]["audio_state"] == "no_signal"
    av.release.set()
    assert acp.get(timeout=3)["status"] == "completed"
    info = card.dispatch("info", {})
    assert info["last_mic_probe"]["audio_state"] == "no_signal"


def test_recording_keeps_audio_when_probe_finds_a_live_source(
        snapshot, latest_frames, tmp_path, monkeypatch, acp):
    av = FakeAV()
    print("\nKEEP-TEST av id", id(av), "fn", av.record_av, flush=True)
    monkeypatch.setattr(snapshot, "import_av_recording", lambda: av)
    nodes = mic_nodes(latest_frames, 1, [[SIGNAL]])
    card = snapshot.VisionCapturePlugin(
        nodes, {"output_dir": str(tmp_path / "cap"), **FAST_MIC})
    admit(card)
    assert av.entered.wait(3)
    assert av.kwargs["collect_audio"] is True
    assert av.kwargs["audio_meta"]["audio_source"] == "external"
    av.release.set()
    assert acp.get(timeout=3)["status"] == "completed"

"""Durable export and audit of verified RUA recorder ZIP archives.

    python3 export_episode.py record-20261217T100000Z.zip --source-dir data/recorder --output-dir data/exports
    python3 export_episode.py record-20261217T100000Z.zip --container my-rua-container
    python3 export_episode.py --audit --expected 50 --output-dir data/exports

No package imports or ROS environment required. Supports local directory copy
(default) or Docker container extraction via --container. An exit code of zero
and a returned JSON receipt indicate a durable verified copy.
"""
from __future__ import annotations

import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import zipfile


OUTPUT = Path(os.environ.get("RUA_EXPORT_DIR", "data/exports"))
CONTAINER = os.environ.get("RUA_CONTAINER", "")
SOURCE = os.environ.get("RUA_RECORDER_DIR", "data/recorder")
SCHEMA = "rua.upper-episodes/1"
NAME = re.compile(r"record-[A-Za-z0-9_-]+\.zip")
CAMERAS = ["/limx_tron2/camera" + suffix for suffix in ("", "_left", "_right")]
CONTROLS = [
    f"/limx_tron2/action_states_rua/{kind}/{part}"
    for kind in ("state", "action")
    for part in ("joints", "eef")
]
GROUPS = [[rgb, rgb + "_depth"] for rgb in CAMERAS] + [CONTROLS]
TOPICS = {name for group in GROUPS for name in group}


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def integer(doc, key):
    value = doc.get(key)
    require(type(value) is int and value >= 0, f"{key} 必须是非负整数")
    return value


def check_manifest(m, yaml, filename):
    require(
        m["state"] == "saved"
        and m["storage_format"] == "rosbag2-sqlite3"
        and m["serialization_format"] == "cdr"
        and m["timestamp_clock"] == "recorder_receive_unix_ns",
        "录包格式或时钟来源不符",
    )
    episode_id = m["episode_id"]
    require(
        episode_id and re.fullmatch(r"record-" + re.escape(episode_id) + r"(-[0-9]+)?\.zip", filename),
        "文件名与 episode_id 不符",
    )
    require(m["task"].strip() and integer(m, "total_dropped") == 0, "任务为空或存在丢帧")
    motion = m["motion"]
    require(
        m["trimmed"] is True and motion["direction"] == "upper" and motion["verification"] == "verified",
        "仅导出已裁切、验收通过的上台动作",
    )
    first, settled = integer(motion, "first_command_ns"), integer(motion, "settled_ns")
    start, end = integer(m, "started_at_ns"), integer(m, "ended_at_ns")
    require(
        0 < start <= first < settled <= end
        and max(first - start, end - settled) <= 150_000_000
        and integer(m, "duration_ns") == end - start,
        "动作时间范围不符",
    )
    topics = {t["topic"]: t for t in m["topics"]}
    require(len(m["topics"]) == 10 and topics.keys() == TOPICS, "缺少必采 Topic 或存在重复")
    counts, spans = {}, {}
    for name, topic in topics.items():
        count = integer(topic, "written")
        require(
            count > 0 and integer(topic, "received") == count and integer(topic, "dropped") == 0,
            f"{name} 帧数不符",
        )
        left, right = integer(topic, "first_recv_ns"), integer(topic, "last_recv_ns")
        require(
            start <= left <= right <= end and max(left - start, end - right) <= 250_000_000,
            f"{name} 首尾时间超出录制边界或缺帧",
        )
        require(13 <= count * 1e9 / (end - start) <= 17, f"{name} 采样频率偏离 15 Hz")
        counts[name], spans[name] = count, (left, right)
    for group in GROUPS:
        require(len({(counts[t], spans[t]) for t in group}) == 1, f"{group} 同步计数和时间不一致")
    total = integer(m, "total_written")
    if "telemetry" in motion:
        quality = motion["telemetry"]
        require(
            quality.get("passed") is True
            and quality.get("frames") == counts[CONTROLS[0]]
            and 0 < integer(quality, "moving_frames") == m["phase_counts"]["moving"],
            "遥测质量或运动帧数异常",
        )
    require(total == sum(counts.values()), "总帧数不一致")

    # The recorder emits a fixed Humble layout. YAML times refer to actual
    # messages, whereas manifest times delimit the requested motion window.
    bag_start = min(span[0] for span in spans.values())
    bag_end = max(span[1] for span in spans.values())
    lines = yaml.splitlines()
    require(
        f"    nanoseconds_since_epoch: {bag_start}" in lines
        and f"    nanoseconds: {bag_end - bag_start}" in lines
        and f"  message_count: {total}" in lines,
        "metadata.yaml 时间或总帧数不一致",
    )
    names = re.findall(r"^        name: (\S+)$", yaml, re.MULTILINE)
    nums = re.findall(r"^      message_count: (\d+)$", yaml.split("  files:")[0], re.MULTILINE)
    require(
        len(names) == len(nums) == 10 and dict(zip(names, map(int, nums))) == counts,
        "metadata.yaml 各路帧数不一致",
    )
    return dict(
        filename=filename,
        episode_id=episode_id,
        conversation_id=m.get("conversation_id"),
        task=m["task"],
        direction="upper",
        verification="verified",
        arm=motion["arm"],
        first_command_ns=first,
        settled_ns=settled,
        started_at_ns=start,
        ended_at_ns=end,
        duration_ns=end - start,
        total_written=total,
        counts=counts,
        max_start_gap_ns=max(a - start for a, _ in spans.values()),
        max_end_gap_ns=max(end - b for _, b in spans.values()),
    )


def inspect_archive(path):
    require(path.is_file() and not path.is_symlink(), f"非普通文件 {path.name}")
    with zipfile.ZipFile(path) as zf:
        require(
            sorted(zf.namelist()) == ["bag_0.db3", "manifest.json", "metadata.yaml"],
            "ZIP 成员缺失、重复或包含额外文件",
        )
        require(
            max(zf.getinfo(n).file_size for n in ("manifest.json", "metadata.yaml")) <= 2**20,
            "元数据大小异常",
        )
        entry = check_manifest(
            json.loads(zf.read("manifest.json")),
            zf.read("metadata.yaml").decode("utf-8"),
            path.name,
        )
        require(zf.getinfo("bag_0.db3").compress_type == zipfile.ZIP_STORED, "DB3 存储格式异常")
        # Read the uncompressed DB3 entry in bounded chunks for its ZIP CRC.
        # The recorder already checked CDR contents. Do not extract a second DB.
        with zf.open("bag_0.db3") as db:
            require(db.read(16) == b"SQLite format 3\x00", "DB3 文件头异常")
            while db.read(2**20):
                pass
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while chunk := stream.read(2**20):
            digest.update(chunk)
    return dict(entry, sha256=digest.hexdigest(), bytes=path.stat().st_size)


def index_doc(rows):
    return dict(schema=SCHEMA, count=len(rows), total_bytes=sum(r["bytes"] for r in rows), episodes=rows)


def read_index(root):
    path = root / "index.json"
    if not path.exists():
        return []
    require(not path.is_symlink(), "索引路径不能是符号链接")
    doc = json.loads(path.read_text(encoding="utf-8"))
    rows = doc["episodes"]
    require(isinstance(rows, list) and doc == index_doc(rows), "索引格式异常，停止导出")
    for key in ("filename", "episode_id", "sha256"):
        require(len({r[key] for r in rows}) == len(rows), f"索引 {key} 重复")
    for r in rows:
        p = root / r["filename"]
        require(
            NAME.fullmatch(r["filename"]) and not p.is_symlink() and p.is_file() and p.stat().st_size == r["bytes"],
            "索引中文件缺失或大小变化",
        )
    return rows


def ensure_unique(rows, entry):
    for old in rows:
        require(old["task"] == entry["task"], "批次任务文本不一致")
        require(
            old["sha256"] != entry["sha256"] and old["episode_id"] != entry["episode_id"],
            "重复的录包内容或 episode_id",
        )
        require(
            entry["started_at_ns"] > old["ended_at_ns"] or entry["ended_at_ns"] < old["started_at_ns"],
            "录包与现有动作时间重叠",
        )


def _stage_source(filename: str, *, source_dir: str | Path, container: str | None, temp: Path) -> None:
    if container:
        source = f"{container}:{str(source_dir).rstrip('/')}/{filename}"
        subprocess.run(["docker", "cp", source, str(temp)], check=True, stdout=subprocess.DEVNULL)
        return
    src = Path(source_dir) / filename
    require(src.is_file() and not src.is_symlink(), f"源录包不存在或非普通文件: {src}")
    shutil.copyfile(src, temp)


def process(filename=None, *, output_dir=OUTPUT, source_dir=SOURCE, container=CONTAINER, expected=None):
    root = Path(output_dir)
    if filename is not None:
        require(NAME.fullmatch(filename), "文件名不合法")
        root.mkdir(parents=True, exist_ok=True)
    fd = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        rows = read_index(root)
        extras = {p.name for p in root.glob("record-*.zip")} - {r["filename"] for r in rows}
        require(not extras - {filename}, "发现未索引录包，请先核对并以原文件名重试")
        if filename is None:
            if expected is not None:
                require(len(rows) == expected, f"实际 {len(rows)} 条，预期 {expected} 条")
            for i, row in enumerate(rows):
                require(inspect_archive(root / row["filename"]) == row, f"{row['filename']} 与索引不一致")
                ensure_unique(rows[:i], row)
            return dict(verified=True, count=len(rows), total_bytes=sum(r["bytes"] for r in rows))

        with tempfile.TemporaryDirectory(dir=root, prefix=".staging-") as work:
            temp = Path(work) / filename
            _stage_source(filename, source_dir=source_dir, container=container, temp=temp)
            entry = inspect_archive(temp)
            destination = root / filename
            if destination.exists():
                require(inspect_archive(destination) == entry, "同名文件内容不同，拒绝覆盖")
                previous = next((r for r in rows if r["filename"] == filename), None)
                if previous is not None:
                    require(previous == entry, "现有索引不一致")
                    return dict(entry, exported=False, count=len(rows))
            ensure_unique(rows, entry)
            if not destination.exists():
                with temp.open("rb") as stream:
                    os.fsync(stream.fileno())
                # Hard link provides no-clobber atomic publication on the same
                # filesystem. A retry repairs an interrupted index write above.
                os.link(temp, destination)
                os.fsync(fd)
            rows.append(entry)
            index = Path(work) / "index.json"
            with index.open("x", encoding="utf-8") as stream:
                json.dump(index_doc(rows), stream, ensure_ascii=False, indent=2)
                stream.write("\n")
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(index, root / "index.json")
            os.fsync(fd)
            return dict(entry, exported=True, count=len(rows))
    finally:
        os.close(fd)


def main(argv=None):
    parser = argparse.ArgumentParser(description="导出通过验收的单条上台记录，或复核整批记录")
    parser.add_argument("filename", nargs="?")
    parser.add_argument("--output-dir", type=Path, default=OUTPUT)
    parser.add_argument("--source-dir", default=SOURCE)
    parser.add_argument("--container", default=CONTAINER, help="可选：Docker 容器名；留空则从本地 --source-dir 复制")
    parser.add_argument("--audit", action="store_true", help="只读逐条复核 ZIP、时间范围和 SHA256")
    parser.add_argument("--expected", type=int, help="复核时要求的记录数")
    args = parser.parse_args(argv)
    if args.audit == bool(args.filename) or (args.expected is not None and not args.audit):
        parser.error("请指定录包文件名，或使用 --audit [--expected 50]")
    try:
        result = process(
            args.filename,
            output_dir=args.output_dir,
            container=args.container,
            source_dir=args.source_dir,
            expected=args.expected,
        )
    except (OSError, ValueError, KeyError, TypeError, subprocess.CalledProcessError, zipfile.BadZipFile) as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False))


if __name__ == "__main__":
    main()

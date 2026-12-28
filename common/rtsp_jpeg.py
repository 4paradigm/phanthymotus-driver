"""Shared FFmpeg process lifetime and incremental JPEG framing."""

import subprocess
import threading
from collections import deque
from contextlib import ExitStack, contextmanager

from common.snapshot_archive import terminate_process


@contextmanager
def camera_process(command, stdin=None, *, stderr=None):
    """Discard stderr by default. Pass PIPE to read it directly or a line callback."""
    target = subprocess.PIPE if callable(stderr) else stderr
    with ExitStack() as stack:
        proc = stack.enter_context(subprocess.Popen(command, stdin=stdin, stdout=subprocess.PIPE,
                                                    stderr=subprocess.DEVNULL if target is None else target, bufsize=0))
        if callable(stderr):
            def drain():
                for line in proc.stderr:
                    if text := line.decode(errors="replace").strip():
                        stderr(text)

            reader = threading.Thread(target=drain, daemon=True)
            reader.start()
            stack.callback(reader.join)
        stack.callback(terminate_process, proc)
        yield proc


def split_jpegs(buffer, chunk):
    """Yield complete JPEGs in order, retaining only the unfinished tail."""
    buffer.extend(chunk)
    while (end := buffer.find(b"\xff\xd9")) >= 0:
        start = buffer.rfind(b"\xff\xd8", 0, end)
        if start >= 0:
            yield bytes(buffer[start:end + 2])
        del buffer[:end + 2]
    # Keep a trailing 0xff when the start marker straddles two reads.
    del buffer[:buffer.rfind(b"\xff\xd8")]
    if len(buffer) > 8 * 1024 * 1024:
        buffer.clear()


def jpeg_frames(chunks, *, latest_only=False):
    """Preview drops older complete frames within a read, never a partial frame."""
    buffer = bytearray()
    for chunk in chunks:
        if not chunk:
            break
        frames = split_jpegs(buffer, chunk)
        if latest_only:
            frames = deque(frames, maxlen=1)
        yield from frames

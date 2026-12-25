"""FFmpeg pipe lifetime and JPEG framing shared by RTSP camera drivers."""

import subprocess
import threading
from contextlib import contextmanager


@contextmanager
def camera_process(command, stdin=None, report_error=None, *, stderr=subprocess.DEVNULL):
    """Drain diagnostics via a callback, or let the caller multiplex stderr."""
    process = subprocess.Popen(command, stdin=stdin, stdout=subprocess.PIPE, bufsize=0,
                               stderr=subprocess.PIPE if report_error else stderr)
    reader = None
    try:
        if report_error:
            def drain_errors():
                for line in process.stderr:
                    text = line.decode(errors="replace").strip()
                    if text:
                        report_error(text)

            reader = threading.Thread(target=drain_errors, daemon=True)
            reader.start()
        yield process
    finally:
        try:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        finally:
            process.stdout.close()
            if reader:
                reader.join()
            if process.stderr is not None:
                process.stderr.close()


def jpeg_frames(chunks, *, latest_only=False):
    """Yield complete JPEGs, optionally skipping older frames in a single read."""
    buffer = bytearray()
    find_end = buffer.rfind if latest_only else buffer.find
    for chunk in chunks:
        if not chunk:
            return
        buffer.extend(chunk)
        while (end := find_end(b"\xff\xd9")) >= 0:
            # A new start marker supersedes any truncated frame before it.
            start = buffer.rfind(b"\xff\xd8", 0, end)
            if start >= 0:
                finish = buffer.find(b"\xff\xd9", start) + 2 if latest_only else end + 2
                yield bytes(buffer[start:finish])
            del buffer[:end + 2]
        # Keep an incomplete frame, or one byte if the start marker straddles reads.
        del buffer[:buffer.rfind(b"\xff\xd8")]
        if len(buffer) > 8 * 1024 * 1024:
            buffer.clear()

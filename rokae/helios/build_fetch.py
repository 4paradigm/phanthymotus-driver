"""Fetch a hash-pinned build input with bounded attempts, retries and progress."""
import hashlib
from pathlib import Path
import re
import sys
import time
import urllib.request

CHUNK = 64 * 1024
TIMEOUT_S = 30
ATTEMPT_TIMEOUT_S = 300
ATTEMPTS_PER_URL = 2


def fetch(dest, url):
    digest = hashlib.sha256()
    started = reported = time.monotonic()
    done = 0
    with urllib.request.urlopen(url, timeout=TIMEOUT_S) as response, open(dest, "wb") as out:
        total = int(response.headers.get("Content-Length") or 0)
        # read1 returns available bytes instead of waiting for a whole chunk on a
        # slow connection, allowing progress output and the overall deadline check.
        while True:
            if time.monotonic() - started > ATTEMPT_TIMEOUT_S:
                raise TimeoutError("download attempt deadline exceeded")
            chunk = response.read1(CHUNK)
            if not chunk:
                break
            out.write(chunk)
            digest.update(chunk)
            done += len(chunk)
            now = time.monotonic()
            if now - reported >= 5:
                print(f"  downloaded {done} / {total or 'unknown'} bytes", flush=True)
                reported = now
    print(f"  downloaded {done} bytes", flush=True)
    return digest.hexdigest()


def main(dest, sha256, *urls):
    if not re.fullmatch(r"[0-9a-fA-F]{64}", sha256):
        raise ValueError("a full SHA256 is required")
    partial = Path(str(dest) + ".part")
    for url in urls:
        if not url:
            continue
        for attempt in range(1, ATTEMPTS_PER_URL + 1):
            print(f"fetch {url} (attempt {attempt}/{ATTEMPTS_PER_URL})", flush=True)
            try:
                got = fetch(partial, url)
                if got != sha256.lower():
                    print(f"  SHA256 mismatch: {got}", flush=True)
                    break  # retrying identical wrong bytes is not useful; try fallback
                partial.replace(dest)
                print("  SHA256 verified", flush=True)
                return 0
            except Exception as exc:
                print(f"  failed: {type(exc).__name__}: {exc}", flush=True)
            finally:
                partial.unlink(missing_ok=True)
    print("all sources failed", flush=True)
    return 1


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))

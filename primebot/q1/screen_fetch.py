"""Bounded HTTP(S) downloads of images for Q1 screen rendering."""
import http.client
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from urllib.parse import urlsplit


def fetch_picture(url, limit, deadline):
    target = urlsplit(url)
    origins = os.environ.get("Q1_SCREEN_IMAGE_ORIGINS", "").split(",")
    if (target.scheme not in ("http", "https") or not target.hostname or target.username is not None
            or target.port == 0 or "\\" in url or any(ord(c) < 33 for c in url)
            or f"{target.scheme}://{target.netloc}".lower() not in
            {s.strip().lower().rstrip("/") for s in origins}):
        raise ValueError("网络图片来源未获允许，请配置 Q1_SCREEN_IMAGE_ORIGINS 或通过画板上传")
    # A socket timeout alone cannot bound DNS or a slow stream of response headers.
    # Use stdin so a signed URL is never exposed in the process command line.
    remaining = min(4, deadline - time.monotonic())
    if remaining <= 0:
        raise RuntimeError("获取图片超时")
    try:
        # Some Windows launcher shims leave a CRLF on sys.executable.
        python = sys.executable.rstrip("\r\n")
        result = subprocess.run([python, "-I", "-B", str(Path(__file__).resolve())],
                                input=json.dumps([url, limit]).encode("ascii"), timeout=remaining,
                                check=True, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    except subprocess.TimeoutExpired:
        raise RuntimeError("获取图片超时") from None
    except (OSError, subprocess.CalledProcessError):
        raise RuntimeError("无法直接获取网络图片，请检查地址和网络连接，不跟随重定向") from None
    return result.stdout


def _download(url, limit):
    target = urlsplit(url)
    connection = http.client.HTTPSConnection if target.scheme == "https" else http.client.HTTPConnection
    conn = connection(target.hostname, target.port, timeout=3)
    try:
        path = target.path or "/"
        conn.request("GET", path + ("?" + target.query if target.query else ""))
        with conn.getresponse() as response:
            if response.status != 200:
                raise SystemExit(1)
            size = response.length
            data = response.read(limit + 1)
            if size is not None and len(data) < min(size, limit + 1):
                raise SystemExit(1)
            return data
    finally:
        conn.close()


if __name__ == "__main__":
    sys.stdout.buffer.write(_download(*json.load(sys.stdin)))

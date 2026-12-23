"""Locate the shared media encoder for recording cards."""

import shutil


def ffmpeg_executable():
    """Return the wheel's encoder, a PATH fallback, or None when unavailable.

    Production images install the hash-pinned imageio-ffmpeg wheel. Developers
    may use a system encoder when that wheel has no binary for their platform.
    """
    try:
        import imageio_ffmpeg
    except ImportError:
        return shutil.which('ffmpeg')
    try:
        return imageio_ffmpeg.get_ffmpeg_exe()
    except RuntimeError:
        return shutil.which('ffmpeg')

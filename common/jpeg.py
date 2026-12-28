"""JPEG checks shared by the drivers' camera cards.

``looks_like_jpeg`` tells a complete frame from a truncated one by its start
and end markers; ``jpeg_dimensions`` reads the frame size from the header
without decoding. Taken from ``agibot/A3/latest_frames.py``, which still has its
own copy; moving A3 over is part of #999.
"""

JPEG_SOI = b"\xff\xd8"
JPEG_EOI = b"\xff\xd9"


def looks_like_jpeg(data):
    return data.startswith(JPEG_SOI) and data.endswith(JPEG_EOI)


# SOF markers that carry the frame dimensions: baseline, extended, progressive
# and the lossless/arithmetic variants.  C4 (DHT), C8 (JPG) and CC (DAC) are
# deliberately absent — they are not frame headers.
_SOF_MARKERS = frozenset(
    (0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7,
     0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF))


def jpeg_dimensions(data):
    """Return ``(width, height)`` from a JPEG header, or None if unparsable.

    Only the header is walked, so a truncated payload returns None instead of a
    guessed size.
    """
    data = bytes(data or b"")
    size = len(data)
    if size < 4 or not data.startswith(JPEG_SOI):
        return None
    index = 2
    while index + 1 < size:
        if data[index] != 0xFF:
            index += 1
            continue
        marker = data[index + 1]
        # Fill bytes (FF FF ...) precede a marker; skip the extra FF.
        if marker == 0xFF:
            index += 1
            continue
        if marker == 0x00 or 0xD0 <= marker <= 0xD9:
            index += 2
            continue
        if index + 3 >= size:
            return None
        length = (data[index + 2] << 8) | (data[index + 3])
        if length < 2:
            return None
        if marker in _SOF_MARKERS:
            if index + 8 >= size:
                return None
            height = (data[index + 5] << 8) | data[index + 6]
            width = (data[index + 7] << 8) | (data[index + 8])
            return (width, height) if width and height else None
        index += 2 + length
    return None

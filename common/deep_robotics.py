"""Shared DeepRobotics basic_server protocol helpers.

The S10 and M20 drivers speak the same framed JSON protocol on the vendor's
``basic_server`` port. Keep one integer parser here rather than a copy per
driver: some firmware encodes ``Type``/``Command`` as decimal strings or as
spaced hexadecimal, and a copy has already drifted from the original.
"""

from __future__ import annotations


def protocol_int(value: object) -> int:
    """Parse protocol integers, including spaced hex strings used by examples."""
    if isinstance(value, bool):
        raise ValueError("invalid basic_server integer")
    if isinstance(value, int):
        return value
    text = "".join(str(value).strip().split())
    try:
        return int(text, 0)
    except ValueError:
        if text and all(char in "0123456789abcdefABCDEF" for char in text):
            return int(text, 16)
        raise

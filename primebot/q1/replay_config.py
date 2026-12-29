"""Read the Q1 operator's persistent replay setting once at driver startup."""
import logging
from pathlib import Path
import stat

OUTPUT_FLAG = Path("/etc/phanthy-motus/q1/upper_replay_enabled")


def replay_output_enabled(config):
    try:
        mode = OUTPUT_FLAG.lstat().st_mode
    except FileNotFoundError:
        return config.get("upper_replay_enabled") is True
    except OSError as exc:
        logging.warning("Q1 replay output disabled: cannot inspect %s: %s", OUTPUT_FLAG, exc)
        return False

    if stat.S_ISREG(mode):
        try:
            with OUTPUT_FLAG.open("rb") as stream:
                value = stream.read(17)
            if len(value) <= 16 and value.strip() in (b"true", b"false"):
                return value.strip() == b"true"
        except OSError as exc:
            logging.warning("Q1 replay output disabled: cannot read %s: %s", OUTPUT_FLAG, exc)
            return False
    logging.warning("Q1 replay output disabled: expected a regular true/false file at %s", OUTPUT_FLAG)
    return False

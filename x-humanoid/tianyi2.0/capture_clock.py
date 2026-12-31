"""Identity of an existing host clock domain, never a precision certificate."""
from pathlib import Path
import time
import uuid


def host_clock_reference():
    try:
        boot = str(uuid.UUID(Path('/proc/sys/kernel/random/boot_id').read_text().strip()))
    except (OSError, ValueError):
        return None
    return dict(clock_id='host_realtime', domain_id=boot, timestamp_basis='host_realtime')


def sample_host_clocks(clock=time):
    """Bracket the realtime read so scheduling stalls cannot mimic a clock step."""
    for _ in range(3):
        begin = clock.monotonic_ns()
        wall = clock.time_ns()
        end = clock.monotonic_ns()
        if end - begin <= 100_000:
            return wall, (begin + end) // 2
    raise ValueError('unable to bound host clock sample')

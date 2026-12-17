"""SOC-window estimates from the Bumi driver's 1 Hz BMS reads."""

import math
import sys
import time
from collections import deque
from threading import Lock


_DEFAULTS = dict(
    enabled=True,
    window_s=600,
    min_observation_s=540,
    min_coverage=0.9,
    min_soc_drop_pp=5,
    max_gap_s=3,
    stale_s=5,
    runtime_update_interval_s=10,
    nominal_capacity_wh=None)


def _finite(value):
    return (type(value) in (float, int)
            and -sys.float_info.max <= value <= sys.float_info.max)


def _percent(value):
    # The SDK reports integer percentage points.
    return value if type(value) is int and 0 <= value <= 100 else None


class BatteryEstimator:
    def __init__(self, config):
        if not isinstance(config, dict) or config.keys() - _DEFAULTS.keys():
            raise ValueError(
                'battery_estimation must be a mapping of known settings')
        cfg = self._cfg = {**_DEFAULTS, **config}
        self.enabled = cfg['enabled']
        if type(self.enabled) is not bool:
            raise ValueError('enabled must be boolean')
        for key, value in cfg.items():
            if key == 'enabled' or (
                    key == 'nominal_capacity_wh' and value is None):
                continue
            if not _finite(value) or value <= 0:
                raise ValueError(f'{key} must be finite and positive')
        if (cfg['min_observation_s'] > cfg['window_s']
                or cfg['min_coverage'] > 1):
            raise ValueError(
                'minimum observation or coverage exceeds the window')
        if cfg['min_soc_drop_pp'] > 100 or cfg['max_gap_s'] > cfg['stale_s']:
            raise ValueError(
                'invalid minimum SOC drop or gap/stale thresholds')

        self._lock = Lock()
        # Room for twice the polling rate, bounded even if a caller floods us.
        self._points = deque(maxlen=min(
            sys.maxsize, 2 * math.ceil(cfg['window_s']) + 2))
        # Start the watchdog even if the very first SDK read never returns.
        self._last_activity = time.monotonic()
        self._updated = None
        self._data = dict(
            nominal_capacity_wh=cfg['nominal_capacity_wh'], timestamp_ms=None)
        self._no_reading('waiting')

    def _clear_estimates(self, reason):
        self._data.update(
            runtime_status=reason,
            remaining_runtime_minutes=None,
            soc_decline_rate_pph=None,
            estimated_average_power_w=None,
            estimated_net_energy_used_wh=None)

    def _clear_window(self):
        self._points.clear()
        self._data.update(window_seconds=0.0, window_coverage=0.0)
        self._clear_estimates('unavailable')

    def _no_reading(self, status):
        self._clear_window()
        self._data.update(
            status=status,
            fresh=False,
            soc_percent=None,
            soh_percent=None,
            estimated_remaining_energy_wh=None)

    def read_error(self):
        with self._lock:
            self._last_activity = time.monotonic()
            self._no_reading('read_error')

    def observe(self, soc, soh=None, *, now=None, timestamp_ms=None):
        with self._lock:
            now = time.monotonic() if now is None else now
            data, cfg = self._data, self._cfg
            if timestamp_ms is None:
                timestamp_ms = time.time_ns() // 1_000_000
            data['timestamp_ms'] = (timestamp_ms
                                    if type(timestamp_ms) is int else None)
            previous = (self._last_activity
                        if data['fresh'] or data['status'] == 'stale'
                        else None)
            self._last_activity = now
            if not _finite(now):
                self._last_activity = None
                self._no_reading('time_reset')
                return

            soc, soh = _percent(soc), _percent(soh)
            status = 'ok'
            if soc is None:
                status = 'invalid_soc'
            elif previous is not None and now <= previous:
                status = 'time_reset'
            elif previous is not None and now - previous > cfg['max_gap_s']:
                status = 'gap'
            elif self._points:
                step = soc - self._points[-1][1]
                if step > 0:
                    status = 'soc_rise'
                elif step <= -2:
                    # Conservative per-read threshold, pending calibration.
                    status = 'soc_jump'
            if status != 'ok':
                self._clear_window()
            capacity = cfg['nominal_capacity_wh']
            remaining = (capacity * (soc / 100)
                         if capacity is not None and soc is not None else None)
            data.update(
                status=status,
                fresh=True,
                soc_percent=soc,
                soh_percent=soh,
                estimated_remaining_energy_wh=remaining)
            if soc is None:
                return

            self._points.append((now, soc))
            while now - self._points[0][0] > cfg['window_s']:
                self._points.popleft()
            # Gaps restart the window, so valid interval lengths telescope.
            elapsed = now - self._points[0][0]
            coverage = elapsed / cfg['window_s']
            drop = self._points[0][1] - soc
            data.update(window_seconds=elapsed, window_coverage=coverage)
            if (elapsed < cfg['min_observation_s']
                    or coverage < cfg['min_coverage']):
                self._clear_estimates('insufficient_observation')
                return
            if drop < cfg['min_soc_drop_pp']:
                self._clear_estimates('insufficient_drop')
                return
            rate = drop * 3600 / elapsed
            if not math.isfinite(rate) or rate <= 0:
                self._clear_estimates('unavailable')
                return
            runtime = soc / rate * 60
            if not math.isfinite(runtime):
                self._clear_estimates('unavailable')
                return
            if (soc == 0 or self._updated is None or now < self._updated
                    or (now - self._updated >=
                        cfg['runtime_update_interval_s'])):
                data['remaining_runtime_minutes'] = runtime
                self._updated = now
            # Invalidated runtime stays null until the next allowed update.
            data.update(
                runtime_status=(
                    'ready' if data['remaining_runtime_minutes'] is not None
                    else 'pending_update'),
                soc_decline_rate_pph=rate)
            if capacity is not None:
                energy = capacity * (drop / 100)
                power = energy / elapsed * 3600
                data.update(
                    estimated_net_energy_used_wh=energy,
                    estimated_average_power_w=(
                        power if math.isfinite(power) else None))

    def snapshot(self, *, now=None):
        with self._lock:
            now = time.monotonic() if now is None else now
            if self._last_activity is not None:
                if not _finite(now) or (
                        now < self._last_activity and self._data['fresh']):
                    self._last_activity = None
                    self._no_reading('time_reset')
                elif now - self._last_activity > self._cfg['stale_s']:
                    self._no_reading('stale')
                elif (now - self._last_activity > self._cfg['max_gap_s']
                      and self._points):
                    self._clear_window()
                    self._data['status'] = 'gap'
            return self._data.copy()

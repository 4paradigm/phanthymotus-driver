"""S10 Pro microphone capture and PCM speaker playback cards."""

from __future__ import annotations

import math
import os
from collections import deque
from pathlib import Path
import queue
import shlex
import shutil
import socket
import struct
import subprocess
import threading
import time

try:
    import numpy as _np
except ImportError:
    _np = None

from common.vendor_runtime import action_schema, tool
from domain_bridge import CoreAudioSubscriber

AUDIO_FORMAT = "audio/pcm-16k"
SUPPORTED_AUDIO_FORMATS = {AUDIO_FORMAT, "pcm_16k_16bit_mono"}
AUDIO_MESSAGE_TYPE = "audio_msgs/msg/AudioChunk"
DEFAULT_CAPTURE_DEVICE = "plughw:CARD=Speaker,DEV=0"
DEFAULT_PLAYBACK_DEVICE = "plughw:CARD=rockchipes8388,DEV=0"
FRAME_SAMPLES = 512  # 32 ms of mono PCM S16_LE at 16 kHz.
FRAME_BYTES = FRAME_SAMPLES * 2
FRAME_DURATION_NS = FRAME_BYTES * 1_000_000_000 // (16_000 * 2)
CAPTURE_CHANNELS = 6
DEFAULT_CAPTURE_CHANNEL = 0  # 0-based CH1: strongest speech-band pickup after fan suppression.
DEFAULT_REFERENCE_CHANNEL = 1  # 0-based CH2: fan-dominant reference for dual-mic cancellation.
CAPTURE_FRAME_BYTES = FRAME_BYTES * CAPTURE_CHANNELS
DEFAULT_MIC_GAIN = 20.0
MAX_AUDIO_FRAME_BYTES = 256 * 1024
AUDIO_EOF_MAGIC = b"\x01\x00\xff\xff\x01\x00\xff\xff"
MIC_BRIDGE_QUEUE_DEPTH = 4  # 128 ms at 32 ms per PCM frame.
MIC_STATS_WINDOW_FRAMES = 100  # 3.2 s at 32 ms per frame.


def _pcm_card(device):
    device = str(device or "default")
    return device if device == "default" or device.startswith(("plughw:", "hw:", "sysdefault:")) else f"plughw:{device}"


def _is_speaker_array_device(device):
    text = str(device or "")
    return "CARD=Speaker" in text


def _is_onboard_codec_device(device):
    text = str(device or "")
    return "CARD=rockchipes8388" in text


def _capture_command(device, channels=CAPTURE_CHANNELS):
    return ["arecord", "-q", "-D", _pcm_card(device), "-t", "raw",
            "-f", "S16_LE", "-r", "16000", "-c", str(int(channels))]


def _extract_mono_pcm(payload, channels=CAPTURE_CHANNELS, channel=DEFAULT_CAPTURE_CHANNEL):
    if channels == 1:
        return payload
    interleaved = struct.unpack(f"<{FRAME_SAMPLES * channels}h", payload)
    return struct.pack(f"<{FRAME_SAMPLES}h", *interleaved[channel::channels])


def _playback_command(device):
    return ["aplay", "-q", "-D", _pcm_card(device), "-t", "raw",
            "-f", "S16_LE", "-r", "16000", "-c", "1"]


def _playback_launch_command(device):
    cmd = _playback_command(device)
    if _is_onboard_codec_device(device):
        setup = "amixer -c rockchipes8388 cset name='Speaker Switch' on >/dev/null 2>&1 || true; exec "
        return ["sh", "-lc", setup + shlex.join(cmd)]
    return cmd


def _capture_launch_command(device, channels=CAPTURE_CHANNELS):
    cmd = _capture_command(device, channels=channels)
    if _is_speaker_array_device(device):
        setup = "amixer -c Speaker cset name='Mic Capture Switch' on >/dev/null 2>&1 || true; exec "
        return ["sh", "-lc", setup + shlex.join(cmd)]
    return cmd


def _radix2_fft(values, *, inverse=False):
    n = len(values)
    data = list(values)
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            data[i], data[j] = data[j], data[i]
    sign = 1.0 if inverse else -1.0
    length = 2
    while length <= n:
        half = length // 2
        angle = sign * 2.0 * math.pi / length
        w_step = complex(math.cos(angle), math.sin(angle))
        for start in range(0, n, length):
            w = 1.0 + 0.0j
            for offset in range(half):
                u = data[start + offset]
                v = data[start + offset + half] * w
                data[start + offset] = u + v
                data[start + offset + half] = u - v
                w *= w_step
        length <<= 1
    if inverse:
        scale = 1.0 / n
        return [sample * scale for sample in data]
    return data


def _soft_limit(sample):
    threshold = 26000.0
    headroom = 6767.0
    if sample > threshold:
        return threshold + headroom * math.tanh((sample - threshold) / headroom)
    if sample < -threshold:
        return -threshold - headroom * math.tanh((-sample - threshold) / headroom)
    return sample


class _StreamingFanDenoiser:
    """Low-latency dual-mic fan canceller + Decision-Directed Wiener denoiser.

    S10 Pro's internal cooling fans couple strongly into the chassis microphone
    array (~88% power at 220-245 Hz with ~0.98 inter-mic coherence plus ~1500
    RMS broadband airflow noise). Each 512-sample (32 ms) frame is processed in
    two exact 256-sample (16 ms) COLA sine-windowed hops: optional frequency-
    domain coherent fan cancellation (`S1 - H*S2`) followed by unbiased
    MMSE-SPP noise tracking, Decision-Directed Wiener suppression, and
    soft-limited makeup gain for speech clarity and ASR/VAD stability.
    """

    FFT_SIZE = FRAME_SAMPLES
    HOP_SIZE = FRAME_SAMPLES // 2
    BINS = FRAME_SAMPLES // 2 + 1
    SAMPLE_RATE = 16000.0
    # Monte Carlo equilibrium of Gerkmann-Hendriks MMSE-SPP (xi_h1=15) on pure
    # exponential noise is N/M = 0.7207; multiplying by 1/0.7207 restores unbiased M.
    SPP_BIAS_CORRECTION = 1.3876

    def __init__(self, *, output_gain=DEFAULT_MIC_GAIN, over_subtraction=1.45,
                 gain_floor=0.01, dd_alpha=0.95, warmup_hops=12):
        self.output_gain = float(output_gain)
        self.over_subtraction = float(over_subtraction)
        self.gain_floor = float(gain_floor)
        self.dd_alpha = float(dd_alpha)
        self.warmup_hops = int(warmup_hops)
        win = [math.sin(math.pi * (i + 0.5) / self.FFT_SIZE) for i in range(self.FFT_SIZE)]
        mask = [self._band_weight(k * self.SAMPLE_RATE / self.FFT_SIZE) for k in range(self.BINS)]
        self._use_numpy = _np is not None
        if self._use_numpy:
            self._win = _np.array(win, dtype=_np.float64)
            self._mask = _np.array(mask, dtype=_np.float64)
            self._speech_bins = self._mask >= 0.5
        else:
            self._win = win
            self._mask = mask
            self._speech_bins = [k for k, w in enumerate(mask) if w >= 0.5]
        self.reset()

    @staticmethod
    def _band_weight(freq_hz):
        if freq_hz <= 280.0 or freq_hz >= 4800.0:
            return 0.0
        if freq_hz < 360.0:
            t = (freq_hz - 280.0) / 80.0
            return 0.5 * (1.0 - math.cos(math.pi * t))
        if freq_hz > 4000.0:
            t = (4800.0 - freq_hz) / 800.0
            return 0.5 * (1.0 - math.cos(math.pi * t))
        return 1.0

    def reset(self):
        self._hops = 0
        self._gate_gain = 0.25
        self._gate_hangover = 0
        if self._use_numpy:
            self._in_tail = _np.zeros(self.HOP_SIZE, dtype=_np.float64)
            self._ref_tail = _np.zeros(self.HOP_SIZE, dtype=_np.float64)
            self._ola_tail = _np.zeros(self.HOP_SIZE, dtype=_np.float64)
            self._noise_psd = _np.ones(self.BINS, dtype=_np.float64)
            self._ref_psd = _np.ones(self.BINS, dtype=_np.float64)
            self._cross_psd = _np.zeros(self.BINS, dtype=_np.complex128)
            self._prev_clean_psd = _np.zeros(self.BINS, dtype=_np.float64)
        else:
            self._in_tail = [0.0] * self.HOP_SIZE
            self._ref_tail = [0.0] * self.HOP_SIZE
            self._ola_tail = [0.0] * self.HOP_SIZE
            self._noise_psd = [1.0] * self.BINS
            self._ref_psd = [1.0] * self.BINS
            self._cross_psd = [0.0j] * self.BINS
            self._prev_clean_psd = [0.0] * self.BINS

    def _process_hop_numpy(self, frame, ref_frame=None):
        spec = _np.fft.rfft(frame * self._win)
        ref_spec = _np.fft.rfft(ref_frame * self._win) if ref_frame is not None else None
        self._hops += 1
        if ref_spec is not None:
            ref_p = ref_spec.real * ref_spec.real + ref_spec.imag * ref_spec.imag
            cross = spec * _np.conj(ref_spec)
            if self._hops == 1:
                self._ref_psd = _np.maximum(ref_p, 1.0)
                self._cross_psd = cross.copy()
                h = _np.zeros_like(cross)
            else:
                h = self._cross_psd / (self._ref_psd + 1e-9)
                h_abs = _np.abs(h)
                h = _np.where(h_abs > 2.5, h * (2.5 / _np.maximum(h_abs, 1e-9)), h)
            work_spec = spec - h * ref_spec
        else:
            work_spec = spec

        psd = work_spec.real * work_spec.real + work_spec.imag * work_spec.imag
        if self._hops <= self.warmup_hops:
            if self._hops == 1:
                self._noise_psd = _np.maximum(psd, 1.0)
            else:
                self._noise_psd += (_np.maximum(psd, 1.0) - self._noise_psd) / self._hops
                if ref_spec is not None:
                    self._ref_psd += (_np.maximum(ref_p, 1.0) - self._ref_psd) / self._hops
                    self._cross_psd += (cross - self._cross_psd) / self._hops
        else:
            # Unbiased MMSE speech-presence-probability (Gerkmann-Hendriks) tracker:
            # xi_h1=15 keeps noise-only equilibrium unbiased while freezing during speech.
            xi_h1 = 15.0
            snr_post = psd / (self._noise_psd + 1e-9)
            exponent = _np.minimum(snr_post * (xi_h1 / (1.0 + xi_h1)), 20.0)
            glrt = (1.0 / (1.0 + xi_h1)) * _np.exp(exponent)
            p_speech = glrt / (1.0 + glrt)
            noise_weight = 1.0 - p_speech
            self._noise_psd = _np.maximum(
                self._noise_psd + 0.04 * noise_weight * (psd - self._noise_psd), 1.0
            )
            if ref_spec is not None:
                ref_w = 0.02 * noise_weight
                self._ref_psd = _np.maximum(self._ref_psd + ref_w * (ref_p - self._ref_psd), 1.0)
                self._cross_psd = self._cross_psd + ref_w * (cross - self._cross_psd)

        bias = 1.0 if self._hops <= self.warmup_hops else self.SPP_BIAS_CORRECTION
        unbiased_noise = self._noise_psd * bias
        eff = unbiased_noise * self.over_subtraction + 1e-9
        gamma = psd / eff
        xi = self.dd_alpha * (self._prev_clean_psd / eff) + (1.0 - self.dd_alpha) * _np.maximum(gamma - 1.0, 0.0)
        gain = _np.maximum(self.gain_floor, xi / (1.0 + xi))
        # Gentle frame-level silence expander (attenuates pure-fan silence by -12 dB
        # without hard-muting; opens in 1 hop on speech with 300 ms hangover tail).
        active = bool(float(_np.mean(gain[self._speech_bins])) > 0.045)
        if active:
            self._gate_hangover = 18  # ~288 ms at 16 ms/hop
            self._gate_gain = min(1.0, self._gate_gain + 0.5)
        elif self._gate_hangover > 0:
            self._gate_hangover -= 1
            self._gate_gain = min(1.0, self._gate_gain + 0.25)
        else:
            self._gate_gain = max(0.25, self._gate_gain * 0.85)
        out_spec = work_spec * (self._mask * gain * self._gate_gain)
        self._prev_clean_psd = (work_spec.real * gain) ** 2 + (work_spec.imag * gain) ** 2
        synth = _np.fft.irfft(out_spec, n=self.FFT_SIZE) * self._win
        out = self._ola_tail + synth[:self.HOP_SIZE]
        self._ola_tail = synth[self.HOP_SIZE:]
        return out

    def _process_hop_python(self, frame, ref_frame=None):
        windowed = [complex(frame[i] * self._win[i], 0.0) for i in range(self.FFT_SIZE)]
        full = _radix2_fft(windowed, inverse=False)
        ref_full = None
        if ref_frame is not None:
            ref_win = [complex(ref_frame[i] * self._win[i], 0.0) for i in range(self.FFT_SIZE)]
            ref_full = _radix2_fft(ref_win, inverse=False)
        self._hops += 1
        out_half = [0.0j] * self.BINS
        xi_h1 = 15.0
        xi_scale = xi_h1 / (1.0 + xi_h1)
        inv_one_plus_xi = 1.0 / (1.0 + xi_h1)
        bias = 1.0 if self._hops <= self.warmup_hops else self.SPP_BIAS_CORRECTION
        gains = [0.0] * self.BINS
        work_bins = [0.0j] * self.BINS
        for k in range(self.BINS):
            c = full[k]
            if ref_full is not None:
                rc = ref_full[k]
                rp = rc.real * rc.real + rc.imag * rc.imag
                cross = c * rc.conjugate()
                if self._hops == 1:
                    self._ref_psd[k] = max(rp, 1.0)
                    self._cross_psd[k] = cross
                    h = 0.0j
                else:
                    h = self._cross_psd[k] / (self._ref_psd[k] + 1e-9)
                    h_abs = abs(h)
                    if h_abs > 2.5:
                        h *= 2.5 / h_abs
                wc = c - h * rc
            else:
                wc = c
            work_bins[k] = wc
            p = wc.real * wc.real + wc.imag * wc.imag
            if self._hops <= self.warmup_hops:
                pk = max(p, 1.0)
                if self._hops == 1:
                    self._noise_psd[k] = pk
                else:
                    self._noise_psd[k] += (pk - self._noise_psd[k]) / self._hops
                    if ref_full is not None:
                        self._ref_psd[k] += (max(rp, 1.0) - self._ref_psd[k]) / self._hops
                        self._cross_psd[k] += (cross - self._cross_psd[k]) / self._hops
            else:
                nk = self._noise_psd[k]
                snr_post = p / (nk + 1e-9)
                glrt = inv_one_plus_xi * math.exp(min(snr_post * xi_scale, 20.0))
                p_speech = glrt / (1.0 + glrt)
                nw = 1.0 - p_speech
                self._noise_psd[k] = max(nk + 0.04 * nw * (p - nk), 1.0)
                if ref_full is not None:
                    rw = 0.02 * nw
                    self._ref_psd[k] = max(self._ref_psd[k] + rw * (rp - self._ref_psd[k]), 1.0)
                    self._cross_psd[k] = self._cross_psd[k] + rw * (cross - self._cross_psd[k])
            eff = self._noise_psd[k] * bias * self.over_subtraction + 1e-9
            gamma = p / eff
            xi = self.dd_alpha * (self._prev_clean_psd[k] / eff) + (1.0 - self.dd_alpha) * max(gamma - 1.0, 0.0)
            gain = max(self.gain_floor, xi / (1.0 + xi))
            gains[k] = gain
            self._prev_clean_psd[k] = (wc.real * gain) ** 2 + (wc.imag * gain) ** 2
        mean_speech_gain = sum(gains[k] for k in self._speech_bins) / len(self._speech_bins)
        if mean_speech_gain > 0.045:
            self._gate_hangover = 18
            self._gate_gain = min(1.0, self._gate_gain + 0.5)
        elif self._gate_hangover > 0:
            self._gate_hangover -= 1
            self._gate_gain = min(1.0, self._gate_gain + 0.25)
        else:
            self._gate_gain = max(0.25, self._gate_gain * 0.85)
        gate_g = self._gate_gain
        for k in range(self.BINS):
            out_half[k] = work_bins[k] * (self._mask[k] * gains[k] * gate_g)
        full_out = [0.0j] * self.FFT_SIZE
        for k in range(self.BINS):
            full_out[k] = out_half[k]
        for k in range(1, self.BINS - 1):
            full_out[self.FFT_SIZE - k] = out_half[k].conjugate()
        time_sig = _radix2_fft(full_out, inverse=True)
        synth = [time_sig[i].real * self._win[i] for i in range(self.FFT_SIZE)]
        out = [self._ola_tail[i] + synth[i] for i in range(self.HOP_SIZE)]
        self._ola_tail = synth[self.HOP_SIZE:]
        return out

    def process_pcm(self, payload, reference_payload=None):
        if self._use_numpy:
            x = _np.frombuffer(payload, dtype="<i2").astype(_np.float64)
            if reference_payload is not None:
                r = _np.frombuffer(reference_payload, dtype="<i2").astype(_np.float64)
                hop1 = self._process_hop_numpy(
                    _np.concatenate((self._in_tail, x[:self.HOP_SIZE])),
                    _np.concatenate((self._ref_tail, r[:self.HOP_SIZE])),
                )
                hop2 = self._process_hop_numpy(x, r)
                self._ref_tail = r[self.HOP_SIZE:].copy()
            else:
                hop1 = self._process_hop_numpy(_np.concatenate((self._in_tail, x[:self.HOP_SIZE])))
                hop2 = self._process_hop_numpy(x)
            self._in_tail = x[self.HOP_SIZE:].copy()
            merged = _np.concatenate((hop1, hop2)) * self.output_gain
            threshold, headroom = 26000.0, 6767.0
            abs_m = _np.abs(merged)
            limited = _np.where(
                abs_m > threshold,
                _np.sign(merged) * (threshold + headroom * _np.tanh((abs_m - threshold) / headroom)),
                merged,
            )
            return _np.clip(_np.rint(limited), -32768, 32767).astype("<i2").tobytes()

        samples = [float(v) for v in struct.unpack(f"<{self.FFT_SIZE}h", payload)]
        if reference_payload is not None:
            ref_samples = [float(v) for v in struct.unpack(f"<{self.FFT_SIZE}h", reference_payload)]
            hop1 = self._process_hop_python(
                self._in_tail + samples[:self.HOP_SIZE],
                self._ref_tail + ref_samples[:self.HOP_SIZE],
            )
            hop2 = self._process_hop_python(samples, ref_samples)
            self._ref_tail = ref_samples[self.HOP_SIZE:]
        else:
            hop1 = self._process_hop_python(self._in_tail + samples[:self.HOP_SIZE])
            hop2 = self._process_hop_python(samples)
        self._in_tail = samples[self.HOP_SIZE:]
        gain = self.output_gain
        out_int = [
            max(-32768, min(32767, int(round(_soft_limit(v * gain)))))
            for v in (hop1 + hop2)
        ]
        return struct.pack(f"<{self.FFT_SIZE}h", *out_int)


def _denoise_settings(config, capture_device):
    audio = config.get("audio", {})
    raw_enable = os.environ.get("S10_AUDIO_DENOISE")
    if raw_enable in (None, ""):
        raw_enable = audio.get("denoise")
    if raw_enable in (None, ""):
        enabled = _is_speaker_array_device(capture_device)
    elif isinstance(raw_enable, bool):
        enabled = raw_enable
    else:
        token = str(raw_enable).strip().lower()
        if token in {"1", "true", "yes", "on"}:
            enabled = True
        elif token in {"0", "false", "no", "off"}:
            enabled = False
        else:
            raise ValueError("S10_AUDIO_DENOISE must be a boolean value")

    raw_gain = os.environ.get("S10_AUDIO_MIC_GAIN")
    if raw_gain in (None, ""):
        raw_gain = audio.get("mic_gain")
    if raw_gain in (None, ""):
        mic_gain = DEFAULT_MIC_GAIN if enabled else 1.0
    else:
        mic_gain = float(raw_gain)
    if not (0.1 <= mic_gain <= 50.0):
        raise ValueError("S10_AUDIO_MIC_GAIN must be between 0.1 and 50.0")
    return enabled, mic_gain


def _format_capture_error(device, details, returncode):
    message = (details or "").strip() or f"arecord exited with {returncode}"
    if _is_speaker_array_device(device) and "device or resource busy" in message.lower():
        return (
            f"{message} (AOS audio_node.service may be holding CARD=Speaker; "
            "set audio_node.service autostart: false in "
            "/var/opt/robot/conf/nodectl/nodectl_CD1.yaml and reboot the robot)"
        )
    return message


def _is_local_address(address):
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind((address, 0))
        return True
    except OSError:
        return address in {"127.0.0.1", "0.0.0.0"}


def _audio_launch(program, device, mode, host, user, password, *, capture_channels=CAPTURE_CHANNELS):
    command = (_capture_launch_command(device, channels=capture_channels) if program == "arecord"
               else _playback_launch_command(device))
    if mode == "local":
        return command, None
    target = f"{user}@{host}" if user else host
    remote_command = "exec " + shlex.join(command)
    known_hosts = os.environ.get(
        "S10_SSH_KNOWN_HOSTS",
        str(Path(__file__).with_name("resource") / "ssh_known_hosts"),
    )
    ssh = ["ssh", "-o", "ConnectTimeout=5", "-o", "StrictHostKeyChecking=yes",
           "-o", f"UserKnownHostsFile={known_hosts}", "-o", "GlobalKnownHostsFile=/dev/null",
           "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2", "--",
           target, remote_command]
    if password:
        if not shutil.which("sshpass"):
            raise RuntimeError("sshpass is unavailable for configured AOS audio password")
        env = os.environ.copy()
        env["SSHPASS"] = password
        return ["sshpass", "-e", *ssh], env
    return ["ssh", "-o", "BatchMode=yes", *ssh[1:]], None


def _capture_channel_layout(config, capture_device):
    audio = config.get("audio", {})
    raw_channels = os.environ.get("S10_AUDIO_CAPTURE_CHANNELS")
    if raw_channels in (None, ""):
        raw_channels = audio.get("capture_channels")
    if raw_channels in (None, ""):
        channels = CAPTURE_CHANNELS if _is_speaker_array_device(capture_device) else 1
    else:
        channels = int(raw_channels)
    if channels < 1 or channels > 16:
        raise ValueError("S10_AUDIO_CAPTURE_CHANNELS must be between 1 and 16")

    raw_channel = os.environ.get("S10_AUDIO_CAPTURE_CHANNEL")
    if raw_channel in (None, ""):
        raw_channel = audio.get("capture_channel")
    if raw_channel in (None, ""):
        channel = DEFAULT_CAPTURE_CHANNEL if channels > DEFAULT_CAPTURE_CHANNEL else 0
    else:
        channel = int(raw_channel)
    if channel < 0 or channel >= channels:
        raise ValueError(f"S10_AUDIO_CAPTURE_CHANNEL must be between 0 and {channels - 1}")
    return channels, channel


def _audio_transport(config):
    audio = config.get("audio", {})
    mode = os.environ.get("S10_AUDIO_MODE", audio.get("mode", "auto"))
    host = os.environ.get("S10_AUDIO_SSH_HOST") or audio.get("ssh_host", "10.21.33.103")
    user = os.environ.get("S10_AUDIO_SSH_USER", audio.get("ssh_user", "user"))
    password = os.environ.get("S10_AUDIO_SSH_PASSWORD",
                              os.environ.get("S10_DRMAP_PASSWORD", ""))
    if mode not in {"auto", "local", "ssh"}:
        raise ValueError("S10_AUDIO_MODE must be auto, local, or ssh")
    local = _is_local_address(str(host))
    if mode == "local" and not local:
        raise ValueError("local audio mode requested but the configured AOS address is not local")
    selected = "local" if mode == "local" or (mode == "auto" and local) else "ssh"
    capture_device = os.environ.get("S10_AUDIO_CAPTURE_DEVICE") or audio.get("capture_device")
    playback_device = os.environ.get("S10_AUDIO_PLAYBACK_DEVICE") or audio.get("playback_device")
    capture_device = (DEFAULT_CAPTURE_DEVICE
                     if capture_device in (None, "", "default") else capture_device)
    playback_device = (DEFAULT_PLAYBACK_DEVICE
                      if playback_device in (None, "", "default") else playback_device)
    return selected, str(host), str(user), str(password), str(capture_device), str(playback_device)


def _audio_tool(name, description, actions, *, topic_out=None, topic_in=None):
    result = tool(name, "sensor" if name == "mic" else "actuator", description,
                  action_schema(actions, {}))
    if topic_out:
        result["topic_out"] = topic_out
    if topic_in:
        result["topic_in"] = topic_in
    if name == "speaker":
        result["inputSchema"]["x-resource"] = "mouth"
    return result


class S10MicPlugin:
    PREFIX = "mic"

    def __init__(self, config, namespace, nodes):
        self.nodes = nodes
        self.topic = f"/{namespace}/mic/audio" if namespace else "/mic/audio"
        (self.mode, self.host, self.user, self.password,
         self.device, _) = _audio_transport(config)
        self.capture_channels, self.capture_channel = _capture_channel_layout(config, self.device)
        self.reference_channel = (
            DEFAULT_REFERENCE_CHANNEL
            if (_is_speaker_array_device(self.device)
                and self.capture_channels > DEFAULT_REFERENCE_CHANNEL
                and self.capture_channel != DEFAULT_REFERENCE_CHANNEL)
            else None
        )
        self.denoise_enabled, self.mic_gain = _denoise_settings(config, self.device)
        self._denoiser = (
            _StreamingFanDenoiser(output_gain=self.mic_gain) if self.denoise_enabled else None
        )
        self._capture_frame_bytes = FRAME_BYTES * self.capture_channels
        self._publisher = None
        self._process = None
        self._reader = None
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._frames = 0
        self._pcm_peak = 0
        self._pcm_rms = 0.0
        self._pcm_nonzero_ratio = 0.0
        self._pcm_window = deque(maxlen=MIC_STATS_WINDOW_FRAMES)
        self._pcm_lock = threading.Lock()
        self._bridge_dropped_at_start = 0
        self._last_error = None

    def get_tool(self):
        return _audio_tool(
            self.PREFIX, "S10 内置麦克风；输出单声道 PCM S16LE/16 kHz，连接到 ASR 音频输入。",
            {"start": ([], "Start microphone capture and publish PCM-16k frames."),
             "stop": ([], "Stop microphone capture."),
             "info": ([], "Read microphone capture state and frame count.")},
            topic_out=[{"topic": self.topic, "format": AUDIO_FORMAT,
                        "message_type": AUDIO_MESSAGE_TYPE}],
        )

    def start(self):
        result = self._start_capture()
        if result.get("state") == "error":
            print(f"[s10-mic] capture not started: {result.get('error')}", flush=True)
        else:
            print(f"[s10-mic] capture running mode={self.mode} host={self.host} "
                  f"device={self.device} channels={self.capture_channels} "
                  f"channel={self.capture_channel} topic={self.topic}", flush=True)

    def stop(self):
        self._stop_capture()

    def _start_capture(self):
        with self._lock:
            if self._process is not None and self._process.poll() is None:
                return {"state": "running", "topic_out": self.get_tool()["topic_out"]}
            if self.nodes is None:
                return {"state": "error", "error": "ROS 2 bridge is unavailable"}
            if self.mode == "local" and not shutil.which("arecord"):
                return {"state": "error", "error": "arecord is unavailable in the driver image"}
            if self._publisher is None:
                from audio_msgs.msg import AudioChunk
                self._publisher = self.nodes.bridge.create_publisher(
                    "mic_audio", self.topic, AudioChunk,
                    queue_depth=MIC_BRIDGE_QUEUE_DEPTH, latest_only=True)
            self._bridge_dropped_at_start = self._bridge_drop_count()
            try:
                command, env = _audio_launch("arecord", self.device, self.mode,
                                             self.host, self.user, self.password,
                                             capture_channels=self.capture_channels)
                self._process = subprocess.Popen(command, stdout=subprocess.PIPE,
                                                 stderr=subprocess.PIPE, bufsize=0, env=env)
            except (OSError, RuntimeError) as exc:
                self._last_error = str(exc)
                return {"state": "error", "error": self._last_error}
            if self._process.poll() is not None:
                error = self._process.stderr.read(2048).decode(errors="replace")
                self._last_error = _format_capture_error(
                    self.device, error, self._process.returncode)
                self._process = None
                return {"state": "error", "error": self._last_error}
            self._stop.clear()
            self._frames = 0
            if self._denoiser is not None:
                self._denoiser.reset()
            with self._pcm_lock:
                self._pcm_peak = 0
                self._pcm_rms = 0.0
                self._pcm_nonzero_ratio = 0.0
                self._pcm_window.clear()
            self._last_error = None
            self._reader = threading.Thread(target=self._capture_loop, daemon=True,
                                            name="s10-mic-capture")
            self._reader.start()
        return {"state": "running", "topic_out": self.get_tool()["topic_out"]}

    def _bridge_drop_count(self):
        try:
            return int(self.nodes.bridge.stats("mic_audio").get("dropped", 0))
        except (AttributeError, TypeError, ValueError):
            return 0

    def _capture_loop(self):
        from audio_msgs.msg import AudioChunk

        process = self._process
        buffer = bytearray()
        frame_bytes = self._capture_frame_bytes
        try:
            while not self._stop.is_set() and process is not None:
                chunk = process.stdout.read(frame_bytes)
                if not chunk:
                    if self._stop.is_set():
                        break
                    if process.poll() is not None:
                        details = process.stderr.read(2048).decode(errors="replace")
                        self._last_error = _format_capture_error(
                            self.device, details, process.returncode)
                        break
                    time.sleep(0.005)
                    continue
                buffer.extend(chunk)
                while len(buffer) >= frame_bytes:
                    raw_frame = bytes(buffer[:frame_bytes])
                    del buffer[:frame_bytes]
                    payload = _extract_mono_pcm(
                        raw_frame,
                        channels=self.capture_channels,
                        channel=self.capture_channel,
                    )
                    if self._denoiser is not None:
                        ref_payload = (
                            _extract_mono_pcm(
                                raw_frame,
                                channels=self.capture_channels,
                                channel=self.reference_channel,
                            )
                            if self.reference_channel is not None else None
                        )
                        payload = self._denoiser.process_pcm(payload, reference_payload=ref_payload)
                    samples = struct.unpack(f"<{FRAME_SAMPLES}h", payload)
                    peak = max(abs(sample) for sample in samples)
                    sample_squares = sum(sample * sample for sample in samples)
                    nonzero_samples = sum(sample != 0 for sample in samples)
                    with self._pcm_lock:
                        self._pcm_peak = peak
                        self._pcm_rms = (sample_squares / len(samples)) ** 0.5
                        self._pcm_nonzero_ratio = nonzero_samples / len(samples)
                        self._pcm_window.append((peak, sample_squares, len(samples), nonzero_samples))
                    message = AudioChunk()
                    # Raw arecord/SSH PCM has no timestamp. Approximate the
                    # first sample time when the complete frame arrives.
                    capture_time = time.time() - FRAME_DURATION_NS / 1_000_000_000
                    whole_seconds = int(capture_time)
                    message.header.stamp.sec = whole_seconds
                    message.header.stamp.nanosec = int(
                        (capture_time - whole_seconds) * 1_000_000_000)
                    message.format = AUDIO_FORMAT
                    message.data = payload
                    self._publisher.publish(message)
                    self._frames += 1
        except (OSError, ValueError) as exc:
            if not self._stop.is_set():
                self._last_error = str(exc)

    def _stop_capture(self):
        with self._lock:
            process, self._process = self._process, None
            reader, self._reader = self._reader, None
            self._stop.set()
        if process is not None:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=1)
            if process.stdout:
                process.stdout.close()
            if process.stderr:
                process.stderr.close()
        if reader and reader is not threading.current_thread():
            reader.join(timeout=1)
        return {"state": "idle"}

    def dispatch(self, action, _args):
        if action == "start":
            return self._start_capture()
        if action == "stop":
            return self._stop_capture()
        if action == "info":
            running = self._process is not None and self._process.poll() is None
            with self._pcm_lock:
                window = tuple(self._pcm_window)
                pcm_peak, pcm_rms, pcm_nonzero_ratio = (
                    self._pcm_peak, self._pcm_rms, self._pcm_nonzero_ratio)
            window_samples = sum(item[2] for item in window)
            window_rms = ((sum(item[1] for item in window) / window_samples) ** 0.5
                          if window_samples else 0.0)
            window_nonzero = (sum(item[3] for item in window) / window_samples
                              if window_samples else 0.0)
            result = {"state": "running" if running else "idle", "frames": self._frames,
                      "frames_dropped": max(0, self._bridge_drop_count() - self._bridge_dropped_at_start),
                      "pcm_peak": pcm_peak,
                      "pcm_rms": round(pcm_rms, 2),
                      "pcm_nonzero_ratio": round(pcm_nonzero_ratio, 4),
                      "pcm_peak_window": max((item[0] for item in window), default=0),
                      "pcm_rms_window": round(window_rms, 2),
                      "pcm_nonzero_ratio_window": round(window_nonzero, 4),
                      "pcm_window_ms": len(window) * FRAME_DURATION_NS // 1_000_000,
                      "capture_timestamp_trusted": False,
                      "capture_device": self.device,
                      "capture_channels": self.capture_channels,
                      "capture_channel": self.capture_channel,
                      "denoise": self.denoise_enabled,
                      "mic_gain": self.mic_gain,
                      "topic_out": self.get_tool()["topic_out"], "mode": self.mode,
                      "audio_host": self.host if self.mode == "ssh" else None}
            if self._last_error:
                result["error"] = self._last_error
            return result
        return None


class S10SpeakerPlugin:
    PREFIX = "speaker"

    def __init__(self, config):
        (self.mode, self.host, self.user, self.password,
         _, self.device) = _audio_transport(config)
        self.domain = int(config.get("ros", {}).get("core_domain_id") or 42)
        self._subscriber = None
        self._process = None
        self._worker = None
        self._stop = threading.Event()
        self._topic = ""
        self._frames = 0
        self._dropped = 0
        self._last_error = None
        self._lock = threading.RLock()

    def get_tool(self):
        return _audio_tool(
            self.PREFIX, "S10 内置扬声器；播放连接输入的单声道 PCM S16LE/16 kHz TTS 音频。",
            {"start": (["input_topic"], "Subscribe to the connected TTS PCM-16k stream and play it."),
             "stop": ([], "Stop speaker playback."),
             "info": ([], "Read speaker subscription and playback state.")},
            topic_in=[{"format": AUDIO_FORMAT, "message_type": AUDIO_MESSAGE_TYPE}],
        )

    def start(self):
        pass

    def stop(self):
        self._stop_playback()

    def _start_playback(self, topic):
        topic = str(topic or "").strip()
        if not topic:
            return {"state": "error", "error": "input_topic is required"}
        with self._lock:
            if self._worker and self._worker.is_alive() and topic == self._topic:
                return {"state": "playing", "input_topic": topic}
            self._stop_playback()
            if self.mode == "local" and not shutil.which("aplay"):
                return {"state": "error", "error": "aplay is unavailable in the driver image"}
            try:
                command, env = _audio_launch("aplay", self.device, self.mode,
                                             self.host, self.user, self.password)
                process = subprocess.Popen(command, stdin=subprocess.PIPE,
                                           stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                           bufsize=0, env=env)
            except (OSError, RuntimeError) as exc:
                self._last_error = str(exc)
                return {"state": "error", "error": self._last_error}
            if process.poll() is not None:
                self._last_error = process.stderr.read(2048).decode(errors="replace") or "aplay failed to start"
                process.stderr.close()
                return {"state": "error", "error": self._last_error}
            profile = os.environ.get("S10_CORE_FASTDDS_PROFILE", "/tmp/s10-pro-core-fastdds.xml")
            try:
                self._subscriber = CoreAudioSubscriber(profile, topic, domain=self.domain)
            except Exception as exc:
                process.terminate()
                process.wait(timeout=1)
                process.stdin.close()
                process.stderr.close()
                self._last_error = str(exc)
                return {"state": "error", "error": self._last_error}
            self._process = process
            self._topic = topic
            self._frames = self._dropped = 0
            self._last_error = None
            self._stop.clear()
            self._worker = threading.Thread(target=self._playback_loop, daemon=True,
                                            name="s10-speaker-playback")
            self._worker.start()
        return {"state": "playing", "input_topic": topic,
                "topic_in": [{"topic": topic, "format": AUDIO_FORMAT,
                              "message_type": AUDIO_MESSAGE_TYPE}]}

    def _playback_loop(self):
        while not self._stop.is_set():
            subscriber, process = self._subscriber, self._process
            if subscriber is None or process is None:
                return
            if process.poll() is not None:
                self._fail_playback(f"aplay exited with {process.returncode}")
                return
            if not subscriber.is_alive():
                self._fail_playback("Core-domain audio subscriber exited")
                return
            item = subscriber.get(timeout=0.1)
            if item is None:
                continue
            audio_format, payload = item
            if (audio_format not in SUPPORTED_AUDIO_FORMATS or not payload or payload == AUDIO_EOF_MAGIC
                    or len(payload) % 2 or len(payload) > MAX_AUDIO_FRAME_BYTES):
                self._dropped += 1
                continue
            try:
                process.stdin.write(payload)
                self._frames += 1
            except (BrokenPipeError, OSError) as exc:
                if not self._stop.is_set():
                    self._fail_playback(str(exc))
                return

    def _fail_playback(self, error):
        self._last_error = error
        self._stop_playback()

    def _stop_playback(self):
        with self._lock:
            self._stop.set()
            subscriber, self._subscriber = self._subscriber, None
            process, self._process = self._process, None
            worker, self._worker = self._worker, None
            self._topic = ""
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=1)
        if subscriber:
            subscriber.stop()
        if worker and worker is not threading.current_thread():
            worker.join(timeout=1)
        if process is not None:
            for stream in (process.stdin, process.stderr):
                if stream:
                    stream.close()
        return {"state": "idle"}

    def dispatch(self, action, args):
        if action == "start":
            return self._start_playback(args.get("input_topic"))
        if action == "stop":
            return self._stop_playback()
        if action == "info":
            return {"state": "playing" if self._worker and self._worker.is_alive() else "idle",
                    "input_topic": self._topic or None, "frames_played": self._frames,
                    "frames_dropped": self._dropped, "last_error": self._last_error,
                    "mode": self.mode, "audio_host": self.host if self.mode == "ssh" else None}
        return None

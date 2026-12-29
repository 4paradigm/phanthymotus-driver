"""Shared recording encoder resolution without ROS or an installed encoder."""

import sys
import types
from unittest.mock import Mock

from common import ffmpeg


def test_wheel_encoder_is_available_without_ffmpeg_on_path(monkeypatch):
    wheel = types.SimpleNamespace(get_ffmpeg_exe=lambda: '/site/imageio_ffmpeg/binaries/ffmpeg')
    monkeypatch.setitem(sys.modules, 'imageio_ffmpeg', wheel)
    lookup = Mock(return_value=None)
    monkeypatch.setattr(ffmpeg.shutil, 'which', lookup)
    assert ffmpeg.ffmpeg_executable() == '/site/imageio_ffmpeg/binaries/ffmpeg'
    lookup.assert_not_called()


def test_without_the_wheel_ffmpeg_comes_from_path(monkeypatch):
    monkeypatch.setitem(sys.modules, 'imageio_ffmpeg', None)
    monkeypatch.setattr(ffmpeg.shutil, 'which', lambda name: '/usr/bin/ffmpeg')
    assert ffmpeg.ffmpeg_executable() == '/usr/bin/ffmpeg'


def test_without_any_encoder_the_result_is_none(monkeypatch):
    monkeypatch.setitem(sys.modules, 'imageio_ffmpeg', None)
    monkeypatch.setattr(ffmpeg.shutil, 'which', lambda name: None)
    assert ffmpeg.ffmpeg_executable() is None


def unsupported_platform():
    raise RuntimeError('No ffmpeg exe could be found')


def test_a_wheel_without_a_binary_falls_back_to_path(monkeypatch):
    monkeypatch.setitem(sys.modules, 'imageio_ffmpeg',
                        types.SimpleNamespace(get_ffmpeg_exe=unsupported_platform))
    monkeypatch.setattr(ffmpeg.shutil, 'which', lambda name: '/usr/bin/ffmpeg')
    assert ffmpeg.ffmpeg_executable() == '/usr/bin/ffmpeg'


def test_an_unsupported_platform_without_a_path_encoder_returns_none(monkeypatch):
    monkeypatch.setitem(sys.modules, 'imageio_ffmpeg',
                        types.SimpleNamespace(get_ffmpeg_exe=unsupported_platform))
    monkeypatch.setattr(ffmpeg.shutil, 'which', lambda name: None)
    assert ffmpeg.ffmpeg_executable() is None

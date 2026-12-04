"""The image build must load the same ARM64 bindings as the lidar worker."""

from pathlib import Path

from rokae.helios.lidar import SdkLidarClient


def test_image_loads_lidar_bindings_with_the_workers_runtime(monkeypatch):
    monkeypatch.delenv("HELIOS_LIDAR_SDK_PYTHON", raising=False)
    monkeypatch.delenv("HELIOS_LIDAR_SDK_LIB", raising=False)
    client = SdkLidarClient({})
    python = client._python.as_posix()
    lib = client._lib.as_posix()
    dockerfile = Path(__file__).resolve().parents[1] / "rokae/helios/Dockerfile"
    instructions = dockerfile.read_text(encoding="utf-8").replace("\\\n", " ").splitlines()
    smoke_checks = [line for line in instructions if line.startswith("RUN ") and f"{python} " in line]
    assert any(
        f"PYTHONPATH={lib}" in command
        and f"LD_LIBRARY_PATH={lib}" in command
        and "from point_cloud import has_point_cloud_dev, point_cloud_pub" in command
        and "from py_client_common import ClientConfig, init_client" in command
        for command in smoke_checks
    ), "build must import both VMR client APIs with the lidar worker's interpreter and libraries"

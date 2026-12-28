"""Keep the bundled Helios runtime visible in the Bot's service fragment."""

from pathlib import Path, PurePosixPath

import yaml


def test_bot_service_keeps_bundled_odometry_runtime_visible():
    service_file = Path(__file__).resolve().parents[1] / "rokae/helios/deploy/service.yml"
    service = yaml.safe_load(service_file.read_text(encoding="utf-8"))["rokae-helios"]
    runtime_dirs = (PurePosixPath("/opt/sdk-python"), PurePosixPath("/opt/vmr-sdk"))
    for mount in [*service.get("volumes", []), *service.get("tmpfs", [])]:
        if isinstance(mount, dict):
            target = mount["target"]
        else:
            fields = mount.rsplit(":", 2)
            target = fields[-1] if fields[-1].startswith("/") else fields[-2]
        dest = PurePosixPath(target)
        for runtime in runtime_dirs:
            assert not (runtime.is_relative_to(dest) or dest.is_relative_to(runtime)), dest


def test_image_copies_every_driver_module():
    # The Dockerfile lists modules explicitly; a new module left out only fails in the image.
    driver = Path(__file__).resolve().parents[1] / "rokae/helios"
    copied = {name for line in (driver / "Dockerfile").read_text(encoding="utf-8").splitlines()
              if line.startswith("COPY ") for name in line.split()[1:-1]}
    assert sorted(path.name for path in driver.glob("*.py") if path.name not in copied) == []

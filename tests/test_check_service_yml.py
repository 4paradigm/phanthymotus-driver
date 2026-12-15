"""M20's separate Core profile must use the mounted file."""

from pathlib import Path

import pytest
import yaml

from scripts.check_service_yml import PROFILE, check

DRIVER = "deep_robotics/lynx_m20"
SERVICE = Path(__file__).resolve().parents[1] / DRIVER / "deploy/service.yml"


@pytest.mark.parametrize("suffix", [None, "", "=", "=/wrong.xml", "=" + PROFILE])
def test_m20_core_profile(tmp_path, suffix):
    service = yaml.safe_load(SERVICE.read_text(encoding="utf-8"))
    env = service["deep-robotics-lynx-m20"]["environment"]
    key = "M20_CORE_FASTDDS_PROFILE"
    env.remove(f"{key}={PROFILE}")
    if suffix is not None:
        env.append(key + suffix)
    path = tmp_path / "service.yml"
    path.write_text(yaml.safe_dump(service), encoding="utf-8")
    errors, _ = check(path, DRIVER)
    assert bool(errors) == (suffix != "=" + PROFILE)

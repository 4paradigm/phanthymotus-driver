"""Independent subscriber process, alongside the two arms and front camera."""

from common.vendor_runtime import run_driver

from .world import WorldCard


def build_plugins(config, namespace, ros):
    return [WorldCard(config, namespace, ros)]


if __name__ == "__main__":
    run_driver(
        __file__,
        "agilex-piper-dual-system-driver",
        "agilex-piper-dual-system",
        build_plugins,
        listen_host="127.0.0.1",
    )

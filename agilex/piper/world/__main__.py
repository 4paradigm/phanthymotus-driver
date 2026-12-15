"""Independent subscriber process, alongside the two arms and front camera."""

from common.vendor_runtime import run_driver

from . import WorldCard


def build_plugins(config, namespace, ros):
    return [WorldCard(config, namespace, ros)]


if __name__ == "__main__":
    run_driver(
        __file__, "agilex-piper-world-driver", "agilex-piper-world", build_plugins, listen_host="127.0.0.1"
    )

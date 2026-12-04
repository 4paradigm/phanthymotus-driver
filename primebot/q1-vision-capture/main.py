"""MCP entry point for the standalone Q1 vision capture driver."""

from common.vendor_runtime import run_driver
from media_preview import MediaPreview
from vision_capture import VisionCaptureCard


def build_plugins(config, namespace, ros):
    return [VisionCaptureCard(config["vision_capture"], MediaPreview(namespace, ros))]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-vision-capture", "primebot-q1-vision-capture", build_plugins)

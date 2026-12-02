"""Offline smoke check; no camera subscription, model load or motion command."""
import os

import rclpy
from rclpy.executors import SingleThreadedExecutor


def main():
    os.environ.setdefault("CONFIG_PATH", "/work/helios-pose.yaml")
    import main as perception

    cfg = perception._load_config()
    assert [key for key, value in cfg["plugins"].items()
            if value.get("enabled")] == ["pose"]
    rclpy.init(domain_id=42)
    executor = SingleThreadedExecutor()
    try:
        bundle = perception.PerceptionBundle(cfg, executor)
        assert len(bundle._plugins) == 1, "Unexpected/missing perception plugins"
        plugin = bundle._plugins[0]
        assert type(plugin).__name__ == "PosePerceptionPlugin"
        assert any(tool["name"] == "pose" for tool in plugin.get_tools())
        print("POSE_ONLY_CONFIG_OK; POSE_CARD_IMPORT_OK")
    finally:
        executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

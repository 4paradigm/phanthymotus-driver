"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from common.vendor_runtime import run_driver
from battery import BatteryCard
from touch import TouchCard


def build_plugins(config, namespace, ros):
    source = config["ros"].get("head_contact_topic")
    topic = source.strip() if isinstance(source, str) else None
    touch = TouchCard(namespace, ros, topic)
    return [touch, BatteryCard(namespace, ros, config["ros"]["robot_domain_id"], touch)]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)

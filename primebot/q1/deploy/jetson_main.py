"""Jetson entry for the Q1 joints, expression and screen_media cards."""
from common.vendor_runtime import run_driver
from joints import JointsCard
from expression import ExpressionCard
from screen_media import ScreenMediaCard

def plugins(config, namespace, ros):
    domain = config["ros"]["robot_domain_id"]
    expression = ExpressionCard(domain)
    return [
        JointsCard(namespace, ros, domain),
        expression,
        ScreenMediaCard.from_config(domain, config.get("screen_media", {}), expression.lock),
    ]

if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "q1-jetson-joints-expression", plugins)

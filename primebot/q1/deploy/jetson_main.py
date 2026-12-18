"""Jetson entry for the integrated Q1 joints and expression cards."""
from common.vendor_runtime import run_driver
from joints import JointsCard
from expression import ExpressionCard

def plugins(config, namespace, ros):
    domain = config["ros"]["robot_domain_id"]
    return [JointsCard(namespace, ros, domain),
            ExpressionCard(domain, config.get("expression", {}))]

if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "q1-jetson-joints-expression", plugins)

"""Compatibility imports for G1 deployments and existing integrations."""
import sys

from common.skill_workbench import TeachingPlugin, package, service

sys.modules[__name__ + ".service"] = service
sys.modules[__name__ + ".package"] = package
__all__ = ["TeachingPlugin"]

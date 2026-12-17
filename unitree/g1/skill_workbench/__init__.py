"""Compatibility imports for existing G1 clients and their policy hooks."""
import sys

from common.skill_workbench import TeachingPlugin, package, service

# Keep one module instance so the G1 policy hook still targets the active service.
sys.modules[__name__ + ".service"] = service
sys.modules[__name__ + ".package"] = package

__all__ = ["TeachingPlugin"]

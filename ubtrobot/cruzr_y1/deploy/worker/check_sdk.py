#!/usr/bin/env python3
"""Check the board-provided interpreter/SDK without initializing the robot."""
import importlib
import importlib.metadata
import json
import sys


REQUIRED = {
    "rosa": ("RobotAppContext", "init", "spin", "shutdown"),
    "rosa.hardware": ("Camera", "Chassis", "ChassisVelocity", "ImuSensor",
                      "JointGroupController", "JointControlService", "JointTarget",
                      "Lidar2DSensor", "LightColor", "LightEffect", "LightGroupController"),
    "rosa.behavior": ("SkillCatalog", "WorkflowRepository", "WorkflowScheduler",
                      "CreateWorkflowInput", "SkillRef"),
}


def main():
    if sys.version_info < (3, 9):
        sys.exit("Worker requires Python >=3.9 in the board-provided SDK environment.")
    try:
        modules = {}
        for name, attributes in REQUIRED.items():
            module = modules[name] = importlib.import_module(name)
            for attribute in attributes:
                if not hasattr(module, attribute):
                    raise ImportError(f"{name}.{attribute} is missing")
    except (ImportError, OSError) as exc:
        sys.exit(f"Board ROSA SDK preflight failed: {exc}. "
                 "Set WORKER_PYTHON to the vendor-provisioned SDK interpreter; "
                 "this installer does not download the SDK.")
    versions = {}
    for name in ("cruzry1", "rosa"):
        try:
            versions[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            pass
    print(json.dumps({"python": sys.executable, "sdk_versions": versions,
                      "rosa_module": getattr(modules["rosa"], "__file__", None),
                      "check": "imports_only; hardware compatibility not verified"}))


if __name__ == "__main__":
    main()

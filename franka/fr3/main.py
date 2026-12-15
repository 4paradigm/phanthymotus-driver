#!/usr/bin/env python3
"""Franka entry point using the shared Driver runtime."""

# =============================================================================
# 文件：franka/fr3/main.py
# 作用：进程入口，仅 14 行。容器/service 以 `python3 -m franka.fr3.main` 启动本文件，
#       它把 driver_id、server_name、build_plugins 交给共享运行时，自身不含任何业务逻辑。
#
# 定义：无函数、无类，只有一个 `if __name__ == "__main__":` 调用块。
#
# 上游调用本文件的：franka/fr3/Dockerfile、franka/fr3/deploy/service.yml（容器入口）。
# 本文件调用的：common/vendor_runtime.py:run_driver，
#               device.py:build_plugins（以回调形式传入，稍后由 run_driver 调用）。
# =============================================================================

from common.vendor_runtime import run_driver
from device import build_plugins


if __name__ == "__main__":
    run_driver(
        __file__,
        driver_id="franka-fr3-driver",
        server_name="franka-fr3",
        build_plugins=build_plugins,
    )

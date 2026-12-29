"""Resolve the driver's flat modules in the repository-root pytest runner."""
from pathlib import Path
import sys

driver = str(Path(__file__).resolve().parents[1])
if driver not in sys.path:
    sys.path.insert(0, driver)

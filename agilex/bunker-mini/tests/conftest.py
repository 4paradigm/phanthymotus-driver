"""Use the checked-out flat driver modules when pytest starts at repository root."""
from pathlib import Path
import sys

DRIVER_DIR = str(Path(__file__).resolve().parents[1])
if DRIVER_DIR not in sys.path:
    sys.path.insert(0, DRIVER_DIR)

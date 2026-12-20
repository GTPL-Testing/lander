import sys
from pathlib import Path

PROPULSION_DIR = Path(__file__).resolve().parents[1]
DATA_DIR = Path(__file__).resolve().parent / "data"
if str(PROPULSION_DIR) not in sys.path:
    sys.path.insert(0, str(PROPULSION_DIR))

"""The generators live in tools/ and the URDF source in description/urdf/: both importable from the tests."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "description" / "urdf")]

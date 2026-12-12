"""Shared paths; makes the pure-numpy platform study modules (cad/mobile_platform) importable."""
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parents[1]
ROOT = SIM.parent
ASSETS = SIM / "assets"
MEN = str(SIM / "third_party" / "menagerie")
OUT = ROOT / "out" / "sim"
if str(ROOT / "cad") not in sys.path:
    sys.path.insert(0, str(ROOT / "cad"))

from mobile_platform import kin, layout  # noqa: E402,F401

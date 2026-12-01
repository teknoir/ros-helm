"""Make the modules from ../nviros-humanoid importable in the tests."""

import os
import sys

MODULE_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "nviros-humanoid"
)
if MODULE_DIR not in sys.path:
    sys.path.insert(0, MODULE_DIR)

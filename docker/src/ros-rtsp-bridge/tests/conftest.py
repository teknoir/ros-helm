"""Make `ros_rtsp_bridge` importable when pytest runs from the package root."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

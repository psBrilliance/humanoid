"""Puts rover/bridge on the import path for the tests (the bridge modules import each other by name)."""
import os
import sys

BRIDGE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "bridge")
if BRIDGE not in sys.path:
  sys.path.insert(0, BRIDGE)

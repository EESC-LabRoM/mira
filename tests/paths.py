import os

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
IMAV_BT = os.path.join(REPO, "adapters", "ros", "imav_bt")
ARENA = os.path.join(REPO, "sim", "imav_arena")
HOTSPOT = os.path.join(REPO, "adapters", "perception", "hotspot_detector")
CALIBRATION = os.path.join(REPO, "app", "urdf", "mira_description", "calibration")

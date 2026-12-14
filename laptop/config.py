"""Jetson-side settings. Every value can be overridden by an environment variable
(the systemd unit sets them). Keep your own rpi/config.py instead if it already
defines all of these names."""
import os

BASE_DIR = os.path.dirname(os.path.abspath(__file__))

AUTO_DETECT_PORTS = os.getenv("GCS_AUTO_DETECT_PORTS", "1").lower() not in ("0", "false", "no")

RADIO_PORT = os.getenv("GCS_RADIO_PORT", "COM12")
RADIO_BAUD = int(os.getenv("GCS_RADIO_BAUD", "57600"))


RADIO2_PORT = os.getenv("GCS_RADIO2_PORT", "COM3")  # drone 2
RADIO2_BAUD = int(os.getenv("GCS_RADIO2_BAUD", "57600"))


WEB_HOST = os.getenv("GCS_WEB_HOST", "127.0.0.1")
WEB_PORT = int(os.getenv("GCS_WEB_PORT", "5000"))
MISSION_DIR = os.getenv("GCS_MISSION_DIR", os.path.join(BASE_DIR, "missions"))
RADIO_TIMEOUT = float(os.getenv("GCS_RADIO_TIMEOUT", "8"))
CHUNK_BYTES = int(os.getenv("GCS_CHUNK_BYTES", "360"))

# Directories
DATA_DIR = os.path.join(BASE_DIR, "data")
UPLOAD_DIR = os.path.join(DATA_DIR, "uploads")
VIDEO_OUTPUT_DIR = os.path.join(DATA_DIR, "outputs")

# Survivor CSV files
MANUAL_CSV_PATH = os.path.join(
    UPLOAD_DIR, "manual_survivors.csv"
)

DRONE1_CSV_PATH = os.path.join(
    DATA_DIR, "drone1_survivors.csv"
)

# Drone 2 mission
DRONE2_MISSION_PATH = os.path.join(
    MISSION_DIR, "drone2_mission.waypoints"
)

# Create the directories automatically when the backend starts
os.makedirs(UPLOAD_DIR, exist_ok=True)
os.makedirs(VIDEO_OUTPUT_DIR, exist_ok=True)
os.makedirs(MISSION_DIR, exist_ok=True)

PIXHAWK_PORT = os.getenv("PIXHAWK_PORT", "/dev/ttyACM0")
PIXHAWK_BAUD = int(os.getenv("PIXHAWK_BAUD", "115200"))
PIXHAWK_CONNECTION_MODE = os.getenv("PIXHAWK_CONNECTION_MODE", "serial")   # "serial" or "udp"
LIDAR_ENABLED = os.getenv("LIDAR_ENABLED", "1") == "1"
TELEMETRY_PERIOD = float(os.getenv("GCS_TELEMETRY_PERIOD", "1.0"))
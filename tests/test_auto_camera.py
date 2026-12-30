"""Offline unit tests for camera idle startup and flight-lifecycle auto start/stop."""
import contextlib
import os
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
JETSON_DIR = os.path.join(ROOT, "jetson")


def _load_jetson_modules():
    """Import jetson vision_geotag and radio_bridge cleanly with lightweight stubs."""
    # Remove any previously cached laptop-scoped modules of the same name.
    saved = {}
    for mod_name in ("config", "protocol", "port_detector", "radio_bridge", "vision_geotag", "annotate_video"):
        if mod_name in sys.modules:
            saved[mod_name] = sys.modules.pop(mod_name)
    for mod_name in ("torch", "cv2", "ultralytics", "pyrealsense2", "pandas"):
        if mod_name in sys.modules:
            saved[mod_name] = sys.modules.pop(mod_name)

    pipe_state = {"starts": 0, "stops": 0}

    torch = types.ModuleType("torch")
    torch.cuda = types.SimpleNamespace(is_available=lambda: False)

    @contextlib.contextmanager
    def _no_grad():
        yield

    torch.no_grad = _no_grad
    sys.modules["torch"] = torch

    cv2 = types.ModuleType("cv2")
    cv2.FONT_HERSHEY_SIMPLEX = 0
    cv2.rectangle = lambda *a, **k: None
    cv2.putText = lambda *a, **k: None
    cv2.imwrite = lambda *a, **k: True
    cv2.VideoWriter = lambda *a, **k: None
    cv2.VideoWriter_fourcc = lambda *a: 0
    sys.modules["cv2"] = cv2

    class FakeYOLO:
        device = "cpu"

        def __init__(self, path):
            self.path = path

        def to(self, dev):
            pass

    ul = types.ModuleType("ultralytics")
    ul.YOLO = FakeYOLO
    sys.modules["ultralytics"] = ul

    class FakePipe:
        def start(self, cfg):
            pipe_state["starts"] += 1
            intr = types.SimpleNamespace(fx=900.0, fy=900.0, ppx=640.0, ppy=360.0)
            return types.SimpleNamespace(
                get_stream=lambda st: types.SimpleNamespace(
                    as_video_stream_profile=lambda: types.SimpleNamespace(get_intrinsics=lambda: intr)
                )
            )

        def stop(self):
            pipe_state["stops"] += 1

    rs = types.ModuleType("pyrealsense2")
    rs.pipeline = FakePipe
    rs.config = lambda: types.SimpleNamespace(enable_stream=lambda *a, **k: None)
    rs.stream = types.SimpleNamespace(color=0)
    rs.format = types.SimpleNamespace(bgr8=0)
    rs.rs2_fov = lambda intr: (70.3, 43.2)
    sys.modules["pyrealsense2"] = rs

    pd = types.ModuleType("pandas")
    sys.modules["pandas"] = pd

    sys.path.insert(0, JETSON_DIR)
    import vision_geotag
    import radio_bridge as jetson_radio_bridge

    return vision_geotag, jetson_radio_bridge, pipe_state, saved


def _restore_modules(saved):
    if JETSON_DIR in sys.path:
        sys.path.remove(JETSON_DIR)
    for mod_name in ("config", "protocol", "port_detector", "radio_bridge", "vision_geotag", "annotate_video",
                     "torch", "cv2", "ultralytics", "pyrealsense2", "pandas"):
        sys.modules.pop(mod_name, None)
    sys.modules.update(saved)


class FakeVision:
    def __init__(self, running=False):
        self.camera_running = running
        self.starts = 0
        self.stops = 0
        self.lock = threading.Lock()

    def start_camera(self):
        with self.lock:
            if self.camera_running:
                return
            self.starts += 1
            self.camera_running = True

    def stop_camera(self):
        with self.lock:
            if not self.camera_running:
                return
            self.stops += 1
            self.camera_running = False


def _wait_until(predicate, timeout=1.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return predicate()


class AutoCameraTests(unittest.TestCase):
    def setUp(self):
        self.vision_geotag, self.jrb, self.pipe_state, self.saved = _load_jetson_modules()
        self.tmpdir = tempfile.TemporaryDirectory()
        self.orig_out = self.vision_geotag.OUTPUT_FOLDER
        self.vision_geotag.OUTPUT_FOLDER = self.tmpdir.name

    def tearDown(self):
        self.vision_geotag.OUTPUT_FOLDER = self.orig_out
        self.tmpdir.cleanup()
        _restore_modules(self.saved)

    def test_geotagger_starts_idle_by_default_and_initializes_k_on_start(self):
        gt = self.vision_geotag.Geotagger(model_path="fake.pt")
        self.assertFalse(gt.camera_running)
        self.assertFalse(gt.recording)
        self.assertIsNone(gt.K)
        self.assertEqual(self.pipe_state["starts"], 0)

        with mock.patch.object(self.vision_geotag, "open_video_writer", return_value=(None, None)):
            gt.start_camera()
            self.assertTrue(gt.camera_running)
            self.assertTrue(gt.recording)
            self.assertIsNotNone(gt.K)
            self.assertEqual(self.pipe_state["starts"], 1)

            # Calling start_camera again while running is a no-op
            gt.start_camera()
            self.assertEqual(self.pipe_state["starts"], 1)

            gt.stop_camera()
            self.assertFalse(gt.camera_running)
            self.assertFalse(gt.recording)
            self.assertEqual(self.pipe_state["stops"], 1)

            # Calling stop_camera again while stopped is a no-op
            gt.stop_camera()
            self.assertEqual(self.pipe_state["stops"], 1)

    def test_radio_bridge_auto_starts_and_stops_across_multiple_flights(self):
        rb = self.jrb.RadioBridge(pixhawk=None)
        vision = FakeVision(running=False)
        rb.vision_thread = vision

        # Boot while disarmed -> camera stays OFF
        rb._on_armed_state("DISARMED")
        time.sleep(0.05)
        self.assertFalse(vision.camera_running)
        self.assertEqual(vision.starts, 0)

        # Flight 1 starts (DISARMED -> ARMED) -> camera auto-starts
        rb._on_armed_state("ARMED")
        self.assertTrue(_wait_until(lambda: vision.camera_running))
        self.assertEqual(vision.starts, 1)

        # Manual stop mid-flight stays stopped on further ARMED ticks
        vision.stop_camera()
        self.assertFalse(vision.camera_running)
        rb._on_armed_state("ARMED")
        time.sleep(0.05)
        self.assertFalse(vision.camera_running)
        self.assertEqual(vision.starts, 1)

        # Landing/disarm while camera already stopped -> harmless no-op
        rb._on_armed_state("DISARMED")
        time.sleep(0.05)
        self.assertEqual(vision.stops, 1)

        # Flight 2 starts -> auto-starts again
        rb._on_armed_state("ARMED")
        self.assertTrue(_wait_until(lambda: vision.camera_running))
        self.assertEqual(vision.starts, 2)

        # Flight 2 lands/disarms -> auto-stops automatically
        rb._on_armed_state("DISARMED")
        self.assertTrue(_wait_until(lambda: not vision.camera_running))
        self.assertEqual(vision.stops, 2)
        self.assertTrue(any("auto-stopped" in e["message"] for e in rb.events))

    def test_already_on_camera_stays_on_when_flight_starts(self):
        rb = self.jrb.RadioBridge(pixhawk=None)
        vision = FakeVision(running=True)
        rb.vision_thread = vision

        rb._on_armed_state("DISARMED")
        time.sleep(0.05)
        self.assertTrue(vision.camera_running)

        rb._on_armed_state("ARMED")
        time.sleep(0.05)
        self.assertTrue(vision.camera_running)
        self.assertEqual(vision.starts, 0)

        # Disarming after flight still stops it automatically
        rb._on_armed_state("DISARMED")
        self.assertTrue(_wait_until(lambda: not vision.camera_running))
        self.assertEqual(vision.stops, 1)

    def test_start_request_triggers_auto_start_when_camera_off(self):
        class FakePixhawk:
            telemetry = {"armed": "DISARMED"}

            def start_mission(self):
                return {"ok": True}

            def arm_vehicle(self):
                return {"armed": True}

            def disarm_vehicle(self):
                return {"armed": False}

        rb = self.jrb.RadioBridge(pixhawk=FakePixhawk())
        vision = FakeVision(running=False)
        rb.vision_thread = vision

        rb._handle("START_REQUEST", {"operator_confirmed": True})
        self.assertTrue(_wait_until(lambda: vision.camera_running))
        self.assertEqual(vision.starts, 1)

        rb._handle("DISARM_REQUEST", {"operator_confirmed": True})
        self.assertTrue(_wait_until(lambda: not vision.camera_running))
        self.assertEqual(vision.stops, 1)

        # Manual Start/Stop commands continue to work unchanged
        rb._handle("VISION_START", {})
        self.assertTrue(vision.camera_running)
        rb._handle("VISION_STOP", {})
        self.assertFalse(vision.camera_running)


if __name__ == "__main__":
    unittest.main()

"""Offline unit tests for session-scoped traffic logging (last 500 entries per file)."""
import os
import sys
import tempfile
import unittest
from unittest import mock

LAPTOP_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "laptop"))
if LAPTOP_DIR not in sys.path:
    sys.path.insert(0, LAPTOP_DIR)

import api_proxy
from radio_bridge import RadioBridge


class TrafficLoggerTests(unittest.TestCase):
    def test_log_dir_anchored_to_laptop_dir(self):
        expected = os.path.join(LAPTOP_DIR, "log")
        self.assertEqual(os.path.abspath(api_proxy.LOG_DIR), os.path.abspath(expected))
        self.assertEqual(api_proxy.MAX_ENTRIES, 500)

    def test_lazy_startup_creates_session_file_and_writes_entries(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            logger = api_proxy.FastSideBySideLogger(log_dir=tmpdir, max_entries=500, flush_interval=0.05)
            self.assertIsNone(logger.filepath)
            self.assertEqual(os.listdir(tmpdir), [])

            logger.log("TELEM", {"drone": "drone1", "seq": 1})
            logger.log("GCS", {"drone": "drone1", "type": "PING"})
            logger.close()

            self.assertIsNotNone(logger.filepath)
            name = os.path.basename(logger.filepath)
            self.assertTrue(name.startswith("flight_") and name.endswith(".log"), name)
            with open(logger.filepath, encoding="utf-8") as f:
                lines = f.read().splitlines()

            # 2 header lines + 2 entries
            self.assertEqual(len(lines), 4)
            self.assertIn("TELEM", lines[0])
            self.assertIn("GCS", lines[0])
            self.assertIn('"seq":1', lines[2])
            self.assertIn('"type":"PING"', lines[3])

    def test_caps_session_file_to_last_500_entries(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            logger = api_proxy.FastSideBySideLogger(log_dir=tmpdir, max_entries=500, flush_interval=0.05)
            for i in range(750):
                logger.log("TELEM", {"seq": i})
            logger.close()

            with open(logger.filepath, encoding="utf-8") as f:
                lines = f.read().splitlines()

            self.assertEqual(len(lines), 502)  # 2 header lines + last 500 entries
            self.assertIn('"seq":250', lines[2])
            self.assertIn('"seq":749', lines[-1])
            self.assertFalse(os.path.exists(logger.filepath + ".tmp"))

    def test_separate_sessions_create_separate_files(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            l1 = api_proxy.FastSideBySideLogger(log_dir=tmpdir, max_entries=500)
            l1.log("GCS", {"session": 1})
            l1.close()

            l2 = api_proxy.FastSideBySideLogger(log_dir=tmpdir, max_entries=500)
            l2.log("GCS", {"session": 2})
            l2.close()

            self.assertNotEqual(l1.filepath, l2.filepath)
            files = sorted(f for f in os.listdir(tmpdir) if f.endswith(".log"))
            self.assertEqual(len(files), 2)

    def test_radio_bridge_emits_gcs_and_telem_traffic(self):
        captured = []
        rb = RadioBridge(
            port="socket://fake",
            traffic_logger=lambda src, data: captured.append((src, data)),
            drone_id="drone1",
        )
        rb._log_event("Ground radio opened")
        self.assertEqual(captured[-1][0], "GCS")
        self.assertEqual(captured[-1][1]["drone"], "drone1")
        self.assertEqual(captured[-1][1]["event"], "Ground radio opened")

        # Heartbeat text log should not duplicate TELEM entries
        before = len(captured)
        rb._log_event("Telemetry alive: LOITER | no GPS fix", emit_traffic=False)
        self.assertEqual(len(captured), before)

        # Outgoing request redacts MISSION_CHUNK base64 payload
        with mock.patch.object(rb, "_write"), \
             mock.patch.object(rb.requests, "wait", return_value={"ok": True}):
            rb.request("MISSION_CHUNK", {"transfer_id": "t1", "index": 0, "data": "QUJDRA=="}, timeout=1, attempts=1)

        self.assertEqual(captured[-1][0], "GCS")
        self.assertEqual(captured[-1][1]["type"], "MISSION_CHUNK")
        self.assertNotIn("data", captured[-1][1]["payload"])
        self.assertEqual(captured[-1][1]["payload"]["data_len"], 8)

    def test_radio_bridge_swallows_logger_errors(self):
        def boom(src, data):
            raise RuntimeError("disk full")

        rb = RadioBridge(port="socket://fake", traffic_logger=boom, drone_id="drone2")
        rb._log_event("Still works")
        self.assertEqual(rb.events[-1]["message"], "Still works")

    def test_api_proxy_bridges_are_wired_to_logger(self):
        self.assertIsNotNone(api_proxy.bridge.traffic_logger)
        self.assertEqual(api_proxy.bridge.drone_id, "drone1")
        self.assertIsNotNone(api_proxy.drone2_bridge.traffic_logger)
        self.assertEqual(api_proxy.drone2_bridge.drone_id, "drone2")


if __name__ == "__main__":
    unittest.main()

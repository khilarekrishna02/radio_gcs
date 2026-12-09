"""Offline tests for automatic laptop-to-Jetson radio discovery and connection."""
import json
import os
import sys
import unittest
from unittest import mock

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
LAPTOP_DIR = os.path.join(ROOT, "laptop")
JETSON_DIR = os.path.join(ROOT, "jetson")
if LAPTOP_DIR not in sys.path:
    sys.path.insert(0, LAPTOP_DIR)

# Clear jetson-scoped caches if test_jetson_wiring ran first in unittest discover.
for mod_name in ("config", "protocol", "port_detector", "radio_bridge"):
    mod = sys.modules.get(mod_name)
    if mod is not None and getattr(mod, "__file__", "").startswith(JETSON_DIR):
        del sys.modules[mod_name]

import api_proxy
import port_detector


class _FakeSerial:
    def __init__(self, lines):
        self._lines = list(lines)
        self.writes = []
        self.closed = False

    def write(self, data):
        self.writes.append(data)

    def flush(self):
        pass

    def readline(self):
        if self._lines:
            return self._lines.pop(0)
        return b""

    def close(self):
        self.closed = True


class AutoConnectTests(unittest.TestCase):
    def setUp(self):
        self.orig_d1 = (
            api_proxy.bridge.port,
            api_proxy.bridge.running,
            api_proxy.bridge_errors["drone1"],
            api_proxy._drone1_auto_assigned,
        )
        self.orig_d2 = (
            api_proxy.drone2_bridge.port,
            api_proxy.drone2_bridge.running,
            api_proxy.bridge_errors["drone2"],
        )
        api_proxy.bridge.port = None
        api_proxy.bridge.running = False
        api_proxy.bridge_errors["drone1"] = None
        api_proxy._drone1_auto_assigned = False
        api_proxy.drone2_bridge.port = None
        api_proxy.drone2_bridge.running = False
        api_proxy.bridge_errors["drone2"] = None

    def tearDown(self):
        (
            api_proxy.bridge.port,
            api_proxy.bridge.running,
            api_proxy.bridge_errors["drone1"],
            api_proxy._drone1_auto_assigned,
        ) = self.orig_d1
        (
            api_proxy.drone2_bridge.port,
            api_proxy.drone2_bridge.running,
            api_proxy.bridge_errors["drone2"],
        ) = self.orig_d2

    def test_ignores_bluetooth_ports_for_usb_radio(self):
        def fake_info(port):
            if port == "COM3":
                return "standard serial over bluetooth link bthenum"
            if port == "COM13":
                return "silicon labs cp210x usb to uart bridge 10c4:ea60"
            return ""

        with mock.patch("port_detector.list_candidate_ports", return_value=["COM3", "COM13"]), \
             mock.patch("port_detector.inspect_port_info", side_effect=fake_info):
            self.assertEqual(port_detector.detect_radio_port(), "COM13")
            self.assertEqual(port_detector.list_usb_radio_candidates(), ["COM13"])

    def test_probe_jetson_radio_port_identifies_live_telemetry(self):
        telem = (json.dumps({"v": 1, "type": "TELEMETRY", "payload": {"mode": "GUIDED"}}) + "\n").encode()
        ports_map = {
            "COM4": _FakeSerial([]),
            "COM13": _FakeSerial([telem]),
        }

        def fake_open(port, **kwargs):
            return ports_map[port]

        with mock.patch("port_detector.serial.serial_for_url", side_effect=fake_open):
            found = port_detector.probe_jetson_radio_port(["COM4", "COM13"], timeout=0.1)
        self.assertEqual(found, "COM13")
        self.assertTrue(ports_map["COM4"].closed)
        self.assertTrue(ports_map["COM13"].closed)

    def test_try_auto_connect_drone1_single_candidate_without_prompts(self):
        def fake_start(self_bridge):
            self_bridge.running = True

        with mock.patch.dict(os.environ, {}, clear=False), \
             mock.patch("api_proxy.list_usb_radio_candidates", return_value=["COM13"]), \
             mock.patch.object(api_proxy.RadioBridge, "start", autospec=True, side_effect=fake_start):
            os.environ.pop("GCS_RADIO_PORT", None)
            ok = api_proxy.try_auto_connect_drone1()
        self.assertTrue(ok)
        self.assertEqual(api_proxy.bridge.port, "COM13")
        self.assertTrue(api_proxy.bridge.running)
        self.assertTrue(api_proxy._drone1_auto_assigned)

    def test_try_auto_connect_drone1_probes_among_multiple_radios(self):
        api_proxy.drone2_bridge.port = "COM8"

        def fake_start(self_bridge):
            self_bridge.running = True

        with mock.patch("api_proxy.list_usb_radio_candidates", return_value=["COM9", "COM13"]) as m_list, \
             mock.patch("api_proxy.probe_jetson_radio_port", return_value="COM13") as m_probe, \
             mock.patch.object(api_proxy.RadioBridge, "start", autospec=True, side_effect=fake_start):
            ok = api_proxy.try_auto_connect_drone1()
        self.assertTrue(ok)
        m_list.assert_called_once_with(exclude_ports=["COM8"])
        m_probe.assert_called_once_with(["COM9", "COM13"], baud=api_proxy.bridge.baud, timeout=1.4)
        self.assertEqual(api_proxy.bridge.port, "COM13")


if __name__ == "__main__":
    unittest.main()

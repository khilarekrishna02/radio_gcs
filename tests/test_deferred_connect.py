"""Offline unit tests for deferred/on-demand dual-drone connection."""
import os
import sys
import unittest
from unittest import mock

LAPTOP_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "laptop"))
if LAPTOP_DIR not in sys.path:
    sys.path.insert(0, LAPTOP_DIR)

import port_detector
import api_proxy


class PortDetectorDeferredTests(unittest.TestCase):
    def test_list_candidate_ports_deduplicates_by_realpath(self):
        with mock.patch("port_detector.glob.glob") as m_glob, \
             mock.patch("port_detector.os.path.realpath") as m_real, \
             mock.patch("port_detector.serial.tools.list_ports.comports", return_value=[]):
            def fake_glob(pattern):
                if "by-id" in pattern:
                    return ["/dev/serial/by-id/usb-radio1"]
                if "ttyUSB" in pattern:
                    return ["/dev/ttyUSB0"]
                return []
            m_glob.side_effect = fake_glob
            m_real.side_effect = lambda p: "/dev/ttyUSB0" if ("radio1" in p or "ttyUSB0" in p) else p

            ports = port_detector.list_candidate_ports()
            self.assertEqual(ports, ["/dev/serial/by-id/usb-radio1"])

    def test_startup_later_defers_both_without_waiting(self):
        with mock.patch("port_detector.list_candidate_ports", return_value=[]), \
             mock.patch("builtins.input", side_effect=["later"]), \
             mock.patch("port_detector.wait_for_new_port") as m_wait:
            scan, delivery = port_detector.setup_radio_ports_interactive()
            self.assertIsNone(scan)
            self.assertIsNone(delivery)
            m_wait.assert_not_called()

    def test_startup_drone1_now_drone2_later(self):
        with mock.patch("port_detector.list_candidate_ports", return_value=["/dev/ttyUSB0"]), \
             mock.patch("builtins.input", side_effect=["now", "s", "later"]), \
             mock.patch("port_detector.wait_for_new_port") as m_wait:
            scan, delivery = port_detector.setup_radio_ports_interactive()
            self.assertEqual(scan, "/dev/ttyUSB0")
            self.assertIsNone(delivery)
            m_wait.assert_not_called()

    def test_startup_both_now_when_two_present(self):
        with mock.patch("port_detector.list_candidate_ports", return_value=["/dev/ttyUSB0", "/dev/ttyUSB1"]), \
             mock.patch("port_detector.inspect_port_info", return_value="cp210x"), \
             mock.patch("builtins.input", side_effect=["now", "1", "s", "now"]):
            scan, delivery = port_detector.setup_radio_ports_interactive()
            self.assertEqual(scan, "/dev/ttyUSB0")
            self.assertEqual(delivery, "/dev/ttyUSB1")

    def test_connect_command_only_asks_other_when_one_connected(self):
        # Drone 1 already connected on /dev/ttyUSB0; Drone 2 newly plugged on /dev/ttyUSB1
        with mock.patch("port_detector.list_candidate_ports", return_value=["/dev/ttyUSB0", "/dev/ttyUSB1"]), \
             mock.patch("builtins.input") as m_input:
            scan, delivery = port_detector.connect_missing_drones_interactive(
                scan_port="/dev/ttyUSB0",
                del_port=None,
                ask_initial=False,
            )
            self.assertEqual(scan, "/dev/ttyUSB0")
            self.assertEqual(delivery, "/dev/ttyUSB1")
            m_input.assert_not_called()

    def test_connect_command_only_asks_drone1_when_drone2_connected(self):
        with mock.patch("port_detector.list_candidate_ports", return_value=["/dev/ttyUSB0", "/dev/ttyUSB1"]), \
             mock.patch("builtins.input") as m_input:
            scan, delivery = port_detector.connect_missing_drones_interactive(
                scan_port=None,
                del_port="/dev/ttyUSB1",
                ask_initial=False,
            )
            self.assertEqual(scan, "/dev/ttyUSB0")
            self.assertEqual(delivery, "/dev/ttyUSB1")
            m_input.assert_not_called()

    def test_connect_command_asks_both_when_neither_connected(self):
        with mock.patch("port_detector.list_candidate_ports", return_value=["/dev/ttyUSB0", "/dev/ttyUSB1"]), \
             mock.patch("port_detector.inspect_port_info", return_value="cp210x"), \
             mock.patch("builtins.input", side_effect=["1", "d", "now"]):
            scan, delivery = port_detector.connect_missing_drones_interactive(
                scan_port=None,
                del_port=None,
                ask_initial=False,
            )
            self.assertEqual(delivery, "/dev/ttyUSB0")
            self.assertEqual(scan, "/dev/ttyUSB1")


class ApiConnectTests(unittest.TestCase):
    def setUp(self):
        self.orig_d1 = (api_proxy.bridge.port, api_proxy.bridge.running, api_proxy.bridge_errors["drone1"])
        self.orig_d2 = (api_proxy.drone2_bridge.port, api_proxy.drone2_bridge.running, api_proxy.bridge_errors["drone2"])
        api_proxy.bridge.port = None
        api_proxy.bridge.running = False
        api_proxy.bridge_errors["drone1"] = None
        api_proxy.drone2_bridge.port = None
        api_proxy.drone2_bridge.running = False
        api_proxy.bridge_errors["drone2"] = None
        self.client = api_proxy.app.test_client()

    def tearDown(self):
        api_proxy.bridge.port, api_proxy.bridge.running, api_proxy.bridge_errors["drone1"] = self.orig_d1
        api_proxy.drone2_bridge.port, api_proxy.drone2_bridge.running, api_proxy.bridge_errors["drone2"] = self.orig_d2

    def test_status_reports_deferred_drones(self):
        resp = self.client.get("/api/status")
        self.assertEqual(resp.status_code, 200)
        data = resp.get_json()
        self.assertFalse(data["drone1"]["radio_configured"])
        self.assertFalse(data["drone2"]["radio_configured"])
        self.assertIsNone(data["drone1"]["radio_port"])
        self.assertIsNone(data["drone2"]["radio_port"])

    def test_connect_drone1_then_drone2_later(self):
        def fake_start(self_bridge):
            self_bridge.running = True

        with mock.patch.object(api_proxy.RadioBridge, "start", autospec=True, side_effect=fake_start):
            r1 = self.client.post("/api/connect", json={"drone1": {"port": "/dev/ttyUSB0"}})
            self.assertEqual(r1.status_code, 200)
            j1 = r1.get_json()
            self.assertEqual(j1["connected"], {"drone1": "/dev/ttyUSB0"})
            self.assertTrue(j1["drone1"]["radio_configured"])
            self.assertFalse(j1["drone2"]["radio_configured"])

            # Attempt conflicting port for drone2
            conflict = self.client.post("/api/connect", json={"drone2": {"port": "/dev/ttyUSB0"}})
            self.assertEqual(conflict.status_code, 400)

            # Now connect drone2 with auto-detection excluding /dev/ttyUSB0
            with mock.patch.object(api_proxy, "detect_radio_port", return_value="/dev/ttyUSB1") as m_det:
                r2 = self.client.post("/api/connect", json={"drone2": {"port": "auto"}})
                self.assertEqual(r2.status_code, 200)
                m_det.assert_called_once_with(exclude_ports=["/dev/ttyUSB0"], preferred_port=None)
                j2 = r2.get_json()
                self.assertEqual(j2["connected"], {"drone2": "/dev/ttyUSB1"})
                self.assertTrue(j2["drone2"]["radio_configured"])

    def test_connect_failure_reverts_unassigned_port(self):
        with mock.patch.object(api_proxy.RadioBridge, "start", side_effect=RuntimeError("No such device")):
            resp = self.client.post("/api/connect", json={"drone2": {"port": "/dev/ttyUSB9"}})
            self.assertEqual(resp.status_code, 502)
            self.assertIsNone(api_proxy.drone2_bridge.port)

    def test_ports_endpoint_marks_in_use_by(self):
        api_proxy.bridge.port = "/dev/ttyUSB0"
        with mock.patch.object(api_proxy, "list_candidate_ports", return_value=["/dev/ttyUSB0", "/dev/ttyUSB1"]), \
             mock.patch.object(api_proxy, "list_serial_ports", return_value=[]), \
             mock.patch.object(api_proxy, "inspect_port_info", return_value="cp210x"):
            resp = self.client.get("/api/ports")
            self.assertEqual(resp.status_code, 200)
            items = resp.get_json()
            self.assertEqual(items[0]["in_use_by"], "drone1")
            self.assertIsNone(items[1]["in_use_by"])

    def test_home_page_contains_connect_modal_and_drone2_arm_disarm(self):
        resp = self.client.get("/")
        self.assertEqual(resp.status_code, 200)
        html = resp.get_data(as_text=True)
        for element_id in (
            'id="open-connect-btn"',
            'id="connect-modal-backdrop"',
            'id="d1-connect-inline-btn"',
            'id="d2-connect-inline-btn"',
            'id="d2-arm-btn"',
            'id="d2-disarm-btn"',
        ):
            self.assertIn(element_id, html)


if __name__ == "__main__":
    unittest.main()

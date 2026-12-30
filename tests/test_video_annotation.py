import csv
import io
import json
import os
import sys
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
JETSON_DIR = os.path.join(ROOT, "jetson")
LAPTOP_DIR = os.path.join(ROOT, "laptop")
if LAPTOP_DIR not in sys.path:
    sys.path.insert(0, LAPTOP_DIR)
if JETSON_DIR not in sys.path:
    sys.path.append(JETSON_DIR)

# If test_jetson_wiring ran earlier in the same unittest discovery process,
# clear its stub cv2 and jetson-scoped module caches before importing laptop modules.
if "cv2" in sys.modules and not hasattr(sys.modules["cv2"], "VideoWriter"):
    del sys.modules["cv2"]
    sys.modules.pop("annotate_video", None)
for mod_name in ("config", "protocol", "port_detector", "radio_bridge"):
    mod = sys.modules.get(mod_name)
    if mod is not None and getattr(mod, "__file__", "").startswith(JETSON_DIR):
        del sys.modules[mod_name]

import cv2
import numpy as np

import annotate_video
import collect_video
import api_proxy
import config as laptop_config
from radio_bridge import RadioBridge
from route_optimizer import brute_force_tsp, generate_waypoints, load_coords_from_csv


def _make_sample_session(session_dir):
    os.makedirs(session_dir, exist_ok=True)
    writer, raw_path = annotate_video.open_video_writer(
        os.path.join(session_dir, "raw_video"), 320, 240, 10.0
    )
    assert writer is not None, "OpenCV VideoWriter failed in test environment"
    for i in range(5):
        frame = np.zeros((240, 320, 3), dtype=np.uint8)
        frame[:, :] = (20 + i * 5, 20, 20)
        writer.write(frame)
    writer.release()

    det_path = os.path.join(session_dir, "detections.jsonl")
    detections = [
        # Confirmed person 1 on frames 0, 1, 2
        {"video_frame": 0, "pid": 1, "tid": 10, "bbox": [40, 40, 100, 120], "n": 1},
        {"video_frame": 1, "pid": 1, "tid": 10, "bbox": [42, 40, 102, 120], "n": 2},
        {"video_frame": 2, "pid": 1, "tid": 10, "bbox": [44, 40, 104, 120], "n": 3},
        # Transient unconfirmed person 2 on frame 3 (NOT in CSV)
        {"video_frame": 3, "pid": 2, "tid": 11, "bbox": [180, 60, 240, 150], "n": 1},
    ]
    with open(det_path, "w", encoding="utf-8") as f:
        for d in detections:
            f.write(json.dumps(d) + "\n")

    csv_path = os.path.join(session_dir, "confirmed_survivors.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Person_ID", "Final_Lat", "Final_Lon", "Detection_Time"])
        w.writerow([1, 18.527819, 73.852706, "2026-12-30 19:00:00"])

    meta_path = os.path.join(session_dir, "session_meta.json")
    with open(meta_path, "w", encoding="utf-8") as f:
        json.dump({"session_id": "test_session", "frame_count": 5, "duration_s": 0.5}, f)

    return raw_path, det_path, csv_path, meta_path


class VideoAnnotationAndSyncTests(unittest.TestCase):
    def test_annotates_only_confirmed_csv_targets(self):
        with tempfile.TemporaryDirectory(prefix="vid_ann_") as tmp:
            raw_path, det_path, csv_path, meta_path = _make_sample_session(tmp)
            res = annotate_video.annotate_session_video(
                raw_video_path=raw_path,
                detections_path=det_path,
                csv_path=csv_path,
                meta_path=meta_path,
            )
            self.assertEqual(res["frames"], 5)
            self.assertEqual(res["confirmed_count"], 1)
            # Only pid=1's 3 frames are annotated; unconfirmed pid=2 is skipped
            self.assertEqual(res["annotated_boxes"], 3)
            self.assertTrue(os.path.isfile(res["output_path"]))

            cap = cv2.VideoCapture(res["output_path"])
            self.assertTrue(cap.isOpened())
            try:
                read_frames = 0
                while True:
                    ok, _ = cap.read()
                    if not ok:
                        break
                    read_frames += 1
                self.assertEqual(read_frames, 5)
            finally:
                cap.release()

    def test_radio_bridge_syncs_drone1_csv_for_drone2(self):
        with tempfile.TemporaryDirectory(prefix="d1_csv_") as tmp:
            csv_path = os.path.join(tmp, "drone1_survivors.csv")
            rb = RadioBridge("COM99", 57600, targets_csv_path=csv_path)
            rb.detected_targets = {
                "2": {"lat": 18.528184, "lon": 73.852769, "time": 2.0},
                "1": {"lat": 18.527819, "lon": 73.852706, "time": 1.0},
            }
            rb.sync_targets_csv()
            with open(csv_path, newline="", encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 2)
            self.assertIn("Detection_Time", rows[0])
            self.assertTrue(rows[0]["Detection_Time"])
            coords, skipped = load_coords_from_csv(csv_path)
            self.assertEqual(skipped, [])
            self.assertEqual(coords, [(18.527819, 73.852706), (18.528184, 73.852769)])
            home = (18.527500, 73.852500)
            _, best_path = brute_force_tsp(home, coords)
            wpl = generate_waypoints(home, best_path, altitude=15, hold_time=3)
            self.assertTrue(wpl.startswith("QGC WPL 110\n"))
            self.assertEqual(len(wpl.splitlines()), 1 + 2 + len(coords) + 1)

    def test_collect_local_session_and_flask_endpoints(self):
        with tempfile.TemporaryDirectory(prefix="collect_end_") as tmp:
            sess_dir = os.path.join(tmp, "session_20261209_180000")
            raw_path, det_path, csv_path, _ = _make_sample_session(sess_dir)
            out_dir = os.path.join(tmp, "outputs")
            dest_csv = os.path.join(tmp, "drone1_survivors.csv")

            res = collect_video.process_local_session(
                sess_dir, output_dir=out_dir, csv_dest=dest_csv
            )
            self.assertTrue(os.path.isfile(res["output_path"]))
            self.assertTrue(os.path.isfile(dest_csv))
            self.assertEqual(res["confirmed_count"], 1)

            orig_out_dir = laptop_config.VIDEO_OUTPUT_DIR
            orig_csv = laptop_config.DRONE1_CSV_PATH
            try:
                laptop_config.VIDEO_OUTPUT_DIR = os.path.join(tmp, "api_outputs")
                laptop_config.DRONE1_CSV_PATH = os.path.join(tmp, "api_drone1.csv")
                client = api_proxy.app.test_client()

                with open(raw_path, "rb") as vf, open(det_path, "rb") as df, open(csv_path, "rb") as cf:
                    resp = client.post(
                        "/api/vision/save-output",
                        data={
                            "mode": "annotate",
                            "video": (vf, "raw_video" + os.path.splitext(raw_path)[1]),
                            "detections": (df, "detections.jsonl"),
                            "csv": (cf, "confirmed_survivors.csv"),
                        },
                        content_type="multipart/form-data",
                    )
                self.assertEqual(resp.status_code, 200, resp.get_json())
                payload = resp.get_json()
                self.assertTrue(payload["ok"])
                saved_name = payload["result"]["filename"]

                list_resp = client.get("/api/vision/outputs")
                self.assertEqual(list_resp.status_code, 200)
                list_data = list_resp.get_json()
                self.assertTrue(list_data["csv_exists"])
                self.assertEqual(list_data["csv_count"], 1)
                self.assertEqual([o["filename"] for o in list_data["outputs"]], [saved_name])

                dl_resp = client.get(f"/api/vision/outputs/{saved_name}")
                self.assertEqual(dl_resp.status_code, 200)
                dl_resp.close()

                csv_resp = client.get("/api/vision/csv")
                self.assertEqual(csv_resp.status_code, 200)
                csv_text = csv_resp.get_data(as_text=True)
                csv_resp.close()
                self.assertIn("18.527819", csv_text)
                self.assertIn("Detection_Time", csv_text)
                self.assertIn("2026-12-30 19:00:00", csv_text)
            finally:
                laptop_config.VIDEO_OUTPUT_DIR = orig_out_dir
                laptop_config.DRONE1_CSV_PATH = orig_csv


if __name__ == "__main__":
    unittest.main()

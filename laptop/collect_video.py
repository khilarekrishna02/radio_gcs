#!/usr/bin/env python3
"""Collect or render Jetson annotated videos and keep Drone 1 survivor CSV synced on the laptop."""

import argparse
import csv
from datetime import datetime
import os
import shutil
import subprocess
import sys
import tempfile

LAPTOP_DIR = os.path.dirname(os.path.abspath(__file__))
JETSON_DIR = os.path.abspath(os.path.join(LAPTOP_DIR, "..", "jetson"))
if LAPTOP_DIR not in sys.path:
    sys.path.insert(0, LAPTOP_DIR)

import config

if JETSON_DIR not in sys.path:
    sys.path.append(JETSON_DIR)

from annotate_video import (
    annotate_session_video,
    find_session_files,
    load_confirmed_survivors,
    load_confirmed_survivor_rows,
)


def sync_drone1_csv_from_source(src_csv_path, dest_csv_path=None):
    """Validate and atomically copy confirmed survivor CSV to laptop Drone 1 CSV path."""
    dest = dest_csv_path or config.DRONE1_CSV_PATH
    if not src_csv_path or not os.path.isfile(src_csv_path):
        raise FileNotFoundError(f"Survivor CSV not found: {src_csv_path}")

    confirmed_rows = load_confirmed_survivor_rows(src_csv_path)
    deduped = {}
    for pid, lat, lon, det_time in confirmed_rows:
        prev = deduped.get(pid)
        keep_time = (prev[2] if prev and prev[2] else det_time)
        deduped[pid] = (lat, lon, keep_time)
    os.makedirs(os.path.dirname(os.path.abspath(dest)), exist_ok=True)
    tmp_path = f"{dest}.tmp"
    with open(tmp_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["Person_ID", "Final_Lat", "Final_Lon", "Detection_Time"])
        for pid, (lat, lon, det_time) in sorted(deduped.items(), key=lambda item: item[0]):
            writer.writerow([pid, round(float(lat), 7), round(float(lon), 7), det_time])
    os.replace(tmp_path, dest)
    return {"csv_path": dest, "confirmed_count": len(deduped)}


def save_annotated_output(src_video_path, output_dir=None, output_name=None):
    """Save an already-annotated video file into the laptop outputs directory."""
    if not src_video_path or not os.path.isfile(src_video_path):
        raise FileNotFoundError(f"Annotated video not found: {src_video_path}")
    dest_dir = output_dir or config.VIDEO_OUTPUT_DIR
    os.makedirs(dest_dir, exist_ok=True)
    name = os.path.basename(output_name or os.path.basename(src_video_path))
    dest_path = os.path.join(dest_dir, name)
    if os.path.abspath(src_video_path) != os.path.abspath(dest_path):
        shutil.copy2(src_video_path, dest_path)
    return dest_path


def process_local_session(session_dir, output_dir=None, csv_dest=None):
    """Annotate a copied Jetson session directory into laptop outputs and sync Drone 1 CSV."""
    found = find_session_files(session_dir)
    if not found["video"]:
        raise FileNotFoundError(f"No raw video found in {session_dir}")

    dest_csv = csv_dest or config.DRONE1_CSV_PATH
    if os.path.isfile(found["csv"]):
        sync_drone1_csv_from_source(found["csv"], dest_csv)
        csv_to_use = found["csv"]
    elif os.path.isfile(dest_csv):
        csv_to_use = dest_csv
    else:
        csv_to_use = None

    dest_dir = output_dir or config.VIDEO_OUTPUT_DIR
    os.makedirs(dest_dir, exist_ok=True)
    session_name = os.path.basename(os.path.abspath(session_dir)) or datetime.now().strftime("%Y%m%d_%H%M%S")
    _, raw_ext = os.path.splitext(found["video"])
    out_base = os.path.join(dest_dir, f"annotated_{session_name}{raw_ext or '.mp4'}")

    res = annotate_session_video(
        raw_video_path=found["video"],
        detections_path=found["detections"],
        csv_path=csv_to_use,
        output_path=out_base,
        meta_path=found["meta"],
    )
    return {
        **res,
        "csv_path": dest_csv if csv_to_use else None,
        "filename": os.path.basename(res["output_path"]),
    }


def collect_from_jetson_scp(host, remote_dir="./nidar_out", output_dir=None, csv_dest=None):
    """Pull the latest annotated video and synced CSV from Jetson over scp."""
    host = str(host or "").strip()
    if not host:
        raise ValueError("Jetson host (e.g. jetson-arsc@192.168.1.50) is required.")
    remote_base = str(remote_dir or "./nidar_out").rstrip("/")
    dest_dir = output_dir or config.VIDEO_OUTPUT_DIR
    dest_csv = csv_dest or config.DRONE1_CSV_PATH
    os.makedirs(dest_dir, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="jetson_collect_") as tmpdir:
        remote_csv = f"{host}:{remote_base}/latest_drone1_survivors.csv"
        local_csv = os.path.join(tmpdir, "latest_drone1_survivors.csv")
        csv_proc = subprocess.run(["scp", "-q", remote_csv, local_csv], capture_output=True, text=True, timeout=30)
        if csv_proc.returncode != 0:
            raise RuntimeError(csv_proc.stderr.strip() or "Failed to copy latest_drone1_survivors.csv via scp")

        local_video = None
        ext_used = None
        last_err = ""
        for ext in (".mp4", ".avi"):
            remote_vid = f"{host}:{remote_base}/latest_annotated{ext}"
            candidate = os.path.join(tmpdir, f"latest_annotated{ext}")
            vid_proc = subprocess.run(["scp", "-q", remote_vid, candidate], capture_output=True, text=True, timeout=120)
            if vid_proc.returncode == 0 and os.path.isfile(candidate):
                local_video = candidate
                ext_used = ext
                break
            last_err = vid_proc.stderr.strip()

        if local_video is None:
            raise RuntimeError(last_err or "Failed to copy latest_annotated video via scp")

        csv_info = sync_drone1_csv_from_source(local_csv, dest_csv)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        saved_path = save_annotated_output(local_video, dest_dir, f"annotated_jetson_{stamp}{ext_used}")
        return {
            "output_path": saved_path,
            "filename": os.path.basename(saved_path),
            **csv_info,
        }


def list_output_videos(output_dir=None):
    """Return metadata for annotated videos saved on the laptop."""
    dest_dir = output_dir or config.VIDEO_OUTPUT_DIR
    if not os.path.isdir(dest_dir):
        return []
    entries = []
    for name in os.listdir(dest_dir):
        if not name.lower().endswith((".mp4", ".avi", ".mov", ".mkv")):
            continue
        full = os.path.join(dest_dir, name)
        if not os.path.isfile(full):
            continue
        st = os.stat(full)
        entries.append({
            "filename": name,
            "size_bytes": st.st_size,
            "mtime": st.st_mtime,
            "url": f"/api/vision/outputs/{name}",
        })
    entries.sort(key=lambda item: item["mtime"], reverse=True)
    return entries


def main():
    parser = argparse.ArgumentParser(
        description="Collect annotated RealSense videos from Jetson or process a copied session into laptop/data/outputs."
    )
    parser.add_argument("--host", help="Jetson SSH target (e.g. jetson-arsc@192.168.1.50) to pull latest video + CSV via scp")
    parser.add_argument("--remote-dir", default="./nidar_out", help="Jetson VISION_OUTPUT_DIR (default: ./nidar_out)")
    parser.add_argument("--session-dir", help="Local copied Jetson session folder to annotate and save")
    parser.add_argument("--output-dir", default=config.VIDEO_OUTPUT_DIR, help="Laptop output folder")
    args = parser.parse_args()

    if args.host:
        res = collect_from_jetson_scp(args.host, remote_dir=args.remote_dir, output_dir=args.output_dir)
    elif args.session_dir:
        res = process_local_session(args.session_dir, output_dir=args.output_dir)
    else:
        parser.error("Provide either --host or --session-dir")
        return
    print(res)


if __name__ == "__main__":
    main()

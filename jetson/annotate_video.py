#!/usr/bin/env python3
"""Annotate a recorded RealSense video using only confirmed survivors from the synced CSV."""

from contextlib import contextmanager
import argparse
import csv
import json
import os
import cv2


CODEC_CANDIDATES = (
    ("mp4v", ".mp4"),
    ("avc1", ".mp4"),
    ("XVID", ".avi"),
    ("MJPG", ".avi"),
)


@contextmanager
def _quiet_opencv_logs():
    """Silence OpenCV backend-probing warnings (e.g. CV_IMAGES fallback) while testing codecs."""
    logging_mod = getattr(getattr(cv2, "utils", None), "logging", None)
    if logging_mod is None or not hasattr(logging_mod, "getLogLevel") or not hasattr(logging_mod, "setLogLevel"):
        yield
        return
    silent = getattr(logging_mod, "LOG_LEVEL_SILENT", 0)
    prev = logging_mod.getLogLevel()
    logging_mod.setLogLevel(silent)
    try:
        yield
    finally:
        logging_mod.setLogLevel(prev)


def _try_open_writer(out_path, fourcc_name, fps, width, height):
    """Attempt to open a cv2.VideoWriter without letting failed probes leave empty files or log spam."""
    fourcc = cv2.VideoWriter_fourcc(*fourcc_name)
    backends = [b for b in (getattr(cv2, "CAP_FFMPEG", None), getattr(cv2, "CAP_GSTREAMER", None)) if b is not None]
    with _quiet_opencv_logs():
        for backend in backends:
            writer = cv2.VideoWriter(out_path, backend, fourcc, fps, (int(width), int(height)))
            if writer is not None and writer.isOpened():
                return writer
            if writer is not None:
                writer.release()
        writer = cv2.VideoWriter(out_path, fourcc, fps, (int(width), int(height)))
        if writer is not None and writer.isOpened():
            return writer
        if writer is not None:
            writer.release()
    try:
        if os.path.isfile(out_path) and os.path.getsize(out_path) == 0:
            os.remove(out_path)
    except OSError:
        pass
    return None


def open_video_writer(base_path_no_ext, width, height, fps):
    """Try common OpenCV codecs and return (writer, output_path) or (None, None)."""
    if not hasattr(cv2, "VideoWriter") or not hasattr(cv2, "VideoWriter_fourcc"):
        return None, None
    safe_fps = float(fps) if fps and fps > 0 else 15.0
    for fourcc_name, ext in CODEC_CANDIDATES:
        out_path = f"{base_path_no_ext}{ext}"
        writer = _try_open_writer(out_path, fourcc_name, safe_fps, width, height)
        if writer is not None:
            return writer, out_path
    return None, None


def load_confirmed_survivor_rows(csv_path):
    """Load confirmed survivor rows as (pid, lat, lon, detection_time) tuples."""
    rows = []
    if not csv_path or not os.path.isfile(csv_path):
        return rows
    with open(csv_path, newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            return rows
        id_col = None
        for candidate in ("Person_ID", "PID", "Track_ID"):
            if candidate in reader.fieldnames:
                id_col = candidate
                break
        time_col = None
        for candidate in ("Detection_Time", "Timestamp", "Time"):
            if candidate in reader.fieldnames:
                time_col = candidate
                break
        for idx, row in enumerate(reader, start=1):
            try:
                lat = float(row["Final_Lat"])
                lon = float(row["Final_Lon"])
                pid = int(float(row[id_col])) if id_col and row.get(id_col, "").strip() else idx
            except (KeyError, TypeError, ValueError):
                continue
            det_time = (row.get(time_col) or "").strip() if time_col else ""
            rows.append((pid, lat, lon, det_time))
    return rows


def load_confirmed_survivors(csv_path):
    """Load confirmed survivor IDs and final coordinates from CSV."""
    return {pid: (lat, lon) for pid, lat, lon, _ in load_confirmed_survivor_rows(csv_path)}


def load_detections_by_frame(detections_path):
    """Load per-frame detection boxes keyed by recorded video frame index."""
    by_frame = {}
    if not detections_path or not os.path.isfile(detections_path):
        return by_frame
    with open(detections_path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                rec = json.loads(line)
                frame_idx = int(rec["video_frame"])
            except (ValueError, KeyError, TypeError):
                continue
            by_frame.setdefault(frame_idx, []).append(rec)
    return by_frame


def _resolve_fps(cap, meta_path):
    """Compute real-time playback FPS from session metadata when available."""
    if meta_path and os.path.isfile(meta_path):
        try:
            with open(meta_path, "r", encoding="utf-8") as f:
                meta = json.load(f)
            frames = int(meta.get("frame_count", 0))
            duration = float(meta.get("duration_s", 0.0))
            if frames >= 2 and duration > 0.05:
                return max(1.0, min(30.0, frames / duration))
        except (OSError, ValueError, TypeError):
            pass
    fps = cap.get(cv2.CAP_PROP_FPS)
    return fps if fps and 1.0 <= fps <= 60.0 else 15.0


def annotate_session_video(
    raw_video_path,
    detections_path,
    csv_path,
    output_path=None,
    meta_path=None,
):
    """Render an annotated video synced exclusively to confirmed survivors in csv_path."""
    if not raw_video_path or not os.path.isfile(raw_video_path):
        raise FileNotFoundError(f"Raw video not found: {raw_video_path}")

    confirmed = load_confirmed_survivors(csv_path)
    detections_by_frame = load_detections_by_frame(detections_path)

    cap = cv2.VideoCapture(raw_video_path)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open raw video: {raw_video_path}")

    try:
        width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or 1280
        height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or 720
        fps = _resolve_fps(cap, meta_path)
        total_hint = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)

        if output_path:
            base_no_ext, ext = os.path.splitext(output_path)
            os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
            if ext:
                fourcc_name = "mp4v" if ext.lower() == ".mp4" else "XVID"
                writer = _try_open_writer(output_path, fourcc_name, fps, width, height)
                if writer is None:
                    writer, output_path = open_video_writer(base_no_ext, width, height, fps)
            else:
                writer, output_path = open_video_writer(base_no_ext, width, height, fps)
        else:
            session_dir = os.path.dirname(os.path.abspath(raw_video_path))
            session_name = os.path.basename(session_dir) or "session"
            base_no_ext = os.path.join(session_dir, f"annotated_{session_name}")
            writer, output_path = open_video_writer(base_no_ext, width, height, fps)

        if writer is None or not writer.isOpened():
            raise RuntimeError("Could not initialize OpenCV VideoWriter for annotated output")

        session_label = os.path.basename(os.path.dirname(os.path.abspath(raw_video_path)))
        frame_idx = 0
        annotated_boxes = 0

        try:
            while True:
                ok, frame = cap.read()
                if not ok:
                    break

                frame_dets = detections_by_frame.get(frame_idx, [])
                synced_dets = [d for d in frame_dets if int(d.get("pid", -1)) in confirmed]

                for det in synced_dets:
                    pid = int(det["pid"])
                    lat, lon = confirmed[pid]
                    bbox = det.get("bbox") or []
                    if len(bbox) != 4:
                        continue
                    x1, y1, x2, y2 = [int(v) for v in bbox]
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 220, 90), 2)
                    label = f"PID:{pid} ({lat:.6f}, {lon:.6f})"
                    text_y = max(24, y1 - 8)
                    cv2.putText(
                        frame,
                        label,
                        (max(4, x1), text_y),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (0, 0, 0),
                        3,
                    )
                    cv2.putText(
                        frame,
                        label,
                        (max(4, x1), text_y),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (0, 255, 110),
                        1,
                    )
                    annotated_boxes += 1

                hud = (
                    f"{session_label} | Frame {frame_idx + 1}"
                    + (f"/{total_hint}" if total_hint > 0 else "")
                    + f" | CSV Targets: {len(confirmed)}"
                )
                cv2.rectangle(frame, (8, 8), (min(width - 8, 660), 38), (15, 20, 30), -1)
                cv2.putText(
                    frame,
                    hud,
                    (16, 29),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (230, 240, 255),
                    1,
                )

                writer.write(frame)
                frame_idx += 1
        finally:
            writer.release()

        return {
            "output_path": output_path,
            "frames": frame_idx,
            "annotated_boxes": annotated_boxes,
            "confirmed_count": len(confirmed),
            "fps": round(fps, 2),
        }
    finally:
        cap.release()


def find_session_files(session_dir):
    """Locate raw video, detections, CSV, and metadata inside a session directory."""
    raw_video = None
    for name in ("raw_video.mp4", "raw_video.avi"):
        candidate = os.path.join(session_dir, name)
        if os.path.isfile(candidate):
            raw_video = candidate
            break
    if raw_video is None:
        for entry in sorted(os.listdir(session_dir)):
            if entry.startswith("raw_") and entry.lower().endswith((".mp4", ".avi")):
                raw_video = os.path.join(session_dir, entry)
                break
    return {
        "video": raw_video,
        "detections": os.path.join(session_dir, "detections.jsonl"),
        "csv": os.path.join(session_dir, "confirmed_survivors.csv"),
        "meta": os.path.join(session_dir, "session_meta.json"),
    }


def main():
    parser = argparse.ArgumentParser(
        description="Annotate a recorded RealSense video in sync with confirmed survivor CSV."
    )
    parser.add_argument("--session-dir", help="Recorded session directory containing raw_video + detections.jsonl + confirmed_survivors.csv")
    parser.add_argument("--video", help="Path to raw recorded video")
    parser.add_argument("--detections", help="Path to detections.jsonl")
    parser.add_argument("--csv", help="Path to confirmed_survivors.csv / drone1_survivors.csv")
    parser.add_argument("--meta", help="Optional path to session_meta.json")
    parser.add_argument("--output", help="Optional output annotated video path")
    args = parser.parse_args()

    if args.session_dir:
        found = find_session_files(args.session_dir)
        video = args.video or found["video"]
        detections = args.detections or found["detections"]
        csv_path = args.csv or found["csv"]
        meta = args.meta or found["meta"]
    else:
        video = args.video
        detections = args.detections
        csv_path = args.csv
        meta = args.meta

    result = annotate_session_video(
        raw_video_path=video,
        detections_path=detections,
        csv_path=csv_path,
        output_path=args.output,
        meta_path=meta,
    )
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()

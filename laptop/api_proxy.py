import atexit
from collections import deque
from datetime import datetime
import json
import logging
import math
import os
import queue
import sys
import tempfile
import threading
import time
from functools import wraps
from flask import Flask, jsonify, render_template, request, send_file

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

# Always anchored next to api_proxy.py -> laptop/log/flight_<timestamp>.log
LOG_DIR = os.path.join(BASE_DIR, "log")

COL_WIDTH = 55
MAX_QUEUE_SIZE = 5000  # Caps RAM; drops excess logs instead of stalling the drone
BATCH_SIZE = 200       # Max entries formatted & processed per chunk
MAX_ENTRIES = 500      # Keep the last 500 entries per GCS session flight log

import config
try:
    from port_detector import (
        connect_missing_drones_interactive,
        detect_radio_port,
        inspect_port_info,
        list_candidate_ports,
        list_usb_radio_candidates,
        probe_jetson_radio_port,
        setup_radio_ports_interactive,
    )
except ImportError:
    connect_missing_drones_interactive = None
    detect_radio_port = None
    inspect_port_info = None
    list_candidate_ports = None
    list_usb_radio_candidates = None
    probe_jetson_radio_port = None
    setup_radio_ports_interactive = None
from mission_planner import parse_kml_polygon, generate_reference_serpentine
from radio_bridge import RadioBridge, list_serial_ports
from collect_video import (
    annotate_session_video,
    collect_from_jetson_scp,
    list_output_videos,
    load_confirmed_survivors,
    save_annotated_output,
    sync_drone1_csv_from_source,
)
from route_optimizer import (
    load_coords_from_csv,
    brute_force_tsp,
    generate_waypoints
)

app = Flask(
    __name__,
    template_folder=os.path.join(BASE_DIR, "templates"),
    static_folder=os.path.join(BASE_DIR, "static"),
)

# Resolve ports for bridges. When auto-detection is enabled and no explicit env
# override was provided, start unassigned (None) so deferred drones wait cleanly
# until connected via startup prompt, terminal 'connect', or the web UI.
_auto_detect = getattr(config, "AUTO_DETECT_PORTS", True)
_env_r1 = os.getenv("GCS_RADIO_PORT")
_env_r2 = os.getenv("GCS_RADIO2_PORT")
r1_port = _env_r1 if _env_r1 else (None if _auto_detect else config.RADIO_PORT)
r2_port = _env_r2 if _env_r2 else (None if _auto_detect else config.RADIO2_PORT)

bridge = RadioBridge(
    r1_port,
    config.RADIO_BAUD,
    exclude_ports_fn=lambda: [drone2_bridge.port] if drone2_bridge.port else [],
    targets_csv_path=config.DRONE1_CSV_PATH,
    traffic_logger=lambda src, data: log_traffic(src, data),
    drone_id="drone1",
)                                  # bridge for drone 1 (Scan)

drone2_bridge = RadioBridge(
    r2_port,
    config.RADIO2_BAUD,
    exclude_ports_fn=lambda: [bridge.port] if bridge.port else [],
    traffic_logger=lambda src, data: log_traffic(src, data),
    drone_id="drone2",
)                                  # bridge for drone 2 (Delivery)

radio_lock = threading.RLock()
interactive_connect_lock = threading.Lock()

bridge_errors = {
    "drone1": None,
    "drone2": None
}


#drone1
mission_path = None
mission_meta = None
mission_lock = threading.Lock()

#drone 2
drone2_mission_path = None
drone2_mission_meta = None
drone2_mission_lock = threading.Lock()

def get_drone2_home(data):
    """Get Drone 2 home coordinates from GPS, or manual fallback."""

    telemetry = drone2_bridge.telemetry or {}

    lat = telemetry.get("lat")
    lon = telemetry.get("lon")

    # Prefer valid GPS telemetry
    if lat is not None and lon is not None:
        lat = float(lat)
        lon = float(lon)

        if (
            math.isfinite(lat)
            and math.isfinite(lon)
            and -90 <= lat <= 90
            and -180 <= lon <= 180
        ):
            return (lat, lon), "gps"

    # GPS unavailable: require manual coordinates
    home_lat = data.get("home_lat")
    home_lon = data.get("home_lon")

    if home_lat is None or home_lon is None:
        raise ValueError(
            "Drone 2 GPS unavailable. Please enter home coordinates manually."
        )

    try:
        lat = float(home_lat)
        lon = float(home_lon)
    except (TypeError, ValueError):
        raise ValueError("Manual home coordinates must be valid numbers.")

    if (
        not math.isfinite(lat)
        or not math.isfinite(lon)
        or not -90 <= lat <= 90
        or not -180 <= lon <= 180
    ):
        raise ValueError("Manual home coordinates are outside valid GPS ranges.")

    return (lat, lon), "manual"

# Progress of the one-click "Execute mission" sequence (polled by the page).
# Key is "failure", not "error": the page's api() helper treats any "error" key as a failed request.
execute_state = {"running": False, "step": "idle", "failure": None, "done": False}
execute_lock = threading.Lock()


# Independent locks prevent flight controls from overlapping a mission-start,
# upload or transfer on the same drone. The other drone remains independent.
flight_command_locks = {"drone1": threading.Lock(), "drone2": threading.Lock()}


def flight_command_guard(drone_name):
    def decorate(fn):
        @wraps(fn)
        def guarded(*args, **kwargs):
            lock = flight_command_locks[drone_name]
            if not lock.acquire(blocking=False):
                return jsonify({"error": f"{drone_name}: another command is in progress"}), 409
            try:
                if drone_name == "drone1" and execute_state["running"]:
                    return jsonify({"error": "Drone 1 mission start sequence is in progress"}), 409
                return fn(*args, **kwargs)
            finally:
                lock.release()
        return guarded
    return decorate


def flight_control_fresh(radio):
    t = radio.telemetry or {}
    stamp = t.get("last_update")
    age = t.get("pixhawk_heartbeat_age")
    if not radio.port_open or not isinstance(stamp, (int, float)) or not isinstance(age, (int, float)):
        return False
    elapsed = time.time() - stamp
    return 0 <= elapsed < 5 and 0 <= age and age + elapsed < 5


def _resolve_port_id(port):
    if not port:
        return None
    if "://" in str(port):
        return str(port)
    return os.path.realpath(str(port))


def _drone_bridge_and_other(drone_name):
    if drone_name == "drone1":
        return bridge, drone2_bridge, "drone2"
    if drone_name == "drone2":
        return drone2_bridge, bridge, "drone1"
    raise ValueError(f"Unknown drone '{drone_name}'")


def ensure_radio(radio, drone_name):
    with radio_lock:
        if not radio.running:
            if not radio.port:
                raise RuntimeError(
                    f"{drone_name} radio is not connected yet. Connect it first."
                )
            try:
                radio.start()
                bridge_errors[drone_name] = None
            except Exception as exc:
                bridge_errors[drone_name] = str(exc)
                raise RuntimeError(
                    f"Cannot open {drone_name} radio "
                    f"on {radio.port}: {exc}"
                )


def assign_and_connect_drone(drone_name, requested_port):
    """Assign a port (or 'auto') to drone1/drone2 and open its ground radio."""
    target_bridge, other_bridge, other_name = _drone_bridge_and_other(drone_name)

    with radio_lock:
        port = str(requested_port).strip() if requested_port is not None else ""
        if not port:
            raise ValueError(f"No port specified for {drone_name}.")

        excluded = [other_bridge.port] if other_bridge.port else []
        if port.lower() == "auto":
            if not detect_radio_port:
                raise RuntimeError("Port auto-detection is unavailable.")
            detected = detect_radio_port(exclude_ports=excluded, preferred_port=None)
            # detect_radio_port returns None when no candidates exist and preferred_port=None
            if not detected:
                raise LookupError(
                    f"No available radio port detected for {drone_name}. Plug in the radio and try again."
                )
            port = detected

        if other_bridge.port and _resolve_port_id(port) == _resolve_port_id(other_bridge.port):
            raise ValueError(
                f"Port '{port}' is already assigned to {other_name}."
            )

        prev_port = target_bridge.port
        was_running = target_bridge.running
        if was_running and _resolve_port_id(prev_port) == _resolve_port_id(port):
            return target_bridge.port

        if was_running:
            target_bridge.stop()

        target_bridge.port = port
        if drone_name == "drone1":
            global _drone1_auto_assigned
            _drone1_auto_assigned = False
        bridge_errors[drone_name] = None
        try:
            ensure_radio(target_bridge, drone_name)
        except Exception:
            if not was_running:
                target_bridge.port = prev_port
            raise
        return port


_drone1_auto_assigned = False


def try_auto_connect_drone1():
    """Automatically find and connect Drone 1 (Jetson) radio without blocking on prompts."""
    global _drone1_auto_assigned
    if not getattr(config, "AUTO_DETECT_PORTS", True) or os.getenv("GCS_RADIO_PORT"):
        return False
    if not list_usb_radio_candidates:
        return False

    with radio_lock:
        excluded = [drone2_bridge.port] if drone2_bridge.port else []
        candidates = list_usb_radio_candidates(exclude_ports=excluded)
        if not candidates:
            return False

        if bridge.port is None:
            if len(candidates) == 1:
                chosen = candidates[0]
            elif probe_jetson_radio_port:
                chosen = probe_jetson_radio_port(candidates, baud=bridge.baud, timeout=1.4)
            else:
                chosen = candidates[0]
            if not chosen:
                return False

            prev_port = bridge.port
            bridge.port = chosen
            bridge_errors["drone1"] = None
            try:
                ensure_radio(bridge, "drone1")
                _drone1_auto_assigned = True
                print(f"[OK] Auto-connected Scan Drone (Jetson) on {chosen}.")
                return True
            except Exception as exc:
                bridge.port = prev_port
                bridge_errors["drone1"] = str(exc)
                return False

        if (
            _drone1_auto_assigned
            and bridge.running
            and bridge.last_rx is None
            and probe_jetson_radio_port
            and len(candidates) > 1
        ):
            others = [c for c in candidates if _resolve_port_id(c) != _resolve_port_id(bridge.port)]
            if not others:
                return False
            found = probe_jetson_radio_port(others, baud=bridge.baud, timeout=1.2)
            if not found:
                return False
            bridge.stop()
            bridge.port = found
            bridge_errors["drone1"] = None
            try:
                ensure_radio(bridge, "drone1")
                print(f"[OK] Switched Scan Drone (Jetson) auto-connect to {found}.")
                return True
            except Exception as exc:
                bridge_errors["drone1"] = str(exc)
                return False

    return False


@app.route('/api/targets', methods=['GET'])
def get_detected_targets():
    """Exposes the live drone target coordinates captured by the radio bridge."""
    return jsonify(getattr(bridge, 'detected_targets', {}))

@app.get("/")
def home():
    return render_template("index.html")


def _drone_status_payload(radio, drone_name, extra=None):
    last_rx = radio.last_rx
    data = {
        "radio_configured": bool(radio.port),
        "control_busy": flight_command_locks[drone_name].locked() or (drone_name == "drone1" and execute_state["running"]),
        "radio_running": radio.running,
        "radio_port": radio.port,
        "radio_error": bridge_errors[drone_name],
        "telemetry": radio.telemetry,
        "events": radio.events[-15:],
        "port_open": radio.port_open,
        "link_age": (time.time() - last_rx) if last_rx else None,
    }
    if extra:
        data.update(extra)
    return data


@app.get("/api/status")
def status():
    drone1_data = _drone_status_payload(
        bridge,
        "drone1",
        {"mission": mission_meta, "execute": execute_state},
    )
    drone2_data = _drone_status_payload(
        drone2_bridge,
        "drone2",
        {"mission": drone2_mission_meta},
    )
    # Return both top-level keys (for Drone 1 UI backward compatibility) and drone1/drone2 objects
    return jsonify({
        **drone1_data,
        "drone1": drone1_data,
        "drone2": drone2_data
    })


@app.get("/api/ports")
def ports():
    comport_map = {}
    for entry in list_serial_ports():
        dev = entry.get("device")
        if dev:
            comport_map[_resolve_port_id(dev)] = entry

    candidates = list_candidate_ports() if list_candidate_ports else [e["device"] for e in list_serial_ports()]
    d1_id = _resolve_port_id(bridge.port) if bridge.port else None
    d2_id = _resolve_port_id(drone2_bridge.port) if drone2_bridge.port else None

    result = []
    seen = set()
    for p in candidates:
        pid = _resolve_port_id(p)
        if not pid or pid in seen:
            continue
        seen.add(pid)
        meta = comport_map.get(pid, {})
        desc = meta.get("description") or (inspect_port_info(p).strip() if inspect_port_info else "")
        in_use_by = "drone1" if pid == d1_id else ("drone2" if pid == d2_id else None)
        result.append({
            "device": p,
            "description": desc,
            "in_use_by": in_use_by,
        })
    return jsonify(result)


@app.post("/api/connect")
def connect_drones():
    """Connect one or both deferred drone radios on demand."""
    data = request.get_json(silent=True) or {}
    if not isinstance(data, dict):
        return jsonify({"error": "Invalid JSON body."}), 400

    targets = {}
    for name in ("drone1", "drone2"):
        val = data.get(name)
        if isinstance(val, dict):
            port = val.get("port")
        else:
            port = val
        if port is not None and str(port).strip():
            targets[name] = str(port).strip()

    if not targets:
        return jsonify({"error": "Select at least one drone port to connect."}), 400

    connected = {}
    try:
        with radio_lock:
            if (
                "drone1" in targets
                and "drone2" in targets
                and targets["drone1"].lower() != "auto"
                and targets["drone2"].lower() != "auto"
                and _resolve_port_id(targets["drone1"]) == _resolve_port_id(targets["drone2"])
            ):
                return jsonify({"error": "Drone 1 and Drone 2 cannot use the same serial port."}), 400

            for name in ("drone1", "drone2"):
                if name in targets:
                    connected[name] = assign_and_connect_drone(name, targets[name])
    except LookupError as exc:
        return jsonify({"error": str(exc)}), 404
    except ValueError as exc:
        return jsonify({"error": str(exc)}), 400
    except Exception as exc:
        return jsonify({"error": str(exc)}), 502

    parts = [f"{k} ({v})" for k, v in connected.items()]
    return jsonify({
        "ok": True,
        "message": "Connected " + ", ".join(parts) + ".",
        "connected": connected,
        "drone1": _drone_status_payload(bridge, "drone1"),
        "drone2": _drone_status_payload(drone2_bridge, "drone2"),
    })


@app.post("/api/generate")
def generate():
    global mission_path, mission_meta
    if "kml" not in request.files:
        return jsonify({"error": "Choose a KML file first."}), 400
    kml = request.files["kml"]
    if not kml.filename or not kml.filename.lower().endswith(".kml"):
        return jsonify({"error": "Upload a .kml file."}), 400
    try:
        fd, kml_path = tempfile.mkstemp(suffix=".kml")
        os.close(fd)
        kml.save(kml_path)
        coords = parse_kml_polygon(kml_path)
        telemetry = bridge.telemetry or {}
        home_lat, home_lon = telemetry.get("lat"), telemetry.get("lon")
        text, metadata = generate_reference_serpentine(
            coords,
            altitude=float(request.form.get("altitude", 15)),
            spacing=float(request.form.get("spacing", 2)),
            speed_mps=float(request.form.get("speed", 3)),
            acceptance_radius=float(request.form.get("acceptance_radius", 3)),
            fence_margin=float(request.form.get("fence_margin", 1)),
            home_lat=home_lat if home_lat is not None else None,
            home_lon=home_lon if home_lon is not None else None,
        )
        os.makedirs(config.MISSION_DIR, exist_ok=True)
        with mission_lock:
            mission_path = os.path.join(config.MISSION_DIR, "lawnmower.waypoints")
            with open(mission_path, "w", encoding="utf-8", newline="\n") as out:
                out.write(text)
            mission_meta = {**metadata, "filename": "lawnmower.waypoints", "sent_to_pi": False, "uploaded": False}
        return jsonify({"ok": True, "message": "Waypoint file generated.", "metadata": mission_meta,
                        "download_url": "/api/download-waypoints"})
    except Exception as exc:
        return jsonify({"error": str(exc)}), 400
    finally:
        try:
            os.remove(kml_path)
        except (UnboundLocalError, OSError):
            pass



def _make_session_log_path(log_dir: str) -> str:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    candidate = os.path.join(log_dir, f"flight_{stamp}.log")
    suffix = 1
    while os.path.exists(candidate):
        candidate = os.path.join(log_dir, f"flight_{stamp}_{suffix}.log")
        suffix += 1
    return candidate


class FastSideBySideLogger:
    """Async side-by-side TELEM/GCS logger keeping the last N entries per session file."""

    def __init__(
        self,
        filepath: str = None,
        max_entries: int = MAX_ENTRIES,
        log_dir: str = LOG_DIR,
        flush_interval: float = 1.0,
    ):
        self._explicit_filepath = filepath
        self._filepath = filepath
        self._log_dir = log_dir
        self._max_entries = max(1, int(max_entries))
        self._flush_interval = flush_interval

        self._q = queue.Queue(maxsize=MAX_QUEUE_SIZE)
        self._stop = threading.Event()
        self._start_lock = threading.Lock()
        self._started = False
        self._thread = None
        self.dropped = 0

    @property
    def filepath(self):
        return self._filepath

    def _ensure_started(self) -> None:
        """Lazy startup so imports or Flask's reloader don't create stray files or threads."""
        if self._started:
            return
        with self._start_lock:
            if not self._started:
                if self._explicit_filepath is None:
                    self._filepath = _make_session_log_path(self._log_dir)
                os.makedirs(os.path.dirname(self._filepath) or ".", exist_ok=True)
                self._thread = threading.Thread(
                    target=self._writer_loop, name="traffic-logger", daemon=True
                )
                self._thread.start()
                atexit.register(self.close)
                self._started = True

    def log(self, source: str, data) -> None:
        """Ultra-lightweight, non-blocking call for TELEM and GCS threads."""
        if self._stop.is_set():
            return
        self._ensure_started()
        payload = data.copy() if isinstance(data, dict) else data
        try:
            self._q.put_nowait((time.time(), source, payload))
        except queue.Full:
            self.dropped += 1

    def _header(self) -> str:
        return (
            f"{'TIMESTAMP':<23} | {'TELEM':<{COL_WIDTH}} | GCS\n"
            f"{'-' * 23}-+-{'-' * COL_WIDTH}-+-{'-' * COL_WIDTH}\n"
        )

    def _format_entry(self, ts: float, source: str, data) -> str:
        try:
            stamp = datetime.fromtimestamp(ts).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            if isinstance(data, (dict, list)):
                text = json.dumps(data, separators=(",", ":"), default=str)
            else:
                text = str(data).replace("\r", " ").replace("\n", " ")

            src = str(source).upper()
            if src == "TELEM":
                return f"{stamp} | {text:<{COL_WIDTH}} |\n"
            if src == "GCS":
                return f"{stamp} | {'':<{COL_WIDTH}} | {text}\n"
            return f"{stamp} | [{src}] {text}\n"
        except Exception as exc:
            return f"{time.strftime('%Y-%m-%d %H:%M:%S')} | [LOGGER_ERR] {exc}\n"

    def _open_append(self):
        os.makedirs(os.path.dirname(self._filepath) or ".", exist_ok=True)
        is_new = (
            not os.path.exists(self._filepath)
            or os.path.getsize(self._filepath) == 0
        )
        f = open(self._filepath, "a", encoding="utf-8", buffering=65536)
        if is_new:
            f.write(self._header())
            f.flush()
        return f

    def _write_snapshot(self, entries) -> None:
        os.makedirs(os.path.dirname(self._filepath) or ".", exist_ok=True)
        tmp_path = f"{self._filepath}.tmp"
        with open(tmp_path, "w", encoding="utf-8") as tmp:
            tmp.write(self._header())
            tmp.writelines(entries)
            tmp.flush()
        os.replace(tmp_path, self._filepath)

    def _writer_loop(self) -> None:
        f = None
        entries = deque(maxlen=self._max_entries)
        total_seen = 0
        rolling_mode = False
        pending_rewrite = False
        wrote_any = False
        last_flush = 0.0

        try:
            f = self._open_append()

            while not self._stop.is_set() or not self._q.empty():
                batch = []
                try:
                    batch.append(self._q.get(timeout=0.25))
                except queue.Empty:
                    if pending_rewrite and time.monotonic() - last_flush >= self._flush_interval:
                        try:
                            if f is not None:
                                f.flush()
                                f.close()
                                f = None
                            self._write_snapshot(entries)
                            pending_rewrite = False
                            last_flush = time.monotonic()
                        except Exception:
                            time.sleep(0.5)
                    continue

                while len(batch) < BATCH_SIZE:
                    try:
                        batch.append(self._q.get_nowait())
                    except queue.Empty:
                        break

                try:
                    formatted = [
                        self._format_entry(ts, src, data) for ts, src, data in batch
                    ]
                    entries.extend(formatted)
                    total_seen += len(formatted)

                    if total_seen > self._max_entries:
                        rolling_mode = True
                        pending_rewrite = True
                    else:
                        if f is None:
                            f = self._open_append()
                        f.write("".join(formatted))

                    now = time.monotonic()
                    if rolling_mode:
                        if pending_rewrite and (not wrote_any or now - last_flush >= self._flush_interval):
                            if f is not None:
                                f.flush()
                                f.close()
                                f = None
                            self._write_snapshot(entries)
                            pending_rewrite = False
                            wrote_any = True
                            last_flush = now
                    elif not wrote_any or now - last_flush >= self._flush_interval:
                        f.flush()
                        wrote_any = True
                        last_flush = now
                except Exception:
                    # One weird disk hiccup won't kill the logger thread
                    time.sleep(0.5)
        finally:
            try:
                if f is not None:
                    f.flush()
                    f.close()
                    f = None
                if pending_rewrite:
                    self._write_snapshot(entries)
            except Exception:
                pass

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)


_logger = FastSideBySideLogger(log_dir=LOG_DIR, max_entries=MAX_ENTRIES)


def log_traffic(source: str, data) -> None:
    _logger.log(source, data)

@app.post("/api/drone1/restart-service")
@flight_command_guard("drone1")
def restart_drone1_service():
    body = request.get_json(silent=True) or {}
    if body.get("operator_confirmed") is not True:
        return jsonify({"ok": False, "error": "Operator confirmation is required"}), 400
    try:
        ensure_radio(bridge, "drone1")
        res = bridge.request(
            "RESTART_SERVICE",
            {"operator_confirmed": True},
            timeout=10,
            attempts=1,
        )
        return jsonify({
            "ok": True,
            "message": res.get("message", "Restarting drone-gcs service"),
            "data": res.get("data", {}),
        })
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 502
@app.get("/api/download-waypoints")
def download_waypoints():
    if not mission_path or not os.path.isfile(mission_path):
        return jsonify({"error": "Generate a mission first."}), 404
    return send_file(mission_path, as_attachment=True, download_name="lawnmower.waypoints", mimetype="text/plain")


@app.post("/api/send-mission")
@flight_command_guard("drone1")
def send_mission():
    global mission_meta
    if not mission_path or not os.path.isfile(mission_path):
        return jsonify({"error": "Generate a waypoint file first."}), 400
    try:
        ensure_radio(bridge, "drone1")
        result = bridge.send_mission_file(mission_path, chunk_bytes=config.CHUNK_BYTES)
        mission_meta = {**(mission_meta or {}), "sent_to_pi": True, "transfer": result, "uploaded": False}
        return jsonify({"ok": True, "message": "Pi reconstructed and verified the waypoint file.", "data": result})
    except Exception as exc:
        return jsonify({"error": str(exc)}), 502


@app.post("/api/upload-mission")
@flight_command_guard("drone1")
def upload_mission():
    global mission_meta
    if not mission_meta or not mission_meta.get("sent_to_pi"):
        return jsonify({"error": "Send and verify the waypoint file on the Pi first."}), 400
    try:
        ensure_radio(bridge, "drone1")
        result = bridge.request("UPLOAD_REQUEST", {}, timeout=120)
        mission_meta = {**mission_meta, "uploaded": True, "upload_result": result.get("data", {})}
        return jsonify({"ok": True, "message": result.get("message", "Pixhawk acknowledged mission upload."), "data": result.get("data", {})})
    except Exception as exc:
        mission_meta = {**mission_meta, "uploaded": False}
        return jsonify({"error": str(exc)}), 502


@app.post("/api/start-mission")
@flight_command_guard("drone1")
def start_mission():
    if not mission_meta or not mission_meta.get("uploaded"):
        return jsonify({"error": "Mission must be uploaded and acknowledged before starting."}), 400
    try:
        ensure_radio(bridge, "drone1")
        result = bridge.request("START_REQUEST", {"operator_confirmed": True}, timeout=60)
        return jsonify({"ok": True, "message": result.get("message", "Start sequence completed."), "data": result.get("data", {})})
    except Exception as exc:
        return jsonify({"error": str(exc)}), 502


@app.post("/api/arm")
@flight_command_guard("drone1")
def arm():
    """Arm the Pixhawk without starting or changing the current mission."""
    if not flight_control_fresh(bridge):
        return jsonify({"error": "Radio or Pixhawk heartbeat is stale"}), 409
    try:
        ensure_radio(bridge, "drone1")
        result = bridge.request("ARM_REQUEST", {"operator_confirmed": True}, timeout=15)
        data = result.get("data", {})
        return jsonify({"ok": True,
                        "message": result.get("message", "Pixhawk arm command acknowledged."),
                        "data": data})
    except Exception as exc:
        return jsonify({"error": str(exc)}), 502


@app.post("/api/disarm")
@flight_command_guard("drone1")
def disarm():
    """Request normal Pixhawk disarming and wait for state confirmation."""
    if not flight_control_fresh(bridge):
        return jsonify({"error": "Radio or Pixhawk heartbeat is stale"}), 409
    try:
        ensure_radio(bridge, "drone1")
        result = bridge.request("DISARM_REQUEST", {"operator_confirmed": True}, timeout=15)
        data = result.get("data", {})
        return jsonify({"ok": True,
                        "message": result.get("message", "Pixhawk disarm command acknowledged."),
                        "data": data})
    except Exception as exc:
        return jsonify({"error": str(exc)}), 502


@app.post("/api/drone2/arm")
@flight_command_guard("drone2")
def arm_drone2():
    return _drone2_arm_disarm("ARM_REQUEST")


@app.post("/api/drone2/disarm")
@flight_command_guard("drone2")
def disarm_drone2():
    return _drone2_arm_disarm("DISARM_REQUEST")


def _drone2_arm_disarm(command):
    data = request.get_json(silent=True) or {}
    if not isinstance(data, dict) or data.get("operator_confirmed") is not True:
        return jsonify({"error": "Operator confirmation is required"}), 400

    if not flight_control_fresh(drone2_bridge):
        return jsonify({"error": "Radio or Pixhawk heartbeat is stale"}), 409
    try:
        ensure_radio(drone2_bridge, "drone2")
        result = drone2_bridge.request(command, {"operator_confirmed": True}, timeout=15, attempts=1)
        return jsonify({"ok": True, "message": result.get("message", "Command acknowledged."),
                        "data": result.get("data", {})})
    except Exception as exc:
        return jsonify({"error": str(exc)}), 502


def _change_drone_mode(radio, drone_name):
    body = request.get_json(silent=True)
    if not isinstance(body, dict) or body.get("operator_confirmed") is not True:
        return jsonify({"error": "Operator confirmation is required"}), 400
    mode = body.get("mode")
    if mode not in ("STABILIZE", "ALT_HOLD", "LOITER", "LAND"):
        return jsonify({"error": "Unsupported flight mode"}), 400
    if not flight_control_fresh(radio):
        return jsonify({"error": "Radio or Pixhawk heartbeat is stale; check the connection"}), 409
    try:
        result = radio.request("MODE_REQUEST", {"mode": mode, "operator_confirmed": True},
                               timeout=15, attempts=1)
        data = result.get("data", {})
        if data.get("confirmed") is not True or data.get("mode") != mode:
            raise RuntimeError("Mode confirmation missing; check actual flight mode")
        return jsonify({"ok": True, "message": result.get("message", f"{mode} confirmed"), "data": data})
    except Exception as exc:
        return jsonify({"error": str(exc)}), 502


@app.post("/api/drone1/mode")
@flight_command_guard("drone1")
def mode_drone1():
    return _change_drone_mode(bridge, "drone1")


@app.post("/api/drone2/mode")
@flight_command_guard("drone2")
def mode_drone2():
    return _change_drone_mode(drone2_bridge, "drone2")


@app.post("/api/ping")
def ping():
    try:
        ensure_radio(bridge, "drone1")
        result = bridge.request("PING", {}, timeout=5)
        return jsonify({"ok": True, "message": result.get("message", "Pi reachable.")})
    except Exception as exc:
        return jsonify({"error": str(exc)}), 502
@app.route('/api/vision/<action>', methods=['POST'])
def control_vision(action):
    action = action.lower()
    if action not in ("start", "stop"):
        return jsonify({"error": "Unknown vision action"}), 400
    try:
        ensure_radio(bridge, "drone1")
        result = bridge.request(f"VISION_{action.upper()}", {}, timeout=10)
        return jsonify({"message": result.get("message", f"Camera {action} command acknowledged")})
    except Exception as exc:
        return jsonify({"error": str(exc)}), 502

@app.route('/api/vision/model', methods=['POST'])
def set_model():
    model_name = request.form.get('model', '')
    try:
        ensure_radio(bridge, "drone1")
        result = bridge.request("VISION_MODEL", {"model": model_name}, timeout=30)
        return jsonify({"message": result.get("message", f"Model update acknowledged: {model_name}")})
    except Exception as exc:
        return jsonify({"error": str(exc)}), 502


@app.get("/api/vision/csv")
def download_drone1_csv():
    if not os.path.isfile(config.DRONE1_CSV_PATH):
        return jsonify({"error": "No Drone 1 survivor CSV generated yet."}), 404
    return send_file(
        config.DRONE1_CSV_PATH,
        as_attachment=True,
        download_name="drone1_survivors.csv",
        mimetype="text/csv",
    )


@app.get("/api/vision/outputs")
def vision_outputs():
    csv_exists = os.path.isfile(config.DRONE1_CSV_PATH)
    csv_count = len(load_confirmed_survivors(config.DRONE1_CSV_PATH)) if csv_exists else 0
    return jsonify({
        "csv_exists": csv_exists,
        "csv_count": csv_count,
        "csv_url": "/api/vision/csv" if csv_exists else None,
        "outputs": list_output_videos(config.VIDEO_OUTPUT_DIR),
    })


@app.get("/api/vision/outputs/<path:filename>")
def download_vision_output(filename):
    safe_name = os.path.basename(filename)
    if safe_name != filename:
        return jsonify({"error": "Invalid filename."}), 400
    full_path = os.path.join(config.VIDEO_OUTPUT_DIR, safe_name)
    if not os.path.isfile(full_path):
        return jsonify({"error": "Annotated video not found."}), 404
    return send_file(full_path, as_attachment=False, download_name=safe_name)


@app.post("/api/vision/save-output")
def save_vision_output():
    if request.is_json:
        data = request.get_json(silent=True) or {}
        if data.get("mode") == "scp":
            try:
                res = collect_from_jetson_scp(
                    host=data.get("host"),
                    remote_dir=data.get("remote_dir") or "./nidar_out",
                    output_dir=config.VIDEO_OUTPUT_DIR,
                    csv_dest=config.DRONE1_CSV_PATH,
                )
                return jsonify({
                    "ok": True,
                    "message": f"Collected {res['filename']} and synced {res['confirmed_count']} Drone 1 CSV targets.",
                    "result": res,
                })
            except Exception as exc:
                return jsonify({"error": str(exc)}), 400
        return jsonify({"error": "Unsupported JSON mode."}), 400

    mode = (request.form.get("mode") or "annotated").strip().lower()
    video_file = request.files.get("video")
    if not video_file or not video_file.filename:
        return jsonify({"error": "Select a video file first."}), 400

    os.makedirs(config.VIDEO_OUTPUT_DIR, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="vision_import_") as tmpdir:
        safe_vname = os.path.basename(video_file.filename)
        tmp_video = os.path.join(tmpdir, safe_vname)
        video_file.save(tmp_video)

        csv_file = request.files.get("csv")
        csv_to_use = None
        if csv_file and csv_file.filename:
            tmp_csv = os.path.join(tmpdir, os.path.basename(csv_file.filename))
            csv_file.save(tmp_csv)
            sync_drone1_csv_from_source(tmp_csv, config.DRONE1_CSV_PATH)
            csv_to_use = config.DRONE1_CSV_PATH
        elif os.path.isfile(config.DRONE1_CSV_PATH):
            csv_to_use = config.DRONE1_CSV_PATH

        if mode == "annotate":
            det_file = request.files.get("detections")
            if not det_file or not det_file.filename:
                return jsonify({"error": "detections.jsonl is required when annotating raw video."}), 400
            tmp_det = os.path.join(tmpdir, "detections.jsonl")
            det_file.save(tmp_det)
            stem, ext = os.path.splitext(safe_vname)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            out_path = os.path.join(config.VIDEO_OUTPUT_DIR, f"annotated_{stem}_{stamp}{ext or '.mp4'}")
            res = annotate_session_video(
                raw_video_path=tmp_video,
                detections_path=tmp_det,
                csv_path=csv_to_use,
                output_path=out_path,
            )
            return jsonify({
                "ok": True,
                "message": f"Annotated video saved as {os.path.basename(res['output_path'])} ({res['confirmed_count']} CSV targets).",
                "result": {**res, "filename": os.path.basename(res["output_path"])},
            })

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        stem, ext = os.path.splitext(safe_vname)
        out_name = safe_vname if safe_vname.startswith("annotated_") else f"annotated_{stem}_{stamp}{ext or '.mp4'}"
        saved = save_annotated_output(tmp_video, config.VIDEO_OUTPUT_DIR, out_name)
        return jsonify({
            "ok": True,
            "message": f"Saved annotated video {os.path.basename(saved)} to laptop outputs.",
            "result": {"filename": os.path.basename(saved), "output_path": saved},
        })

@app.post("/api/upload-survivor-csv")
def upload_survivor_csv():
    """Upload and validate a survivor CSV for Drone 2."""

    if "file" not in request.files:
        return jsonify({"error": "No CSV file provided."}), 400

    csv_file = request.files["file"]

    if not csv_file.filename:
        return jsonify({"error": "No file selected."}), 400

    if not csv_file.filename.lower().endswith(".csv"):
        return jsonify({"error": "Please upload a CSV file."}), 400

    os.makedirs(config.UPLOAD_DIR, exist_ok=True)

    temp_path = None

    try:
        # Save temporarily so we can validate before replacing
        fd, temp_path = tempfile.mkstemp(
            suffix=".csv",
            dir=config.UPLOAD_DIR
        )
        os.close(fd)

        csv_file.save(temp_path)

        # Validate and extract coordinates
        coords, skipped_rows = load_coords_from_csv(temp_path)

        # Keep the uploaded CSV only after successful validation
        os.replace(temp_path, config.MANUAL_CSV_PATH)
        temp_path = None

        return jsonify({
            "ok": True,
            "message": "CSV uploaded and validated.",
            "source": "manual",
            "filename": "manual_survivors.csv",
            "valid_survivors": len(coords),
            "skipped_count": len(skipped_rows),
            "skipped_rows": skipped_rows,
            "requires_confirmation": len(skipped_rows) > 0
        })

    except Exception as exc:
        return jsonify({"error": str(exc)}), 400

    finally:
        if temp_path and os.path.exists(temp_path):
            os.remove(temp_path)



@app.post("/api/optimize-mission")
def optimize_drone2_mission():
    global drone2_mission_path, drone2_mission_meta

    data = request.get_json(silent=True) or {}

    # 1. Select CSV source
    source = data.get("source", "manual")

    if source == "manual":
        csv_path = config.MANUAL_CSV_PATH

    elif source == "drone1":
        csv_path = config.DRONE1_CSV_PATH

    else:
        return jsonify({
            "error": "Invalid CSV source. Use 'manual' or 'drone1'."
        }), 400

    # 2. Check CSV availability
    if not os.path.isfile(csv_path):
        return jsonify({
            "error": f"No CSV file found for source: {source}"
        }), 404

    try:
        # 3. Load and validate coordinates
        coords, skipped_rows = load_coords_from_csv(csv_path)

        # 4. Require confirmation if rows were skipped
        if skipped_rows and data.get("confirm_skipped") is not True:
            return jsonify({
                "ok": False,
                "requires_confirmation": True,
                "valid_survivors": len(coords),
                "skipped_count": len(skipped_rows),
                "skipped_rows": skipped_rows,
                "message": "Some CSV rows are invalid. Confirm before generating the mission."
            }), 409

        # 5. Get Drone 2 home coordinates
        home, home_source = get_drone2_home(data)

        # 6. Get mission parameters
        altitude = float(data.get("altitude", 15))
        hold_time = float(data.get("hold_time", 3))

        if not math.isfinite(altitude) or altitude <= 0:
            raise ValueError("Altitude must be a positive finite number.")

        if not math.isfinite(hold_time) or hold_time < 0:
            raise ValueError("Hold time must be a non-negative finite number.")

        # 7. Optimize route
        best_distance, best_path = brute_force_tsp(home, coords)

        # 8. Generate QGC waypoint mission
        mission_text = generate_waypoints(
            home,
            best_path,
            altitude=altitude,
            hold_time=hold_time
        )

        # 9. Save Drone 2 mission
        os.makedirs(config.MISSION_DIR, exist_ok=True)

        mission_path = config.DRONE2_MISSION_PATH

        with drone2_mission_lock:
            temp_path = mission_path + ".tmp"

            try:
                with open(temp_path, "w", encoding="utf-8", newline="\n") as f:
                    f.write(mission_text)

                os.replace(temp_path, mission_path)

            finally:
                if os.path.exists(temp_path):
                    os.remove(temp_path)

            drone2_mission_path = mission_path

            drone2_mission_meta = {
                "filename": os.path.basename(mission_path),
                "source": source,
                "home_source": home_source,
                "home": {
                    "lat": home[0],
                    "lon": home[1]
                },
                "total_survivors": len(coords),
                "skipped_count": len(skipped_rows),
                "skipped_rows": skipped_rows,
                "distance_m": round(best_distance, 2),
                "altitude": altitude,
                "hold_time": hold_time,
                "optimized_order": [
                    {"lat": lat, "lon": lon}
                    for lat, lon in best_path
                ],
                "generated_at": datetime.now().isoformat(),
                "sent_to_pi": False,
                "uploaded": False
            }

        return jsonify({
            "ok": True,
            "message": "Drone 2 mission generated successfully.",
            "metadata": drone2_mission_meta,
            "download_url": "/api/drone2/download-mission"
        })

    except FileNotFoundError as exc:
        return jsonify({"error": str(exc)}), 404

    except (ValueError, TypeError) as exc:
        return jsonify({"error": str(exc)}), 400

    except Exception as exc:
        app.logger.exception("Drone 2 mission optimization failed")
        return jsonify({"error": str(exc)}), 500

@app.route("/api/drone2/download-mission", methods=["GET"])
def download_drone2_mission():
    if not drone2_mission_path or not os.path.exists(drone2_mission_path):
        return jsonify({"error": "No Drone 2 mission generated"}), 404

    return send_file(
        drone2_mission_path,
        as_attachment=True,
        download_name="drone2_mission.waypoints",
        mimetype="text/plain"
    )

@app.route("/api/drone2/send-mission", methods=["POST"])
@flight_command_guard("drone2")
def send_drone2_mission():
    if not drone2_mission_path or not os.path.exists(drone2_mission_path):
        return jsonify({"error": "No Drone 2 mission generated"}), 404

    try:
        ensure_radio(drone2_bridge, "drone2")

        result = drone2_bridge.send_mission_file(drone2_mission_path)

        drone2_mission_meta["sent_to_pi"] = True

        return jsonify({
            "success": True,
            "message": "Mission sent to Drone 2 Jetson",
            "result": result
        })

    except Exception as exc:
        drone2_mission_meta["sent_to_pi"] = False

        return jsonify({
            "success": False,
            "error": str(exc)
        }), 500

@app.route("/api/drone2/upload-mission", methods=["POST"])
@flight_command_guard("drone2")
def upload_drone2_mission():
    if not drone2_mission_path or not os.path.exists(drone2_mission_path):
        return jsonify({"error": "No generated mission found"}), 404

    if not drone2_mission_meta or not drone2_mission_meta.get("sent_to_pi"):
        return jsonify({
            "error": "Send the mission to Drone 2 Jetson first"
        }), 400

    try:
        ensure_radio(drone2_bridge, "drone2")

        result = drone2_bridge.request(
            "UPLOAD_REQUEST",
            {},
            timeout=120
        )

        drone2_mission_meta["uploaded"] = True

        return jsonify({
            "success": True,
            "message": "Mission uploaded to Pixhawk",
            "result": result
        })

    except Exception as exc:
        drone2_mission_meta["uploaded"] = False

        return jsonify({
            "success": False,
            "error": str(exc)
        }), 500

@app.route("/api/drone2/start-mission", methods=["POST"])
@flight_command_guard("drone2")
def start_drone2_mission():
    if not drone2_mission_meta:
        return jsonify({"error": "No mission generated"}), 400

    if not drone2_mission_meta.get("uploaded"):
        return jsonify({
            "error": "Upload the mission to Pixhawk first"
        }), 400

    data = request.get_json(silent=True) or {}

    if data.get("operator_confirmed") is not True:
        return jsonify({
            "error": "Operator confirmation is required"
        }), 400

    try:
        ensure_radio(drone2_bridge, "drone2")

        result = drone2_bridge.request(
            "START_REQUEST",
            {"operator_confirmed": True},
            timeout=30
        )

        drone2_mission_meta["started"] = True

        return jsonify({
            "success": True,
            "message": "Drone 2 mission start command acknowledged",
            "result": result
        })

    except Exception as exc:
        drone2_mission_meta["started"] = False

        return jsonify({
            "success": False,
            "error": str(exc)
        }), 500


def _execute_worker(path):
    """Full chain every time, so a rebooted Jetson / stale flags can never leave it half-armed."""
    global mission_meta
    def step(text):
        execute_state["step"] = text
    try:
        step("Checking radio link")
        ensure_radio(bridge, "drone1")
        ping = bridge.request("PING", {}, timeout=5)
        if not (ping.get("data") or {}).get("pixhawk_connected"):
            raise RuntimeError("Pixhawk is not connected on the drone")
        tel = bridge.telemetry or {}
        if tel.get("lat") is None:
            raise RuntimeError("No GPS position from the drone yet")
        if time.time() - (tel.get("last_update") or 0) > 10:
            raise RuntimeError("No recent telemetry from the drone")

        step("Sending waypoint file to drone")
        result = bridge.send_mission_file(path, chunk_bytes=config.CHUNK_BYTES)
        mission_meta = {**(mission_meta or {}), "sent_to_pi": True, "transfer": result, "uploaded": False}

        step("Uploading mission to Pixhawk")
        up = bridge.request("UPLOAD_REQUEST", {}, timeout=120)
        mission_meta = {**mission_meta, "uploaded": True, "upload_result": up.get("data", {})}

        step("Starting camera and detection")
        bridge.request("VISION_START", {}, timeout=15)

        step("Arming and starting mission")
        bridge.request("START_REQUEST", {"operator_confirmed": True}, timeout=60)

        execute_state["done"] = True
        step("Mission running")
    except Exception as exc:
        execute_state["failure"] = f"{execute_state['step']}: {exc}"
    finally:
        execute_state["running"] = False


@app.post("/api/execute-mission")
@flight_command_guard("drone1")
def execute_mission():
    body = request.get_json(silent=True) or {}
    if body.get("confirmed") is not True:
        return jsonify({"error": "Operator confirmation is required"}), 400
    with mission_lock:
        path = mission_path
    if not path or not os.path.isfile(path):
        return jsonify({"error": "Generate a mission first."}), 400
    with execute_lock:
        if execute_state["running"]:
            return jsonify({"error": "A mission start is already in progress."}), 409
        execute_state.update(running=True, step="Starting", failure=None, done=False)
    threading.Thread(target=_execute_worker, args=(path,), daemon=True, name="execute-mission").start()
    return jsonify({"ok": True, "message": "Mission start sequence began."})


@app.get("/api/execute-status")
def execute_status():
    return jsonify(execute_state)


def _radio_supervisor():
    """Auto-discovers Jetson radio and opens assigned ground radios as soon as plugged in."""
    while True:
        try:
            if bridge.port is None or (_drone1_auto_assigned and bridge.running and bridge.last_rx is None):
                try_auto_connect_drone1()
        except Exception:
            pass
        if bridge.port and not bridge.running:
            try:
                ensure_radio(bridge, "drone1")
            except Exception:
                pass
        if drone2_bridge.port and not drone2_bridge.running:
            try:
                ensure_radio(drone2_bridge, "drone2")
            except Exception:
                pass
        time.sleep(3)


def _on_port_assigned(role, port):
    global _drone1_auto_assigned
    target_bridge = bridge if role == "drone1" else drone2_bridge
    with radio_lock:
        if role == "drone1":
            _drone1_auto_assigned = False
        if target_bridge.running and _resolve_port_id(target_bridge.port) == _resolve_port_id(port):
            return
        if target_bridge.running:
            target_bridge.stop()
        target_bridge.port = port
    try:
        ensure_radio(target_bridge, role)
        print(f"[OK] {role} ground radio opened on {port}.")
    except Exception as exc:
        print(f"[WARN] {role} radio ({port}): {exc}")


def _print_cli_status():
    for label, role, b in (
        ("Scan Drone (Drone 1)", "drone1", bridge),
        ("Delivery Drone (Drone 2)", "drone2", drone2_bridge),
    ):
        if b.running and b.port_open:
            state = f"CONNECTED on {b.port}"
        elif b.port:
            err = bridge_errors.get(role)
            state = f"ASSIGNED ({b.port}) - {err or 'waiting to open'}"
        else:
            state = "WAITING (not connected yet)"
        print(f"  {label}: {state}")


def _terminal_cli_loop(flask_thread):
    if sys.stdin is None or sys.stdin.closed:
        flask_thread.join()
        return

    time.sleep(0.3)
    print("\n[GCS] Commands: 'connect' (connect remaining drone(s)), 'status', 'quit'")

    while flask_thread.is_alive():
        try:
            cmd = input("gcs> ").strip().lower()
        except EOFError:
            # Non-interactive stdin (piped/background): keep web server alive
            flask_thread.join()
            return
        except KeyboardInterrupt:
            print("\n[GCS] Shutting down...")
            return

        if cmd in ("",):
            continue
        if cmd in ("connect", "c"):
            if not connect_missing_drones_interactive:
                print("[WARN] Interactive port detector unavailable.")
                continue
            with interactive_connect_lock:
                d1 = bridge.port if (bridge.port and bridge.running) else None
                d2 = drone2_bridge.port if (drone2_bridge.port and drone2_bridge.running) else None
                p_scan, p_del = connect_missing_drones_interactive(
                    scan_port=d1,
                    del_port=d2,
                    ask_initial=False,
                    on_assigned=_on_port_assigned,
                )
                if p_scan and not bridge.port:
                    _on_port_assigned("drone1", p_scan)
                if p_del and not drone2_bridge.port:
                    _on_port_assigned("drone2", p_del)
        elif cmd in ("status", "s"):
            _print_cli_status()
        elif cmd in ("help", "h", "?"):
            print("Commands: connect | status | quit")
        elif cmd in ("quit", "exit", "q"):
            print("[GCS] Shutting down...")
            return
        else:
            print("Unknown command. Type 'connect', 'status', or 'quit'.")


if __name__ == "__main__":
    logging.getLogger("werkzeug").setLevel(logging.WARNING)
    os.makedirs(config.MISSION_DIR, exist_ok=True)
    log_traffic("GCS", {"event": "session_start"})

    is_virtual_socket = bool(bridge.port and str(bridge.port).startswith("socket://"))
    interactive_startup = os.getenv("GCS_INTERACTIVE_PORTS", "0").lower() in ("1", "true", "yes")
    if (
        interactive_startup
        and getattr(config, "AUTO_DETECT_PORTS", True)
        and setup_radio_ports_interactive
        and not (bridge.port and drone2_bridge.port)
        and not is_virtual_socket
    ):
        p_scan, p_del = setup_radio_ports_interactive(
            scan_port=bridge.port,
            del_port=drone2_bridge.port,
            on_assigned=_on_port_assigned,
        )
        bridge.port = p_scan
        drone2_bridge.port = p_del
    elif (
        getattr(config, "AUTO_DETECT_PORTS", True)
        and not bridge.port
        and not is_virtual_socket
    ):
        try_auto_connect_drone1()

    try:
        if bridge.port and not bridge.running:
            ensure_radio(bridge, "drone1")
    except Exception as exc:
        print(f"[WARN] Scan drone radio ({bridge.port}): {exc}")

    try:
        if drone2_bridge.port and not drone2_bridge.running:
            ensure_radio(drone2_bridge, "drone2")
    except Exception as exc:
        print(f"[WARN] Delivery drone radio ({drone2_bridge.port}): {exc}")

    threading.Thread(target=_radio_supervisor, daemon=True, name="radio-supervisor").start()
    print(f"[GCS] Starting web server on http://{config.WEB_HOST}:{config.WEB_PORT}")
    flask_thread = threading.Thread(
        target=lambda: app.run(
            host=config.WEB_HOST,
            port=config.WEB_PORT,
            debug=False,
            use_reloader=False,
            threaded=True,
        ),
        daemon=True,
        name="flask-web-server",
    )
    flask_thread.start()
    _terminal_cli_loop(flask_thread)

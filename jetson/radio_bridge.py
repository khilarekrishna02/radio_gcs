"""SiK radio bridge. This class is run as a thread inside flask_app.py so one process owns the radio port."""
import base64
import hashlib
import json
import os
import threading
import time
import uuid
import serial
import config
try:
    from port_detector import detect_radio_port
except ImportError:
    detect_radio_port = None
from protocol import encode_message, decode_message, parse_qgc_wpl


class RadioBridge:
    def __init__(self, pixhawk):
        self.pixhawk = pixhawk
        self.serial = None
        self.running = threading.Event()
        self.reader_thread = None
        self.telemetry_thread = None
        self.write_lock = threading.Lock()
        self.handler_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._command_busy = False
        self._inflight_request_id = None
        self._inflight_kind = None
        self.transfer = None
        self.mission_path = None
        self.last_error = None
        self.events = []
        self.response_cache = {}
        self.vision_thread = None 
          # set by surveillance_loop once the Geotagger exists
        self._auto_cam_lock = threading.Lock()
        self._last_armed_state = None

    @property
    def port_open(self):
        ser = self.serial
        return bool(ser and ser.is_open)

    def _open_serial(self):
        port = config.RADIO_PORT
        if getattr(config, "AUTO_DETECT_PORTS", True) and detect_radio_port:
            exclude = None
            if self.pixhawk and getattr(self.pixhawk, "master", None):
                exclude = getattr(self.pixhawk.master, "address", None)
            detected = detect_radio_port(exclude_port=exclude, preferred_port=port)
            if detected:
                port = detected

        ser = serial.serial_for_url(port, baudrate=config.RADIO_BAUD, timeout=0.25, write_timeout=3)
        self.serial = ser
        print(f"[OK] Pi SiK radio opened on {port} @ {config.RADIO_BAUD}")

    def _drop_serial(self):
        ser, self.serial = self.serial, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def start(self):
        if self.running.is_set():
            return
        os.makedirs(config.MISSION_DIR, exist_ok=True)
        self.running.set()
        try:
            self._open_serial()
        except Exception as exc:
            # Not fatal: _reader keeps retrying, so the radio can be plugged in late or re-plugged.
            self.last_error = str(exc)
            print(f"[WARN] Pi SiK radio {config.RADIO_PORT} not open yet: {exc}")
        self.reader_thread = threading.Thread(target=self._reader, daemon=True, name="sik-reader")
        self.telemetry_thread = threading.Thread(target=self._telemetry_sender, daemon=True, name="telemetry-sender")
        self.reader_thread.start()
        self.telemetry_thread.start()

    def stop(self):
        self.running.clear()
        self._drop_serial()


    
    
    def send(self, message_type, payload=None, request_id=None):
        ser = self.serial
        if not ser or not ser.is_open:
            raise RuntimeError("Pi SiK radio is not open")
        raw = encode_message(message_type, payload, request_id)
        with self.write_lock:
            ser.write(raw)
            ser.flush()

    def send_target(self, pid, lat, lon):
        """Push a geotagged target to the laptop GCS. Returns True if it was written."""
        try:
            self.send("TARGET", {"pid": int(pid), "lat": round(float(lat), 7),
                                 "lon": round(float(lon), 7), "time": time.time()})
            return True
        except Exception as exc:
            self.last_error = str(exc)
            return False

    def _response(self, request_id, ok, message, data=None):
        self.send("RESPONSE", {"ok": bool(ok), "message": str(message), "data": data or {}}, request_id)

    def _cache_response(self, request_id, response):
        if request_id is None:
            return
        key = str(request_id)
        with self._state_lock:
            self.response_cache[key] = response
            if len(self.response_cache) > 200:
                self.response_cache.pop(next(iter(self.response_cache)))

    def _get_cached_response(self, request_id):
        if request_id is None:
            return None
        with self._state_lock:
            return self.response_cache.get(str(request_id))

    def _schedule_restart(self):
        def _delayed_exit():
            # Give the SiK radio time to transmit the flushed RESPONSE packet.
            time.sleep(0.8)
            self.running.clear()
            self._drop_serial()
            # Hard-exit the process so systemd restarts drone-gcs.service.
            os._exit(1)

        threading.Thread(
            target=_delayed_exit,
            daemon=True,
            name="service-restart",
        ).start()

    def _execute_and_respond(self, kind, payload, request_id):
        try:
            data, response_text = self._handle(kind, payload)
            response = {"ok": True, "message": str(response_text), "data": data or {}}
        except Exception as exc:
            self._event(f"{kind} failed: {exc}", "error")
            response = {"ok": False, "message": str(exc), "data": {}}
        self._cache_response(request_id, response)
        try:
            self.send("RESPONSE", response, request_id)
        except Exception as exc:
            self.last_error = str(exc)
        if kind == "RESTART_SERVICE" and response["ok"]:
            self._schedule_restart()

    def _run_command_worker(self, kind, payload, request_id):
        try:
            with self.handler_lock:
                self._execute_and_respond(kind, payload, request_id)
        finally:
            with self._state_lock:
                self._command_busy = False
                self._inflight_request_id = None
                self._inflight_kind = None

    def _auto_set_camera(self, should_run, reason):
        vision = self.vision_thread
        if vision is None:
            return

        def _worker():
            with self._auto_cam_lock:
                with self._state_lock:
                    current_armed = self._last_armed_state
                if should_run and current_armed == "DISARMED":
                    return
                if not should_run and current_armed == "ARMED":
                    return
                try:
                    if should_run:
                        if not vision.camera_running:
                            vision.start_camera()
                            self._event(f"Camera auto-started ({reason})")
                    else:
                        if vision.camera_running:
                            vision.stop_camera()
                            self._event(f"Camera auto-stopped ({reason}); annotating video")
                except Exception as exc:
                    action = "start" if should_run else "stop"
                    self._event(f"Camera auto-{action} failed ({reason}): {exc}", "error")

        threading.Thread(target=_worker, daemon=True, name="auto-camera").start()

    def _on_armed_state(self, armed_state, start_reason="drone armed", stop_reason="drone disarmed after flight"):
        if armed_state not in ("ARMED", "DISARMED"):
            return
        with self._state_lock:
            prev_armed = self._last_armed_state
            self._last_armed_state = armed_state
        if armed_state == "ARMED" and prev_armed != "ARMED":
            self._auto_set_camera(True, start_reason)
        elif armed_state == "DISARMED" and prev_armed == "ARMED":
            self._auto_set_camera(False, stop_reason)

    def _event(self, message, level="info", progress=None, total=None):
        payload = {"message": message, "level": level, "time": time.time()}
        if progress is not None: payload["progress"] = progress
        if total is not None: payload["total"] = total
        self.events.append(payload)
        self.events = self.events[-100:]
        try: self.send("EVENT", payload)
        except Exception: pass

    def _reader(self):
        while self.running.is_set():
            # Reopen the radio whenever it is missing (boot order, USB unplug, brown-out).
            ser = self.serial
            if ser is None or not ser.is_open:
                try:
                    self._open_serial()
                except Exception as exc:
                    self.last_error = str(exc)
                    time.sleep(2)
                continue
            try:
                line = ser.readline()
                if not line:
                    continue

                msg = decode_message(line)
                kind = msg.get("type")
                request_id = msg.get("request_id")
                payload = msg.get("payload") or {}
                cached = self._get_cached_response(request_id)
                if cached is not None:
                    self.send("RESPONSE", cached, request_id)
                    continue
                # Fast path: never let a hung vision/Pixhawk command block PING or RESTART_SERVICE.
                if kind in ("PING", "RESTART_SERVICE"):
                    self._execute_and_respond(kind, payload, request_id)
                    continue
                req_key = str(request_id) if request_id is not None else None
                with self._state_lock:
                    if self._command_busy:
                        if req_key is not None and req_key == self._inflight_request_id:
                            continue
                        busy_kind = self._inflight_kind
                    else:
                        self._command_busy = True
                        self._inflight_request_id = req_key
                        self._inflight_kind = kind
                        busy_kind = None
                if busy_kind is not None:
                    self.send(
                        "RESPONSE",
                        {"ok": False, "message": f"Busy executing {busy_kind}; try again shortly", "data": {}},
                        request_id,
                    )
                    continue
                threading.Thread(
                    target=self._run_command_worker,
                    args=(kind, payload, request_id),
                    daemon=True,
                    name="cmd-worker",
                ).start()
            except serial.SerialException as exc:
                self.last_error = f"Radio serial error: {exc}"
                self._drop_serial()
                time.sleep(1)
            except Exception as exc:
                if self.running.is_set():
                    self.last_error = str(exc)
                    time.sleep(0.2)

    def _handle(self, kind, p):
        if kind == "PING":
            connected = self.pixhawk.master is not None and self.pixhawk.connected
            return {"pixhawk_connected": connected}, "Pi radio link is responding"
        if kind == "MISSION_BEGIN":
            transfer_id = str(p.get("transfer_id", ""))
            size, chunks = int(p.get("size", -1)), int(p.get("chunks", -1))
            digest = str(p.get("sha256", ""))
            filename = os.path.basename(str(p.get("filename", "mission.waypoints")))
            if not transfer_id or size <= 0 or size > 2_000_000 or chunks <= 0 or len(digest) != 64:
                raise ValueError("Invalid transfer metadata")
            self.transfer = {"id": transfer_id, "size": size, "chunks": chunks, "sha256": digest,
                             "filename": filename, "parts": {}, "received": 0}
            return {"transfer_id": transfer_id, "expected_chunks": chunks}, "Mission transfer initialized"
        if kind == "MISSION_CHUNK":
            t = self.transfer
            if not t or p.get("transfer_id") != t["id"]:
                raise ValueError("No matching active mission transfer")
            index = int(p.get("index", -1))
            if not 0 <= index < t["chunks"]:
                raise ValueError("Chunk index out of range")
            try: chunk = base64.b64decode(p.get("data", ""), validate=True)
            except Exception as exc: raise ValueError("Chunk is not valid base64") from exc
            if len(chunk) > 1024:
                raise ValueError("Chunk too large")
            # Duplicate chunk retry is idempotent; identical duplicate is accepted.
            if index in t["parts"] and t["parts"][index] != chunk:
                raise ValueError("Conflicting duplicate chunk")
            t["parts"][index] = chunk
            return {"index": index, "received_chunks": len(t["parts"]), "total_chunks": t["chunks"]}, f"Chunk {index + 1}/{t['chunks']} accepted"
        if kind == "MISSION_END":
            t = self.transfer
            if not t or p.get("transfer_id") != t["id"]:
                raise ValueError("No matching active mission transfer")
            if len(t["parts"]) != t["chunks"]:
                raise ValueError(f"Missing chunks: received {len(t['parts'])}/{t['chunks']}")
            data = b"".join(t["parts"][i] for i in range(t["chunks"]-0))
            if len(data) != t["size"]:
                raise ValueError(f"File size mismatch: expected {t['size']}, received {len(data)}")
            digest = hashlib.sha256(data).hexdigest()
            if digest != t["sha256"]:
                raise ValueError("SHA-256 checksum mismatch")
            text = data.decode("utf-8")
            # Parse before saving so malformed files are not accepted.
            items = parse_qgc_wpl(text)
            path = os.path.join(config.MISSION_DIR, "received_lawnmower.waypoints")
            with open(path, "wb") as f: f.write(data)
            self.mission_path = path
            self.pixhawk.uploaded = False
            self.transfer = None
            return {"filename": t["filename"], "size": len(data), "sha256": digest,
                    "mission_items": len(items)}, "Mission file reconstructed and checksum verified"
        if kind == "UPLOAD_REQUEST":
            if not self.mission_path or not os.path.isfile(self.mission_path):
                raise RuntimeError("No verified mission file has been received")
            with open(self.mission_path, "r", encoding="utf-8") as f:
                items = parse_qgc_wpl(f.read())
            self._event(f"Uploading {len(items)} mission items to Pixhawk")
            result = self.pixhawk.upload_mission(items, progress=lambda m, n, total: self._event(m, progress=n, total=total))
            return result, "Pixhawk acknowledged mission upload"
        if kind == "ARM_REQUEST":
            if p.get("operator_confirmed") is not True:
                raise PermissionError("Operator confirmation is required")
            result = self.pixhawk.arm_vehicle()
            self._on_armed_state("ARMED", start_reason="drone armed")
            return result, "Pixhawk armed and heartbeat state confirmed"
        if kind == "DISARM_REQUEST":
            if p.get("operator_confirmed") is not True:
                raise PermissionError("Operator confirmation is required")
            result = self.pixhawk.disarm_vehicle()
            self._on_armed_state("DISARMED", stop_reason="drone disarmed after flight")
            return result, "Pixhawk disarmed and heartbeat state confirmed"
        if kind == "MODE_REQUEST":
            if p.get("operator_confirmed") is not True:
                raise PermissionError("Operator confirmation is required")
            mode = p.get("mode")
            result = self.pixhawk.set_mode(mode)
            return result, f"Pixhawk confirmed {mode} mode"

        if kind == "START_REQUEST":
            if p.get("operator_confirmed") is not True:
                raise PermissionError("Operator confirmation is required")
            result = self.pixhawk.start_mission()
            self._on_armed_state("ARMED", start_reason="mission started")
            return result, "Mission start sequence completed"
        if kind in ("VISION_START", "VISION_STOP"):
            vision = self.vision_thread
            if vision is None:
                raise RuntimeError("Vision pipeline is not running on the drone")
            if kind == "VISION_START":
                vision.start_camera()
            else:
                vision.stop_camera()
            return {
                "camera_running": bool(vision.camera_running),
                "recording": bool(getattr(vision, "recording", False)),
                "annotating": bool(getattr(vision, "annotating", False)),
            }, ("Camera started (recording)" if kind == "VISION_START" else "Camera stopped; annotating video")
        if kind == "VISION_MODEL":
            vision = self.vision_thread
            if vision is None:
                raise RuntimeError("Vision pipeline is not running on the drone")
            name = os.path.basename(str(p.get("model", "")))
            if not name.endswith(".pt"):
                raise ValueError("Model must be a .pt file")
            vision.load_model(name)
            return {"model": name}, f"Model switched to {name}"
        if kind == "RESTART_SERVICE":
            if p.get("operator_confirmed") is not True:
                raise PermissionError("Operator confirmation is required")
            if self.pixhawk and self.pixhawk.telemetry.get("armed") == "ARMED":
                raise RuntimeError("Refusing to restart drone-gcs while drone is ARMED")
            return {"restarting": True, "service": "drone-gcs"}, "Restarting drone-gcs service"
        raise ValueError(f"Unsupported message type: {kind}")

    def _telemetry_sender(self):
        while self.running.is_set():
            try:
                t = dict(self.pixhawk.telemetry)
                # Compact floats to reduce packet size over 57600 baud wireless radio
                payload = {
                    "lat": round(t["lat"], 7) if isinstance(t.get("lat"), (int, float)) else None,
                    "lon": round(t["lon"], 7) if isinstance(t.get("lon"), (int, float)) else None,
                    "alt": round(t["alt"], 2) if isinstance(t.get("alt"), (int, float)) else None,
                    "mode": t.get("mode"),
                    "armed": t.get("armed"),
                    "status": t.get("status"),
                    "groundspeed": round(t["groundspeed"], 2) if isinstance(t.get("groundspeed"), (int, float)) else None,
                    "lidar_reading": t.get("lidar_reading"),
                    "roll": round(t["roll"], 4) if isinstance(t.get("roll"), (int, float)) else 0.0,
                    "pitch": round(t["pitch"], 4) if isinstance(t.get("pitch"), (int, float)) else 0.0,
                    "yaw": round(t["yaw"], 4) if isinstance(t.get("yaw"), (int, float)) else 0.0,
                    "satellites_visible": t.get("satellites_visible"),
                    "gps_fix": t.get("gps_fix"),
                    "pixhawk_heartbeat_age": self.pixhawk.heartbeat_age(),
                }
                self._on_armed_state(payload.get("armed"))
                vision = self.vision_thread
                if vision is not None:
                    payload["vision"] = {
                        "camera_running": bool(vision.camera_running),
                        "model": getattr(vision, "model_name", None),
                        "recording": bool(getattr(vision, "recording", False)),
                        "annotating": bool(getattr(vision, "annotating", False)),
                        "last_video": getattr(vision, "last_annotated_video", None),
                        "confirmed_count": getattr(vision, "last_confirmed_count", 0),
                    }
                self.send("TELEMETRY", payload)
            except Exception as exc:
                self.last_error = str(exc)
            time.sleep(config.TELEMETRY_PERIOD)


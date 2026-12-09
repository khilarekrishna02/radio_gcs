"""Port auto-detection for laptop GCS ground radios.

Supports detecting single or multiple telemetry radios (e.g. Drone 1 and Drone 2)
across Linux (/dev/ttyUSB*, /dev/serial/by-id/*) and Windows (COM ports).
"""

import glob
import json
import os
import time
import serial
import serial.tools.list_ports

RADIO_IDENTIFIERS = [
    "sik", "radio", "ft232", "cp210", "ch340", "ch341", "pl2303", "uart bridge",
    "silicon labs", "0403:6001", "0403:6015", "10c4:ea60", "1a86:7523",
]

IGNORED_PORT_IDENTIFIERS = (
    "bluetooth",
    "bthenum",
)


def list_candidate_ports():
    """Lists available ports excluding dummy system ttyS*, deduplicated by real device path."""
    ports = []
    seen_real = set()

    def _add(path):
        if not path:
            return
        real = os.path.realpath(path)
        if real not in seen_real:
            seen_real.add(real)
            ports.append(path)

    # Priority 1: Persistent by-id
    for path in sorted(glob.glob("/dev/serial/by-id/*")):
        _add(path)

    # Priority 2: USB / ACM serial nodes
    for pattern in ("/dev/ttyUSB*", "/dev/ttyACM*"):
        for path in sorted(glob.glob(pattern)):
            _add(os.path.realpath(path))

    # Priority 3: pyserial comports
    try:
        for p in serial.tools.list_ports.comports():
            # Skip empty linux ttyS dummy ports
            if p.device.startswith("/dev/ttyS") and (not p.hwid or p.hwid == "n/a"):
                continue
            _add(p.device)
    except Exception:
        pass

    return ports


def inspect_port_info(device_path):
    desc = ""
    mfg = ""
    hwid = ""
    vid_pid = ""
    try:
        for p in serial.tools.list_ports.comports():
            if p.device == device_path or os.path.realpath(p.device) == os.path.realpath(device_path):
                desc = p.description or ""
                mfg = p.manufacturer or ""
                hwid = p.hwid or ""
                if p.vid is not None and p.pid is not None:
                    vid_pid = f"{p.vid:04x}:{p.pid:04x}"
                break
    except Exception:
        pass
    return f"{desc} {mfg} {hwid} {vid_pid}".lower()


def detect_radio_port(exclude_ports=None, preferred_port=None):
    """
    Finds a candidate telemetry radio port.
    Excludes any ports in exclude_ports (e.g., if already assigned to Drone 1).
    """
    if exclude_ports is None:
        exclude_ports = []
    exclude_resolved = [_resolve_port_id(p) for p in exclude_ports if p]

    candidates = [p for p in list_candidate_ports() if _resolve_port_id(p) not in exclude_resolved]

    if not candidates:
        return preferred_port

    non_bt = [
        p for p in candidates
        if not any(ig in inspect_port_info(p) for ig in IGNORED_PORT_IDENTIFIERS)
    ]
    pool = non_bt or candidates

    # 1. Match descriptors
    for p in pool:
        info = inspect_port_info(p)
        if any(ident in info for ident in RADIO_IDENTIFIERS) or "ttyusb" in p.lower():
            return p

    # 2. Return first available candidate
    return pool[0]


def list_usb_radio_candidates(exclude_ports=None):
    """Return likely USB/SiK radio ports, excluding already-assigned and Bluetooth ports."""
    exclude_resolved = {_resolve_port_id(p) for p in (exclude_ports or []) if p}
    candidates = [p for p in list_candidate_ports() if _resolve_port_id(p) not in exclude_resolved]
    preferred = []
    fallback = []
    for p in candidates:
        info = inspect_port_info(p)
        if any(ig in info for ig in IGNORED_PORT_IDENTIFIERS):
            continue
        if any(ident in info for ident in RADIO_IDENTIFIERS) or "ttyusb" in p.lower():
            preferred.append(p)
        else:
            fallback.append(p)
    return preferred or fallback


def probe_jetson_radio_port(candidates, baud=57600, timeout=1.4):
    """Listen briefly on candidate ports for Jetson v1 JSON telemetry or PING response."""
    ping_frame = (
        json.dumps({"v": 1, "type": "PING", "request_id": "probe", "payload": {}}, separators=(",", ":"))
        + "\n"
    ).encode("utf-8")

    for port in candidates:
        ser = None
        try:
            ser = serial.serial_for_url(port, baudrate=baud, timeout=0.2, write_timeout=1)
            deadline = time.time() + timeout
            ping_sent = False
            while time.time() < deadline:
                if not ping_sent and (deadline - time.time()) <= (timeout - 0.35):
                    try:
                        ser.write(ping_frame)
                        ser.flush()
                    except Exception:
                        pass
                    ping_sent = True
                raw = ser.readline()
                if not raw:
                    continue
                try:
                    msg = json.loads(raw.decode("utf-8", errors="ignore").strip())
                except Exception:
                    continue
                if isinstance(msg, dict) and msg.get("v") == 1 and msg.get("type") in (
                    "TELEMETRY", "EVENT", "RESPONSE", "TARGET"
                ):
                    return port
        except Exception:
            continue
        finally:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
    return None


def _resolve_port_id(port):
    if not port:
        return None
    if "://" in str(port):
        return str(port)
    return os.path.realpath(port)


def wait_for_new_port(known_ports, timeout=None, poll_interval=1.0):
    """
    Watches for a new serial port to appear that is not in known_ports.
    OS-independent: works on Windows, Linux, and macOS.
    Returns the new port path/name or None if timed out.
    """
    import time
    known_resolved = {_resolve_port_id(p) for p in known_ports if p}
    start_time = time.time()

    while True:
        current_candidates = list_candidate_ports()
        for p in current_candidates:
            if _resolve_port_id(p) not in known_resolved:
                return p
        if timeout is not None and (time.time() - start_time) >= timeout:
            return None
        time.sleep(poll_interval)


def prompt_connect_now_or_later(prompt_text="Connect drone radios [n]ow or [l]ater? [n/l]: "):
    """Prompt the user whether to connect now ('now') or defer ('later')."""
    while True:
        try:
            choice = input(prompt_text).strip().lower()
        except (EOFError, KeyboardInterrupt):
            print("\nDeferring connection to later.")
            return "later"
        if choice in ("n", "now", "y", "yes"):
            return "now"
        if choice in ("l", "later", "skip", "wait"):
            return "later"
        print("Invalid choice. Please enter 'n' (now) or 'l' (later).")


def prompt_assign_drone(port_name):
    """
    Prompts the user to assign a detected port to Scan (Drone 1) or Delivery (Drone 2).
    Returns 'scan' or 'del'.
    """
    while True:
        try:
            choice = input(
                f"\n[RADIO DETECTED] Port '{port_name}' detected.\n"
                "Assign to Scan drone (s) or Delivery drone (d)? [s/d]: "
            ).strip().lower()
        except (EOFError, KeyboardInterrupt):
            print("\nAssignment cancelled or input unavailable. Defaulting to Scan.")
            return "scan"
        if choice in ("s", "scan", "1"):
            return "scan"
        elif choice in ("d", "del", "delivery", "2"):
            return "del"
        print("Invalid choice. Please enter 's' for Scan or 'd' for Delivery.")


def _select_or_wait_port(label, exclude_ports=None):
    """Pick an available candidate port (excluding exclude_ports) or wait for a new plug-in."""
    exclude_resolved = {_resolve_port_id(p) for p in (exclude_ports or []) if p}
    candidates = [p for p in list_candidate_ports() if _resolve_port_id(p) not in exclude_resolved]

    if len(candidates) == 1:
        return candidates[0]

    if len(candidates) > 1:
        print(f"\n[INFO] Multiple candidate ports detected for {label}:")
        for idx, p in enumerate(candidates, start=1):
            info = inspect_port_info(p).strip()
            print(f"  {idx}. {p}" + (f" ({info})" if info else ""))
        while True:
            try:
                choice = input(
                    f"Select port [1-{len(candidates)}] (Enter=1, 'w'=wait for new plug-in, 'l'=later): "
                ).strip().lower()
            except (EOFError, KeyboardInterrupt):
                print("\nSelection cancelled.")
                return None
            if choice == "":
                return candidates[0]
            if choice in ("l", "later"):
                return None
            if choice in ("w", "wait"):
                break
            if choice.isdigit() and 1 <= int(choice) <= len(candidates):
                return candidates[int(choice) - 1]
            print("Invalid selection.")
        known = list(exclude_resolved) + candidates
    else:
        print(f"\n[INFO] No available telemetry radio detected yet for {label}.")
        known = list(exclude_resolved)

    print(f"[ACTION] Please insert the telemetry radio for {label} (Ctrl+C to cancel/defer)...")
    try:
        return wait_for_new_port(known_ports=known)
    except KeyboardInterrupt:
        print(f"\n[INFO] Cancelled waiting for {label}.")
        return None


def connect_missing_drones_interactive(scan_port=None, del_port=None, ask_initial=True, on_assigned=None):
    """
    Connect missing drone radio ports interactively without forcing both at startup.

    - If both are already assigned, reports and returns immediately.
    - If one is already assigned, only prompts for the other drone.
    - If neither is assigned:
      - When ask_initial=True, asks first whether to connect now or later.
      - When connecting now, assigns the first radio, then asks whether to connect
        the second drone now or later.
    Returns (scan_port, del_port).
    """
    if scan_port and del_port:
        print(f"[INFO] Both drones already assigned -> Scan: {scan_port} | Delivery: {del_port}")
        return scan_port, del_port

    def _assign(role, port):
        nonlocal scan_port, del_port
        if role == "scan":
            scan_port = port
            print(f"[OK] Assigned {port} -> SCAN DRONE (Drone 1)")
            if on_assigned:
                on_assigned("drone1", port)
        else:
            del_port = port
            print(f"[OK] Assigned {port} -> DELIVERY DRONE (Drone 2)")
            if on_assigned:
                on_assigned("drone2", port)

    # Case 1: One drone is already connected -> only ask for the other drone.
    if scan_port or del_port:
        existing_port = scan_port or del_port
        existing_label = "Scan Drone (Drone 1)" if scan_port else "Delivery Drone (Drone 2)"
        missing_role = "del" if scan_port else "scan"
        missing_label = "DELIVERY DRONE (Drone 2)" if missing_role == "del" else "SCAN DRONE (Drone 1)"

        print(f"[INFO] {existing_label} is already connected on {existing_port}.")
        if ask_initial:
            if prompt_connect_now_or_later(f"Connect {missing_label} [n]ow or [l]ater? [n/l]: ") == "later":
                print(f"[INFO] {missing_label} deferred. GCS will wait until you connect it.")
                return scan_port, del_port

        chosen = _select_or_wait_port(missing_label, exclude_ports=[existing_port])
        if chosen:
            _assign(missing_role, chosen)
        return scan_port, del_port

    # Case 2: Neither drone is connected yet.
    if ask_initial:
        if prompt_connect_now_or_later("Connect drone radios [n]ow or [l]ater? [n/l]: ") == "later":
            print("[INFO] Deferring drone radio connections. Starting GCS and waiting for connect...")
            return None, None

    first_port = _select_or_wait_port("first drone (Scan or Delivery)", exclude_ports=[])
    if not first_port:
        return None, None

    role = prompt_assign_drone(first_port)
    _assign(role, first_port)

    other_role = "del" if role == "scan" else "scan"
    other_label = "DELIVERY DRONE (Drone 2)" if other_role == "del" else "SCAN DRONE (Drone 1)"
    if prompt_connect_now_or_later(f"\nConnect {other_label} [n]ow or [l]ater? [n/l]: ") == "later":
        print(f"[INFO] {other_label} deferred. You can connect it later from the web UI or 'connect' command.")
        return scan_port, del_port

    second_port = _select_or_wait_port(other_label, exclude_ports=[first_port])
    if second_port:
        _assign(other_role, second_port)

    return scan_port, del_port


def setup_radio_ports_interactive(scan_port=None, del_port=None, on_assigned=None):
    """
    Interactive and dynamic device detection for Drone 1 (Scan) and Drone 2 (Delivery).
    Supports connecting neither, one, or both drones at startup and connecting the rest later.
    Returns a tuple: (scan_port, del_port)
    """
    print("\n" + "=" * 60)
    print("        GCS DUAL-DRONE RADIO PORT CONFIGURATION")
    print("=" * 60)

    scan_port, del_port = connect_missing_drones_interactive(
        scan_port=scan_port,
        del_port=del_port,
        ask_initial=True,
        on_assigned=on_assigned,
    )

    print("=" * 60)
    print(
        f"Configured Ports -> Scan Drone: {scan_port or 'WAITING (later)'} "
        f"| Delivery Drone: {del_port or 'WAITING (later)'}"
    )
    print("=" * 60 + "\n")
    return scan_port, del_port


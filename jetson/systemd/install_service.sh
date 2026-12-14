#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
JETSON_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
TEMPLATE_FILE="$SCRIPT_DIR/drone-gcs.service"
SERVICE_USER="${GCS_SERVICE_USER:-${SUDO_USER:-$(id -un)}}"
PYTHON_BIN="${GCS_PYTHON_BIN:-$(command -v python3)}"
TARGET_FILE="/etc/systemd/system/drone-gcs.service"

if [[ ! -f "$TEMPLATE_FILE" ]]; then
    echo "Service template not found: $TEMPLATE_FILE" >&2
    exit 1
fi

TMP_FILE="$(mktemp)"
trap 'rm -f "$TMP_FILE"' EXIT

sed \
    -e "s|^User=.*|User=$SERVICE_USER|" \
    -e "s|^WorkingDirectory=.*|WorkingDirectory=$JETSON_DIR|" \
    -e "s|^ExecStart=.*|ExecStart=$PYTHON_BIN $JETSON_DIR/flask_app.py|" \
    "$TEMPLATE_FILE" > "$TMP_FILE"

if [[ "${1:-}" == "--print" ]]; then
    cat "$TMP_FILE"
    exit 0
fi

sudo cp "$TMP_FILE" "$TARGET_FILE"
sudo systemctl daemon-reload
echo "Installed $TARGET_FILE (User=$SERVICE_USER, WorkingDirectory=$JETSON_DIR, ExecStart=$PYTHON_BIN $JETSON_DIR/flask_app.py)"

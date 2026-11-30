#!/usr/bin/env bash
set -Eeuo pipefail

ROOT=/workspace/avion-cargo
cd "$ROOT"

if [[ ! -f pyproject.toml || ! -f poetry.lock ]]; then
  echo "ERROR: $ROOT must be the avion-cargo repository root (pyproject.toml and poetry.lock are required)." >&2
  exit 2
fi

if [[ ! -f .venv/pyvenv.cfg ]]; then
  mkdir -p .venv
  /usr/bin/python3 -m venv --system-site-packages .venv
fi
if grep -q '^include-system-site-packages = false$' .venv/pyvenv.cfg; then
  sed -i 's/^include-system-site-packages = false$/include-system-site-packages = true/' .venv/pyvenv.cfg
fi

poetry env use "$ROOT/.venv/bin/python"
poetry install --with dev,faruco

# Reconcile the shared npm workspaces once per dependency/lockfile revision.
# npm writes the root lockfile on the first install; subsequent starts use it.
UI_ROOT="$ROOT/src"
UI_STATE="$UI_ROOT/node_modules/.avion-ui-install-state"
# Discard a lockfile from the earlier one-package layout; it does not describe
# the src-level aggregator and its three workspaces.
if [[ -f "$UI_ROOT/package-lock.json" ]] && ! node - "$UI_ROOT/package-lock.json" <<'NODE'
const fs = require("node:fs");
const lock = JSON.parse(fs.readFileSync(process.argv[2], "utf8"));
const workspaces = lock.packages?.[""]?.workspaces ?? [];
const expected = ["shared/ui", "payload_manual/ui", "payload_manual_trilateration/ui"];
if (lock.packages?.[""]?.name !== "avion-cargo-src" || expected.some((name) => !workspaces.includes(name))) process.exit(1);
NODE
then
  rm -f -- "$UI_ROOT/package-lock.json"
fi
ui_install_hash() {
  {
    sha256sum \
      "$UI_ROOT/package.json" \
      "$UI_ROOT/shared/ui/package.json" \
      "$UI_ROOT/payload_manual/ui/package.json" \
      "$UI_ROOT/payload_manual_trilateration/ui/package.json"
    if [[ -f "$UI_ROOT/package-lock.json" ]]; then
      sha256sum "$UI_ROOT/package-lock.json"
    else
      printf '%s\n' 'package-lock.json not generated yet'
    fi
  } | sha256sum | cut -d' ' -f1
}
UI_HASH="$(ui_install_hash)"
if [[ ! -f "$UI_STATE" ]] || [[ "$(cat "$UI_STATE")" != "$UI_HASH" ]] || [[ ! -x "$UI_ROOT/node_modules/.bin/tauri" ]] || [[ ! -x "$UI_ROOT/node_modules/.bin/vite" ]] || [[ ! -x "$UI_ROOT/node_modules/.bin/vue-tsc" ]]; then
  # Clear old app-local/shared installs from the previous, non-ancestor layout.
  rm -rf -- \
    "$UI_ROOT/node_modules" \
    "$UI_ROOT/shared/ui/node_modules" \
    "$UI_ROOT/payload_manual/ui/node_modules" \
    "$UI_ROOT/payload_manual_trilateration/ui/node_modules"
  npm --prefix "$UI_ROOT" install --include=dev --no-audit --no-fund
  UI_HASH="$(ui_install_hash)"
  printf '%s\n' "$UI_HASH" > "$UI_STATE"
fi

poetry run python - <<'PY'
import cv2
import rclpy
from faruco_bridge import Detector
from sensor_msgs.msg import Image

print(f"Python dependencies ready; OpenCV={cv2.__version__}; ArUco={hasattr(cv2, 'aruco')}")
print(f"ROS 2 image message available: {Image.__name__}")
print(f"FArUco detector available: {Detector.__name__}")
PY

poetry run precision_landing --help >/dev/null
poetry run calibrate_camera --help >/dev/null
poetry run payload_manual_trilateration --help >/dev/null
echo "Workspace ready at $ROOT (Python $(poetry run python --version 2>&1))."

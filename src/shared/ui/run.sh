#!/usr/bin/env bash
set -Eeuo pipefail

if [[ $# -lt 2 ]]; then
  echo "Usage: run.sh APP_UI_DIRECTORY TAURI_COMMAND [ARGS...]" >&2
  exit 2
fi

ROOT="${AVION_CARGO_ROOT:-/workspace/avion-cargo}"
ROOT="$(cd "$ROOT" && pwd)"
SHARED_UI_DIR="$ROOT/src/shared/ui"
APP_UI_DIR="$1"
shift

if [[ "$APP_UI_DIR" != /* ]]; then
  APP_UI_DIR="$ROOT/$APP_UI_DIR"
fi
APP_UI_DIR="$(cd "$APP_UI_DIR" && pwd)"
TAURI_DIR="$APP_UI_DIR/src-tauri"

if [[ ! -f "$TAURI_DIR/tauri.identity.json" ]]; then
  echo "Missing Tauri identity configuration: $TAURI_DIR/tauri.identity.json" >&2
  exit 2
fi
if [[ ! -x "$SHARED_UI_DIR/node_modules/.bin/tauri" ]]; then
  echo "Shared Tauri CLI is not installed. Run docker/prepare-workspace.sh first." >&2
  exit 2
fi

# Keep application imports resolving through the one shared dependency install.
APP_NODE_MODULES="$APP_UI_DIR/node_modules"
if [[ -e "$APP_NODE_MODULES" && ! -L "$APP_NODE_MODULES" ]]; then
  echo "Refusing to replace application-local node_modules: $APP_NODE_MODULES" >&2
  exit 2
fi
ln -sfn "$SHARED_UI_DIR/node_modules" "$APP_NODE_MODULES"

export AVION_UI_APP_DIR="$APP_UI_DIR"
python3 "$SHARED_UI_DIR/merge-tauri-config.py" \
  "$SHARED_UI_DIR/src-tauri/tauri.base.conf.json" \
  "$TAURI_DIR/tauri.identity.json" \
  "$TAURI_DIR/tauri.conf.json"

cd "$APP_UI_DIR"
exec "$SHARED_UI_DIR/node_modules/.bin/tauri" "$@"

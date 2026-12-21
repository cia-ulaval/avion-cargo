#!/usr/bin/env bash
set -Eeuo pipefail

if [[ $# -lt 2 ]]; then
  echo "Usage: link-app-node-modules.sh REPOSITORY_ROOT APP_UI_DIRECTORY [APP_UI_DIRECTORY ...]" >&2
  exit 2
fi

ROOT="$(cd "$1" && pwd)"
shift
SHARED_NODE_MODULES="$ROOT/src/shared/ui/node_modules"

if [[ ! -d "$SHARED_NODE_MODULES" ]]; then
  echo "Shared UI dependencies are not installed: $SHARED_NODE_MODULES" >&2
  exit 2
fi

for APP_UI_RELATIVE in "$@"; do
  if [[ "$APP_UI_RELATIVE" == /* ]]; then
    echo "Application UI directory must be relative to the repository root: $APP_UI_RELATIVE" >&2
    exit 2
  fi

  APP_UI_DIR="$(cd "$ROOT/$APP_UI_RELATIVE" && pwd)"
  case "$APP_UI_DIR/" in
    "$ROOT"/*) ;;
    *)
      echo "Application UI directory resolves outside the repository: $APP_UI_RELATIVE" >&2
      exit 2
      ;;
  esac

  APP_NODE_MODULES="$APP_UI_DIR/node_modules"
  if [[ -e "$APP_NODE_MODULES" && ! -L "$APP_NODE_MODULES" ]]; then
    echo "Refusing to replace application-local node_modules: $APP_NODE_MODULES" >&2
    exit 2
  fi

  ln -sfn "$SHARED_NODE_MODULES" "$APP_NODE_MODULES"
done

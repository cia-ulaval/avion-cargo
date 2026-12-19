#!/usr/bin/env python3
"""Merge the shared Tauri defaults with one UI entrypoint's identity."""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any


def _merge(base: dict[str, Any], overrides: dict[str, Any]) -> dict[str, Any]:
    result = dict(base)
    for key, value in overrides.items():
        current = result.get(key)
        if isinstance(current, dict) and isinstance(value, dict):
            result[key] = _merge(current, value)
        else:
            result[key] = value
    return result


def main() -> int:
    if len(sys.argv) != 4:
        print(
            "usage: merge-tauri-config.py BASE_CONFIG IDENTITY_CONFIG OUTPUT_CONFIG",
            file=sys.stderr,
        )
        return 2

    base_path, identity_path, output_path = map(Path, sys.argv[1:])
    try:
        base = json.loads(base_path.read_text(encoding="utf-8"))
        identity = json.loads(identity_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        print(f"Unable to load Tauri configuration: {error}", file=sys.stderr)
        return 1

    if not isinstance(base, dict) or not isinstance(identity, dict):
        print("Tauri configuration files must contain JSON objects", file=sys.stderr)
        return 1

    merged = _merge(base, identity)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(merged, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

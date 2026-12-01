#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
if [[ -x .venv/bin/python ]]; then
  exec .venv/bin/python vora_position_manager.py
fi
exec python3 vora_position_manager.py

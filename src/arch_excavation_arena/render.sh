#!/usr/bin/env bash
# Render every layout to docs/ (needs a built workspace; no display needed).
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
exec python3 "$DIR/tools/render.py" "$@"

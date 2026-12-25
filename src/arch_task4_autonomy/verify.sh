#!/usr/bin/env bash
# Build the workspace and run every check. Exit code 0 only when all of them pass.
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
exec python3 "$DIR/tools/verify.py" "$@"

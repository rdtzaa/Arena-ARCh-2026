#!/usr/bin/env bash
# Generate the arena from config/arena.yaml, build the workspace and run every check.
# Exit code 0 only when all of them pass.  Options are passed on, e.g.  ./verify.sh --no-sim
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
exec python3 "$DIR/tools/verify.py" "$@"

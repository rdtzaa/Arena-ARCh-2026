#!/usr/bin/env bash
# Start Gazebo Classic 11 with the ARCh 2025 arena.  Extra args are passed to gazebo,
# e.g.  ./run_arena.sh -u   (start paused)
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /usr/share/gazebo/setup.sh
export GAZEBO_MODEL_PATH="$DIR/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
exec gazebo --verbose "$DIR/worlds/arch_arena.world" "$@"

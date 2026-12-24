#!/usr/bin/env bash
# Start Gazebo Harmonic with the ARCh 2025 arena, without ROS.  Extra args are passed to
# gz sim, e.g.  ./run_arena.sh -s   (server only, no window)
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GZ_SIM_RESOURCE_PATH="$DIR/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
exec gz sim --force-version 8 -r "$DIR/worlds/arch_arena.world" "$@"

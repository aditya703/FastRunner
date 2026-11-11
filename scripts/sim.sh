#!/usr/bin/env bash
# Run a FastRunner Gazebo world.
#
#   scripts/sim.sh <world> [--gui] [--iterations N] [extra gz args...]
#
#   <world>        path to an .sdf, or a file name inside worlds/
#   (default)      headless server, starts running immediately. This is what Claude uses.
#   --gui          server + GUI as separate processes (required on macOS). Close the GUI to stop.
#   --iterations N stop after N physics steps (headless batch runs / sweeps)
#
# Sets GZ_SIM_RESOURCE_PATH (models/, worlds/) and GZ_SIM_SYSTEM_PLUGIN_PATH (build/lib).
# Written for macOS's default bash 3.2.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
command -v gz >/dev/null 2>&1 || { echo "error: 'gz' not found. Is Gazebo (brew gz-jetty) installed and on PATH?" >&2; exit 1; }

export GZ_SIM_RESOURCE_PATH="$ROOT/models:$ROOT/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$ROOT/build/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"

WORLD="${1:-}"
if [[ -z "$WORLD" ]]; then
  echo "usage: scripts/sim.sh <world.sdf> [--gui] [--iterations N] [extra gz args]" >&2; exit 2
fi
shift
[[ -f "$WORLD" ]] || WORLD="$ROOT/worlds/$WORLD"
[[ -f "$WORLD" ]] || { echo "error: world not found: $WORLD" >&2; exit 2; }

GUI=0
ARGS=(-s -r -v 3)
while [[ $# -gt 0 ]]; do
  case "$1" in
    --gui) GUI=1; shift ;;
    --iterations) ARGS+=(--iterations "$2"); shift 2 ;;
    *) ARGS+=("$1"); shift ;;
  esac
done

mkdir -p "$ROOT/logs"
echo "[sim.sh] world=$WORLD gui=$GUI args=${ARGS[*]}"

if [[ $GUI -eq 1 ]]; then
  gz sim "${ARGS[@]}" "$WORLD" &
  SERVER_PID=$!
  trap 'kill "$SERVER_PID" 2>/dev/null || true' EXIT
  sleep 1
  gz sim -g
else
  gz sim "${ARGS[@]}" "$WORLD"
fi

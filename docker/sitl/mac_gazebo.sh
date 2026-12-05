#!/usr/bin/env bash
# Run only Gazebo on macOS. PX4/ROS run in the ARM64 Linux container.
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
export PX4_DIR="${PX4_DIR:-$root/.deps/PX4-Autopilot}"
export GZ_PARTITION="${GZ_PARTITION:-precision_landing}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
unset GZ_RELAY
export SIM_WORLD="${SIM_WORLD:-aruco_moving}"
export GZ_SIM_RESOURCE_PATH="$root/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
mkdir -p "$root/.run"
# These are stock Gazebo systems. PX4's Linux-only optical-flow and RTSP
# plugins aren't used by x500_mono_cam_down and cannot be loaded on macOS.
python3 - "$PX4_DIR/src/modules/simulation/gz_bridge/server.config" "$root/.run/mac-server.config" <<'PY'
import sys
import xml.etree.ElementTree as ET
config = ET.parse(sys.argv[1])
plugins = config.getroot().find('plugins')
for plugin in list(plugins):
    if not plugin.get('filename', '').startswith('gz-sim-'):
        plugins.remove(plugin)
config.write(sys.argv[2], encoding='utf-8', xml_declaration=True)
PY
export GZ_SIM_SERVER_CONFIG_PATH="$root/.run/mac-server.config"
python3 -u "$root/docker/sitl/discovery_tunnel.py" server > "$root/.run/discovery-mac.log" 2>&1 &
tunnel_pid=$!
cleanup() {
  kill -TERM "$tunnel_pid" 2>/dev/null || true
  wait "$tunnel_pid" 2>/dev/null || true
}
trap cleanup EXIT
gz sim -r -s -v 4 "$root/simulation/gz/worlds/$SIM_WORLD.sdf" "$@"

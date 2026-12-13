#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
image="${SITL_IMAGE:-pl-sitl:humble-harmonic-arm64}"
container="${SITL_CONTAINER:-precision-landing-sitl}"
px4="$root/.deps/PX4-Autopilot"
case "${1:-shell}" in
  image)
    exec docker build --platform linux/arm64 -t "$image" "$root/docker/sitl" ;;
  up)
    if docker container inspect "$container" >/dev/null 2>&1; then
      docker start "$container"
    else
      docker run -d --init --platform linux/arm64 --network host --name "$container" \
        --mount "type=bind,source=$root,target=$root" \
        --mount "type=volume,source=pl-sitl-build,target=$root/build" \
        --mount "type=volume,source=pl-sitl-install,target=$root/install" \
        --mount "type=volume,source=pl-sitl-colcon-log,target=$root/log" \
        --mount "type=volume,source=pl-sitl-px4-build,target=$px4/build" \
        -w "$root" -e PX4_DIR="$px4" -e GZ_PARTITION=precision_landing \
        -e ROS_DOMAIN_ID=42 -e GZ_IP=127.0.0.1 -e GZ_RELAY= \
        -e GZ_DISCOVERY_MSG_PORT=11317 -e GZ_DISCOVERY_SRV_PORT=11318 \
        -e EXTERNAL_GAZEBO=1 -e HEADLESS=1 "$image" sleep infinity
    fi ;;
  build)
    docker exec -e CMAKE_BUILD_PARALLEL_LEVEL="${SITL_BUILD_JOBS:-1}" \
      -e COLCON_PARALLEL_WORKERS=1 \
      "$container" bash -lc './scripts/setup.sh sim' ;;
  tunnel)
    exec docker exec -i "$container" python3 -u docker/sitl/discovery_tunnel.py client ;;
  run)
    shift
    cleanup() {
      docker exec "$container" pkill -TERM -f "^bash $root/scripts/run.sh( |$)" 2>/dev/null || true
      docker exec "$container" pkill -INT -f '^python3 -u docker/sitl/discovery_tunnel.py client$' 2>/dev/null || true
      wait "$tunnel_pid" 2>/dev/null || true
    }
    trap cleanup EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    docker exec -i "$container" python3 -u docker/sitl/discovery_tunnel.py client \
      > "$root/.run/discovery-docker.log" 2>&1 &
    tunnel_pid=$!
    worlds="$(docker exec "$container" gz service -s /gazebo/worlds \
      --reqtype gz.msgs.Empty --reptype gz.msgs.StringMsg_V --timeout 5000 --req '')"
    if [[ "$worlds" != *"data: \"${SIM_WORLD:-aruco_moving}\""* ]]; then
      echo 'Mac Gazebo is unreachable. Start mac_gazebo.sh and enable Docker Desktop host networking.' >&2
      echo "$worlds" >&2
      exit 1
    fi
    docker exec -i -e SIM_WORLD="${SIM_WORLD:-aruco_moving}" -e PX4_GZ_MODEL_POSE="${PX4_GZ_MODEL_POSE:-1.0,0,0.3}" \
      "$container" bash -lc 'export PX4_DDS_AGENT_IP=$(hostname -I | awk "{print \$1}"); exec ./scripts/run.sh enable_gazebo_viz:=false "$@"' bash "$@"
    ;;
  test)
    shift
    exec docker exec -i "$container" bash -lc 'source scripts/env.sh; exec python3 scripts/tests/test_flight.py "$@"' bash "$@" ;;
  shell)
    exec docker exec -it "$container" bash ;;
  stop)
    exec docker stop --timeout 15 "$container" ;;
  *) echo "Usage: $0 {image|up|build|tunnel|run|test|shell|stop}" >&2; exit 1 ;;
esac

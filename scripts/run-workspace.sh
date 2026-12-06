#!/usr/bin/env bash
# Use a bind mount when the Docker daemon can see this checkout.
set -euo pipefail
platform=$1
image=$2
mode=$3
shift 3

args=(--platform "$platform" --init --env TINI_KILL_PROCESS_GROUP=1)
if [[ $mode == test ]]; then
  args+=(--cap-add=NET_ADMIN)
else
  args+=(--name "$1")
fi

if docker run --rm --platform "$platform" \
  --mount "type=bind,source=$PWD,target=/ws,readonly" \
  "$image" test -f /ws/scripts/workspace-entry.sh 2>/dev/null; then
  exec docker run --rm "${args[@]}" -v "$PWD:/ws" "$image" scripts/workspace-entry.sh "$mode"
fi

echo "Docker cannot see $PWD. Copying the workspace into a disposable volume."
container=$(docker create "${args[@]}" -v /ws "$image" scripts/workspace-entry.sh "$mode")
finish() {
  local status=$?
  local result_status=0
  if [[ $(docker inspect --format '{{.State.Running}}' "$container") == true ]]; then
    # The host shell and attach client can receive Ctrl-C together. Allow ROS
    # to handle SIGINT before removing the container and its workspace.
    docker stop --signal SIGINT --time 15 "$container" >/dev/null || result_status=$?
  fi
  if [[ $mode == test ]]; then
    mkdir -p artifacts build log
    for dir in artifacts build log; do
      docker cp "$container:/ws/$dir/." "$dir" || result_status=$?
    done
  fi
  docker rm -fv "$container" >/dev/null || result_status=$?
  if (( status == 0 )); then
    status=$result_status
  fi
  exit "$status"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

tar --exclude=__pycache__ -cf - Makefile pyproject.toml scripts src tooling |
  docker cp - "$container:/ws"
docker start --attach "$container"

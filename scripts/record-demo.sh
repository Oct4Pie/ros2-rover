#!/usr/bin/env bash
set -euo pipefail
container=$1
destination=${2:-bags/rover-$(date -u +%Y%m%dT%H%M%SZ)}

# Docker can check if this container is using the copied workspace by its /ws mount.
mount_type=$(docker inspect --format '{{range .Mounts}}{{if eq .Destination "/ws"}}{{.Type}}{{end}}{{end}}' "$container")
if [[ $mount_type == bind ]]; then
  exec docker exec -it "$container" rover-entrypoint scripts/record-bag.sh "$destination"
fi

case $destination in
  /*) guest_destination=$destination ;;
  *) guest_destination=/ws/$destination ;;
esac
status=0
docker exec -it "$container" rover-entrypoint scripts/record-bag.sh "$guest_destination" || status=$?
if docker exec "$container" test -f "$guest_destination/metadata.yaml"; then
  mkdir -p "$destination"
  docker cp "$container:$guest_destination/." "$destination"
else
  echo "Recording did not produce metadata at $guest_destination" >&2
  exit 1
fi
exit "$status"

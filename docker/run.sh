#!/usr/bin/env bash
# Build the image and start the gazebo-lab container (Linux or WSL).
# An existing gazebo-lab container is only started, never replaced.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
name=gazebo-lab
image=amr-parking:jazzy

if docker container inspect "$name" >/dev/null 2>&1; then
  echo "Using the existing $name container. Its /opt/amr-parking is mounted from:"
  docker container inspect -f '{{range .Mounts}}{{if eq .Destination "/opt/amr-parking"}}{{.Source}}{{end}}{{end}}' "$name"
  docker start "$name" >/dev/null
else
  if [[ -z "${DISPLAY:-}" ]]; then echo "DISPLAY is not set, so windows cannot open." >&2; exit 1; fi
  docker build -t "$image" --build-arg UID="$(id -u)" --build-arg GID="$(id -g "$(id -un)")" "$root/docker"
  # --init cleans up finished child processes; ROS 2 needs more shared memory than Docker's 64 MB
  docker run -d --name "$name" --init --shm-size=1g \
    -e DISPLAY="$DISPLAY" \
    --mount type=bind,source=/tmp/.X11-unix,target=/tmp/.X11-unix \
    --mount type=bind,source="$root",target=/opt/amr-parking \
    "$image" >/dev/null
fi
echo "Ready. Enter it with:"
echo "  docker exec -it -w /opt/amr-parking $name bash"

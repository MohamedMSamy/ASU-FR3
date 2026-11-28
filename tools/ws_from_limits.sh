#!/usr/bin/env bash
# ws_from_limits.sh -- runs tools/ws_from_limits.py in the image (it needs mujoco); no stack needed. See: tools/ws_from_limits.sh check --help
#   tools/ws_from_limits.sh check          tools/ws_from_limits.sh fit [--write] [--fix z_min=0.035,...]
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
exec docker run --rm -u "$(id -u):$(id -g)" -v "$PWD":/w -w /w --entrypoint python3 "${ASU_FR3_IMAGE:-asu-fr3:0.1.0-dev}" /w/tools/ws_from_limits.py "$@"

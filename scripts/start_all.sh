#!/usr/bin/env bash
set -e
workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$workspace_dir/setup_humble.bash"

if [[ "${1:-}" == "--cli" ]]; then
    shift
    set -- panel:=false keyboard:=true start_overlay:=false "$@"
fi

exec ros2 launch bunker_tag_follower bringup.launch.py "config:=$workspace_dir/follow_config.yaml" "$@"

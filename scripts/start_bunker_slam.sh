#!/usr/bin/env bash
set -eo pipefail

usage() {
  echo "用法: $0 {house-map|house-nav|real-map|real-localize} [数据库路径] [mapping_sensor:=rgbd|rgbd_lidar] [其他 launch 参数]"
}

if [[ ${1:-} == --help || ${1:-} == -h ]]; then
  usage
  exit 0
fi

workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
case "${1:-}" in
  house-map|house-nav) default_domain=78 ;;
  real-map|real-localize) default_domain=79 ;;
  *)
    usage >&2
    exit 2
    ;;
esac
scene=${1%%-*}
mode=${1#*-}
shift

database=()
if (( $# )) && [[ $1 != *:=* ]]; then
  database=("database_path:=$1")
  shift
fi

source "$workspace_dir/setup_humble.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$default_domain}
exec ros2 launch "$workspace_dir/launch/bunker_slam.launch.py" \
  scene:="$scene" mode:="$mode" "${database[@]}" "$@"

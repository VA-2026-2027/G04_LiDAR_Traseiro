#!/bin/bash
cd "$(dirname "$0")"
GRAVACAO=${1:-/data/g00_velodyne_20261119_110805_teste}

limpar() {
  trap - INT TERM EXIT
  docker compose kill
  docker compose down --remove-orphans
}
trap limpar INT TERM EXIT

xhost +local:docker
docker compose run --rm --no-deps rviz \
  rviz2 -d /ws/rviz/RVIZ_VELODYNE_VA.rviz \
  --ros-args -p use_sim_time:=true &

docker compose run --rm --no-deps velodyne_driver \
  ros2 launch /ws/src/lidar_traseiro/launch/percecao.launch.py gravacao:=$GRAVACAO &

wait
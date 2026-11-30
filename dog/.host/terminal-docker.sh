#!/usr/bin/env bash
# Commands for the docker pane, run on the robot after SSH connects.

source ~/robotrio/setup.bash
to_docker
docker-compose run --rm robotrio_ros

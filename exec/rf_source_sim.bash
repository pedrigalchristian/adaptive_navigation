#!/bin/bash
#
# Launcher used by services/rf_source_sim.service: source ROS 2 Jazzy and the
# workspace, then start the rf_source node in the /sim namespace. Installed to /opt by
# scripts/build.sh.

# Variables
WORKSPACE_DIR=ros2_ws
REPO=adaptive_navigation
PACKAGE=rf_scalar_field
NODE=rf_source

# Source ROS environment
source /opt/ros/jazzy/setup.bash
source $HOME/$WORKSPACE_DIR/install/local_setup.sh

# Run the Node
ros2 run $PACKAGE $NODE --ros-args -r __ns:=/sim
#!/usr/bin/env bash

# Enable colored ROS console logs unless explicitly overridden.
export RCUTILS_COLORIZED_OUTPUT="${RCUTILS_COLORIZED_OUTPUT:-1}"
# Cyclone DDS is required for ROS 2 services to pass through zenoh-bridge-ros2dds.
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

export PENNAIR_MONOREPO_PATH="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)" # current dir of dev_env.sh
export PENNAIR_ROS_WS_PATH="${PENNAIR_MONOREPO_PATH}/ros_ws"
export PENNAIR_SAE_WS_PATH="${PENNAIR_ROS_WS_PATH}" # old name, kept so existing setups keep working
export PENNAIR_GZ_MODELS_PATH="${PENNAIR_MONOREPO_PATH}/gz-models"
export PENNAIR_PX4_PATH="${PENNAIR_MONOREPO_PATH}/PX4-Autopilot"
export PENNAIR_PAYLOAD_CONTROLLER_PATH="${PENNAIR_MONOREPO_PATH}/payload_controller"
export PENNAIR_DEPENDENCIES_PATH="${PENNAIR_MONOREPO_PATH}/Dependencies"

# Can access the executable by using $PENNAIR_XRCE_DDS_GEN_PATH/scripts/microxrceddsgen
export PENNAIR_XRCE_DDS_GEN_PATH="$PENNAIR_DEPENDENCIES_PATH/Micro-XRCE-DDS-Gen"
export PENNAIR_XRCE_DDS_CLIENT_PATH="$PENNAIR_DEPENDENCIES_PATH/Micro-XRCE-DDS-Client"
export PENNAIR_XRCE_DDS_MICROCDR_PATH="$PENNAIR_DEPENDENCIES_PATH/Micro-CDR"

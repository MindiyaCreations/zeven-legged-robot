#!/usr/bin/env bash
# Script to launch the Dog Robot in Gazebo Sim (Ubuntu 24.04 / gz sim)

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Add model path to Gazebo Sim resource search path
export GZ_SIM_RESOURCE_PATH="${SCRIPT_DIR}:${SCRIPT_DIR}/Dog Final URDF v4:${SCRIPT_DIR}/Dog Final URDF v3:${SCRIPT_DIR}/Dog Final URDF v2:${SCRIPT_DIR}/Dog Final URDF v1:${GZ_SIM_RESOURCE_PATH}"

echo "============================================="
echo "  Launching Dog Quadruped in Gazebo Sim      "
echo "============================================="
echo "GZ_SIM_RESOURCE_PATH: ${GZ_SIM_RESOURCE_PATH}"
echo "World: ${SCRIPT_DIR}/simulation_world.sdf"
echo ""

# Launch Gazebo Sim with the world
gz sim "${SCRIPT_DIR}/simulation_world.sdf" "$@"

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

# Start five-bar kinematic closure node in background
echo "Starting five-bar kinematic closure node (five_bar_ik.py)..."
python3 -u "${SCRIPT_DIR}/five_bar_ik.py" &
IK_PID=$!

# Ensure background node is terminated when simulation exits or on signal
cleanup() {
    echo ""
    echo "Stopping five-bar kinematic closure node (PID: ${IK_PID})..."
    kill "${IK_PID}" 2>/dev/null || true
    wait "${IK_PID}" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# Launch Gazebo Sim with the world
gz sim "${SCRIPT_DIR}/simulation_world.sdf" "$@"

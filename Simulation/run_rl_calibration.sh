#!/usr/bin/env bash
# run_rl_calibration.sh - Automated 30-Minute Reinforcement Learning Calibration
# Launches Gazebo Sim, kinematic closure, web dashboard, and 30-min NES RL tuner.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GZ_SIM_RESOURCE_PATH="${SCRIPT_DIR}:${SCRIPT_DIR}/Dog Final URDF v4:${SCRIPT_DIR}/Dog Final URDF v3:${SCRIPT_DIR}/Dog Final URDF v2:${SCRIPT_DIR}/Dog Final URDF v1:${GZ_SIM_RESOURCE_PATH}"

echo "========================================================================"
echo "  🐕 Quadruped RL Calibration (30 Minutes / NES Policy Optimization)   "
echo "  Web Monitor: http://localhost:8000                                    "
echo "  World:       ${SCRIPT_DIR}/simulation_world.sdf                      "
echo "========================================================================"

# Check if Gazebo Sim is already running
GZ_ALREADY_RUNNING=0
if pgrep -f "gz-sim-main.*simulation_world.sdf" >/dev/null 2>&1; then
    echo "✓ Detected running Gazebo Sim instance. Connecting to active world..."
    GZ_ALREADY_RUNNING=1
fi

IK_PID=""
GZ_PID=""

cleanup() {
    echo ""
    echo "Stopping background simulation services..."
    if [ -n "${IK_PID}" ]; then
        kill "${IK_PID}" 2>/dev/null || true
    fi
    if [ -n "${GZ_PID}" ]; then
        kill "${GZ_PID}" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

if [ "${GZ_ALREADY_RUNNING}" -eq 0 ]; then
    echo "Starting five-bar kinematic closure node (five_bar_ik.py)..."
    python3 -u "${SCRIPT_DIR}/five_bar_ik.py" &
    IK_PID=$!

    echo "Launching Gazebo Sim (Physics running with -r)..."
    gz sim "${SCRIPT_DIR}/simulation_world.sdf" -r &
    GZ_PID=$!

    echo "Waiting for Gazebo Sim to initialize (5s)..."
    sleep 5
fi

# Run the 30-minute NES RL calibration with live web monitor on port 8000
python3 -u "${SCRIPT_DIR}/rl_tuner.py" --duration-mins 30 --web --port 8000 "$@"

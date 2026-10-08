#!/usr/bin/env bash
# run_line_following.sh - Launch line-following controller with web dashboard
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "============================================="
echo "  Starting Line Following Controller + Web   "
echo "  Web Monitor: http://localhost:8000         "
echo "============================================="

python3 "${SCRIPT_DIR}/walk_robot.py" --action follow_line --web "$@"

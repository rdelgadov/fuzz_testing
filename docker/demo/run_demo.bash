#!/usr/bin/env bash
# Start a roscore, run the fuzzer on the example behavior, stop the roscore.
set -e
# shellcheck disable=SC1091
source /opt/ros/melodic/setup.bash
export ROS_PACKAGE_PATH="${FUZZ_DEMO_PKG:-/opt/fuzz_demo}:${ROS_PACKAGE_PATH}"
REPO_DIR="${FUZZ_REPO_DIR:-/opt/fuzz_testing}"
REPORT_DIR="${FUZZ_REPORT_DIR:-$(mktemp -d)}"

roscore >/dev/null 2>&1 &
ROSCORE_PID=$!
trap 'kill ${ROSCORE_PID} 2>/dev/null || true; wait ${ROSCORE_PID} 2>/dev/null || true' EXIT
for _ in $(seq 1 30); do
    rosparam list >/dev/null 2>&1 && break
    sleep 1
done

# test_fuzzing.py asks for the ROS package that holds configuration/config.json (Python 2 input()).
echo "'fuzz_demo'" | PYTHONPATH="${FUZZ_DEMO_PKG:-/opt/fuzz_demo}:${PYTHONPATH}" \
    python /opt/fuzz_demo_tools/run_demo.py "${REPO_DIR}" "${REPORT_DIR}"

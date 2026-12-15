#!/bin/bash
# Headless demo for ScazLab/human_robot_collaboration, IROS 2018 (HRC model set software).
# See docker/Dockerfile.iros2018.  Usage: run_demo_iros2018.bash [all|tests|perception|actions]
set -o pipefail
STEP=${1:-all}
source /home/ros/ros_ws/devel/setup.bash
PORT=$((11300 + ${ROS_DOMAIN_ID:-0}))
export ROS_MASTER_URI=http://localhost:$PORT
export ROS_HOSTNAME=localhost
WS=/home/ros/ros_ws
OUT=${OUT:-$(mktemp -d)}
mkdir -p "$OUT"
echo "[demo] outputs in $OUT"
ok_tests=skip; ok_perc=skip; ok_act=skip

start_core() {
    roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
    PID_CORE=$!
    for _ in $(seq 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
}
stop_core() { kill -INT "$PID_CORE" 2>/dev/null; wait "$PID_CORE" 2>/dev/null; }

run_tests() {
    echo "=== [demo] 1/3 catkin run_tests human_robot_collaboration_lib (as in .travis.yml) ==="
    cd $WS || return
    catkin build -j3 --no-status human_robot_collaboration_lib --catkin-make-args run_tests \
        > "$OUT/run_tests.log" 2>&1
    for f in build/human_robot_collaboration_lib/test_results/human_robot_collaboration_lib/*.xml; do
        python -c "import sys,xml.etree.ElementTree as E;s=E.parse(sys.argv[1]).getroot();print('  %-50s tests=%s failures=%s errors=%s'%(sys.argv[1].split('/')[-1],s.get('tests'),s.get('failures'),s.get('errors')))" "$f"
    done
    catkin_test_results build/human_robot_collaboration_lib | tee "$OUT/test_results.txt"
    grep -q "Summary: .* 0 errors, 0 failures" "$OUT/test_results.txt" && ok_tests=PASS || ok_tests=FAIL
}

run_perception() {
    echo "=== [demo] 2/3 perception: aruco_ros + hsv_detector on synthetic hand-camera images ==="
    start_core
    roslaunch /docker/launch/perception.launch > "$OUT/perception_nodes.log" 2>&1 &
    PID_L=$!
    sleep 3
    if python -u /docker/synthetic_camera.py "$OUT/perception.json"; then ok_perc=PASS; else ok_perc=FAIL; fi
    grep -E "Available objects|Area Threshold|ERROR|FATAL" "$OUT/perception_nodes.log" | cut -c1-200 | head -8
    kill -INT $PID_L 2>/dev/null; wait $PID_L 2>/dev/null
    stop_core
}

run_actions() {
    echo "=== [demo] 3/3 high-level actions: flatpack action provider, robot-less ==="
    start_core
    roslaunch /docker/launch/flatpack_norobot_notts.launch > "$OUT/provider.log" 2>&1 &
    PID_L=$!
    if timeout 200 python -u /docker/call_actions.py "$OUT/actions.json"; then ok_act=PASS; else ok_act=FAIL; fi
    grep -E "ERROR|FATAL" "$OUT/provider.log" | cut -c1-200 | head -5
    kill -INT $PID_L 2>/dev/null; wait $PID_L 2>/dev/null
    stop_core
}

case $STEP in
    tests) run_tests ;;
    perception) run_perception ;;
    actions) run_actions ;;
    all) run_tests; run_perception; run_actions ;;
    *) echo "usage: $0 [all|tests|perception|actions]"; exit 2 ;;
esac
echo "[demo] tests: $ok_tests  perception: $ok_perc  actions: $ok_act"
if [[ $ok_tests != FAIL && $ok_perc != FAIL && $ok_act != FAIL ]]; then
    echo "[demo] RESULT: PASS"; exit 0
else
    echo "[demo] RESULT: FAIL"; exit 1
fi

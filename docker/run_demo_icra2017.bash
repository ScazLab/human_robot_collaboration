#!/bin/bash
# Headless demo for ScazLab/human_robot_collaboration (ICRA 2017). See docker/Dockerfile.icra2017.
# Usage: run_demo_icra2017.bash [all|tests|policy|experiment]
set -o pipefail
STEP=${1:-all}
source /home/ros/ros_ws/devel/setup.bash
export PYTHONPATH=$PYTHONPATH:/docker/pystubs
export ROS_MASTER_URI=http://localhost:$((11300 + ${ROS_DOMAIN_ID:-0}))
export ROS_HOSTNAME=localhost
WS=/home/ros/ros_ws
OUT=${OUT:-/tmp/hrc_demo}
mkdir -p $OUT
ok_tests=skip; ok_policy=skip; ok_exp=skip

run_tests() {
    echo "=== [demo] 1/3 catkin run_tests human_robot_collaboration_lib (as in .travis.yml) ==="
    cd $WS
    catkin build -j3 --no-status human_robot_collaboration_lib --catkin-make-args run_tests \
        > $OUT/run_tests.log 2>&1
    for f in build/human_robot_collaboration_lib/test_results/human_robot_collaboration_lib/*.xml; do
        python -c "import sys,xml.etree.ElementTree as E;r=E.parse(sys.argv[1]).getroot();s=r if r.tag=='testsuite' else r;print('  %-60s tests=%s failures=%s errors=%s'%(sys.argv[1].split('/')[-1],s.get('tests'),s.get('failures'),s.get('errors')))" $f
    done
    catkin_test_results build/human_robot_collaboration_lib | tee $OUT/test_results.txt
    grep -q "Summary: .* 0 errors, 0 failures" $OUT/test_results.txt && ok_tests=PASS || ok_tests=FAIL
}

run_policy() {
    echo "=== [demo] 2/3 HTM -> POMDP -> policy (task-models + pomdp-solve) ==="
    mkdir -p $OUT/policy
    echo "--- upstream scripts/generate_pomdp (as shipped):"
    timeout 300 rosrun human_robot_collaboration generate_pomdp $OUT/policy 2>&1 | tail -4
    echo "--- docker/generate_policy.py (generate_pomdp without the unsupported no_answer=True):"
    if timeout 600 python /docker/generate_policy.py $OUT/policy; then
        python - $OUT/policy/policy.json <<'PY'
import json, sys
d = json.load(open(sys.argv[1]))
acts = sorted(set(d['actions']))
print('[policy] distinct actions used by the policy graph ({}):'.format(len(acts)))
for a in acts: print('    ' + a)
PY
        ok_policy=PASS
    else
        ok_policy=FAIL
    fi
}

run_experiment() {
    echo "=== [demo] 3/3 scripts/icra_experiment (interactive condition), robot-less + simulated human ==="
    [ -f $OUT/policy/policy.json ] || run_policy
    roscore -p $((11300 + ${ROS_DOMAIN_ID:-0})) > $OUT/roscore.log 2>&1 &
    PID_CORE=$!
    for i in $(seq 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
    roslaunch /docker/launch/flatpack_norobot.launch > $OUT/provider.log 2>&1 &
    PID_PROV=$!
    for i in $(seq 60); do rosservice list 2>/dev/null | grep -q /action_provider/service_right && break; sleep 1; done
    rosservice list | grep -E "action_provider|svox"
    python /docker/simulated_human.py $OUT/experiment.json &
    PID_HUMAN=$!
    sleep 2
    python -u /docker/patched/icra_experiment $OUT/policy sim_user > $OUT/icra_experiment.log 2>&1 &
    PID_EXP=$!
    for i in $(seq 400); do kill -0 $PID_HUMAN 2>/dev/null || break; kill -0 $PID_EXP 2>/dev/null || break; sleep 1; done
    kill -INT $PID_EXP 2>/dev/null; sleep 3; kill -9 $PID_EXP 2>/dev/null
    kill $PID_HUMAN 2>/dev/null
    echo "--- icra_experiment log (policy states/actions/observations):"
    grep -E "Current state|Taking action|Asking|Telling|Waiting|Observed|Error|error|Traceback" $OUT/icra_experiment.log \
        | sed -E 's/^\[INFO\] \[WallTime: [0-9.]+\] //' | head -150
    echo "--- action provider log (excerpt):"
    grep -E "Service request|Action|ERROR" $OUT/provider.log | head -40
    kill -INT $PID_PROV 2>/dev/null; sleep 3; kill $PID_CORE 2>/dev/null; wait 2>/dev/null
    if [ -f $OUT/experiment.json ]; then
        python -c "import json;d=json.load(open('$OUT/experiment.json'));print('[demo] experiment: completion time %.1f s, %d physical robot actions, %d questions, %d announcements' % (d['completion_time_s'], d['n_physical'], d['n_ask'], d['n_tell']))"
        ok_exp=PASS
    else
        ok_exp=FAIL
    fi
}

case $STEP in
    tests) run_tests ;;
    policy) run_policy ;;
    experiment) run_experiment ;;
    all) run_tests; run_policy; run_experiment ;;
esac
echo "[demo] tests: $ok_tests  policy: $ok_policy  experiment: $ok_exp"
if [[ $ok_tests != FAIL && $ok_policy != FAIL && $ok_exp != FAIL ]]; then
    echo "[demo] RESULT: PASS"; exit 0
else
    echo "[demo] RESULT: FAIL"; exit 1
fi

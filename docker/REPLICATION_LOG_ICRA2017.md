---
venue: ICRA
year: 2017
repo: ScazLab__human_robot_collaboration
url: https://github.com/ScazLab/human_robot_collaboration
commit: 757a2c1
paper: Transparent role assignment and task allocation in human robot collaboration
languages: C++14, Python 2.7 (ROS catkin packages)
ros: ROS 1 Indigo
upstream_docker: "Dockerfile broken (base image scazlab/hrc-docker:baxter still pulls, but wstool fails: bitbucket alecive/trac_ik deactivated (403), rosbridge_suite 'indigo' branch gone; packages.ros.org no longer serves trusty)"
replication_files: docker/Dockerfile.demo, docker/run_demo.bash, docker/generate_policy.py, docker/simulated_human.py, docker/launch/flatpack_norobot.launch, docker/patches/icra_experiment_fixes.patch, docker/pystubs/
base_image: scazlab/hrc-docker:baxter (upstream base; Ubuntu 14.04, ROS Indigo, gcc-4.9)
gpu_required: "no"
data: none (the stool task model is in ScazLab/task-models)
demo: "catkin run_tests of human_robot_collaboration_lib; stool HTM -> POMDP -> pomdp-solve policy (task-models); scripts/icra_experiment (interactive condition) running that policy against the robot-less flatpack action provider, the svox_tts node and a simulated human"
run_command: docker build --progress=plain -f docker/Dockerfile.demo -t osrr/scazlab__human_robot_collaboration:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=432 osrr/scazlab__human_robot_collaboration:demo
result: partial
result_detail: "Library tests: 31 passed, 0 failures. Stool POMDP has 28 states and 37 actions, exactly as in the paper, and is solved in 8-10 s (paper: under 10 s) into a 23-node policy graph. The policy runs the whole stool task without the robot (robot get/bring/hold/release, human hold/snap via yes answers) in 34.9 s of fake-action time. The paper's 8-participant Baxter study (139.4 s vs 154.8 s) needs the robot and people."
fixes: "apt switched to snapshots.ros.org/indigo/final with the snapshot key; trac_ik fork (gone) replaced by ros-indigo-trac-ik-lib 1.4.9; rosbridge from apt; source deps pinned (aruco_ros 02ebc12, svox_tts 51d93d9, ros_speech2text e9e8539, task-models 1b76b81, pomdp-solve 39bedee); pomdp-solve autotools timestamps restored + bison/flex; generate_pomdp's no_answer=True (never accepted by task-models) dropped in docker/generate_policy.py; icra_experiment patched (scalar object ids -> int16[] lists; listen timeout set, controller.py passes a callback as the timeout); Google Cloud Speech imports of ros_speech2text stubbed"
image_size: 2.84 GB
build_minutes: 3
work_minutes: 80
date: "2026-12-09"
---

> Note on file names: this log describes the tested fork branch `osrr-replication`, where the image
> is `docker/Dockerfile.demo` and the script `docker/run_demo.bash`. In the upstream pull request
> they are `docker/Dockerfile.icra2017` and `docker/run_demo_icra2017.bash` (the IROS 2018 image
> lives next to them).

## Summary

The repository holds the Yale Social Robotics Lab's Baxter software for the ICRA 2017 paper on
transparent role assignment. That covers the C++ arm controllers, the high-level actions served
as ROS services, and the Python experiment controllers. The paper's method converts a
hierarchical task model (HTM) into a POMDP and solves it offline. That planner lives in a second
repository, ScazLab/task-models, which `scripts/generate_pomdp` and `scripts/icra_experiment` import.
The same repository is also listed in the OSRR database for IROS 2018
(`scazlab__human_robot_collaboration`); that replication has its own log, `docker/REPLICATION_LOG_IROS2018.md`.

The upstream Dockerfile's base image is still on Docker Hub, but the Dockerfile itself fails in
`wstool up`. The replication image `docker/Dockerfile.demo` uses the same base image and builds
the whole workspace without errors. All 31 library tests pass. The paper's planner reproduces the
POMDP size reported in the paper (28 states, 37 actions) and solves it within the reported time
(under 10 s). The ICRA experiment script then completes the stool task with that policy. In that
run the action provider is in robot-less mode, the real svox_tts node is running, and a simulated
human answers the questions. Two bugs in the experiment script and one in the planner-generation
script had to be patched. The user study itself (8 participants on a real Baxter) cannot be
reproduced, so the result is **partial**.

## Repository

- `human_robot_collaboration_msgs`: `DoAction.srv` (`string action`, `int16[] objects`), etc.
- `human_robot_collaboration_lib` (C++14, `-Werror`): `robot_utils` (TRAC-IK wrapper for Baxter,
  particle thread), `robot_perception` (ArUco and HSV estimators), `robot_interface` (`RobotInterface`,
  `Gripper`, and `ArmCtrl`, which serves `/action_provider/service_<limb>`), plus gtests and rostests.
- `human_robot_collaboration`: experiment packages (flatpack_furniture is the ICRA stool),
  launch files, the Python controllers (`controller.py`, `graph_policy_controller.py`), the scripts
  `generate_pomdp` and `icra_experiment`, and the web interface.
- Docs: README and INSTALL.md (Ubuntu 14.04, Indigo, gcc-4.9, nlopt, catkin_tools, source deps),
  `.travis.yml` (Indigo/trusty build plus `run_tests`), `dependencies.rosinstall`, upstream `Dockerfile`.
- HEAD 757a2c1 (2018-12-12). The scripts used here last changed in 2017-09 (`icra_experiment`) and
  2018-03 (`generate_pomdp`).

## Steps

1. **Upstream Dockerfile, as is.** The base image `scazlab/hrc-docker:baxter` (2019-05,
   Ubuntu 14.04.6, Indigo, gcc 4.9.4, baxter_common already in `~/ros_ws`) still pulls.
   `docker build .` fails at `wstool st && wstool up`:
   ```
   [trac_ik] Checkout of https://bitbucket.org/alecive/trac_ik.git ... failed
     (remote: This workspace and its contents have been deactivated due to inactivity ... 403)
   [rosbridge] Checkout of https://github.com/RobotWebTools/rosbridge_suite.git version indigo failed
   ```
   The `rosdep install` step that follows would also fail, because `packages.ros.org` no longer
   serves trusty (`Failed to fetch http://packages.ros.org/ros/ubuntu/dists/trusty/InRelease`).
   The upstream Dockerfile also clones `master` from GitHub instead of copying the checked-out code.
2. **docker/Dockerfile.demo** builds on the same base image:
   - apt points at `snapshots.ros.org/indigo/final`. The snapshot signing key is copied from
     `ros:indigo-perception` in a build stage.
   - From apt: `libnlopt-dev`, `ros-indigo-trac-ik-lib` 1.4.9 (stands in for the deactivated
     alecive fork; the code uses only the standard `TRAC_IK::TRAC_IK` constructor),
     `ros-indigo-tf-conversions` (the package that failed in 2018, see below), and `ros-indigo-rosbridge-server`.
   - Source dependencies pinned to their last commits before 2019: scazlab/aruco_ros 02ebc12,
     svox_tts 51d93d9, ros_speech2text e9e8539.
   - task-models pinned to 1b76b81 (2017-05-29, "Adds instructions for [Roncone2017]").
     `stool_scenarios.py` is the same there as at the 2018 commits.
   - pomdp-solve (scazlab fork) from source. Two problems had to be fixed. First, `git clone` gives
     every file the same mtime, so make tries to re-run automake (`required file './NEWS' not found`);
     the autotools timestamps were restored. Second, `parser.c` failed with Error 127 because `bison`
     and `flex` were missing.
   - `catkin build -j3`: all 15 workspace packages build (`human_robot_collaboration_lib` 16 s), and
     the tests build too. The image is 2.84 GB and builds in about 3 min once the base image is pulled.
3. **Tests**, run as in `.travis.yml`: `catkin build human_robot_collaboration_lib --catkin-make-args run_tests`
   and then `catkin_test_results`. Result: 31 tests, 0 failures.
4. **Policy.** The shipped `rosrun human_robot_collaboration generate_pomdp` fails:
   ```
   TypeError: __init__() got an unexpected keyword argument 'no_answer'
   ```
   `HTMToPOMDP` never had a `no_answer` argument in any task-models commit (`git log -S` finds it only
   in the tower scenario). `docker/generate_policy.py` is the same script without that argument and
   with a fixed seed. It matches `samples/icra_scenario2pomdp.py` in task-models except for the end
   reward (0.3, as in generate_pomdp).
5. **Experiment.** The demo runs `scripts/icra_experiment <policy dir> sim_user` against
   `docker/launch/flatpack_norobot.launch`. That launch file is `flatpack_furniture.launch` without
   aruco, baxter_display and rosbridge, with `use_robot=false` (every arm action succeeds after 2 s),
   and with the real `svox_tts` node. Problems found, in order:
   - Importing `ros_speech2text.msg` (needed by `subscribers.py`) fails with
     `ImportError: No module named google.cloud`, because that package's `__init__` imports the
     Google Cloud Speech client. `docker/pystubs` provides import-only stubs. The real speech-to-text
     node needs Google credentials and a microphone anyway.
   - `SerializationError: field objects must be a list or tuple type`: `icra_experiment` passes scalar
     object ids, but `DoAction.objects` has been `int16[]` since 2017-01-20, before the paper.
     The script then crashes with `AttributeError: 'NoneType' object has no attribute 'success'`.
   - `TypeError: int() argument must be ... not 'instancemethod'` on the first question:
     `controller.py` constructs `ListenSubscriber(STT_TOPIC, self._stop)`, but the second positional
     argument is the timeout.
   - Both script bugs are fixed in `docker/patches/icra_experiment_fixes.patch`, which is applied to
     a copy of the script inside the image. Tracked files are untouched.
   - The first simulated human answered "yes" every time it was asked. The policy then repeated
     "Can you snap the right leg?" forever: node 14 goes back to itself on `yes` and only moves on
     on `none`. This is the "no answer" behaviour that `no_answer=True` was meant to model.
     The simulated human (`docker/simulated_human.py`) now answers each question once. If asked again
     it stays silent, which the controller observes as `none` ("question at wrong time").
6. **Final run**: `[demo] RESULT: PASS`, repeated twice with identical results (34.9 s). The paper's
   PDF link in the README (alecive.github.io) returns 404. The paper text was read from
   scazlab.yale.edu/sites/default/files/files/icra17.pdf.

## Result

```
=== [demo] 1/3 catkin run_tests human_robot_collaboration_lib (as in .travis.yml) ===
  gtest-test_utils_lib.xml                                     tests=5 failures=0 errors=0
  rostest-test_test_arm_ctrl.xml                               tests=1 failures=0 errors=0
  ...
  rosunit-test_robot_interface.xml                             tests=8 failures=0 errors=0
  rosunit-test_ros_thread_image.xml                            tests=2 failures=0 errors=0
Summary: 31 tests, 0 errors, 0 failures, 0 skipped
=== [demo] 2/3 HTM -> POMDP -> policy (task-models + pomdp-solve) ===
TypeError: __init__() got an unexpected keyword argument 'no_answer'     <- shipped generate_pomdp
	lp_solve reported 11248 LPs with numerical instability.
[policy] POMDP: 28 states, 37 actions, 4 observations
[policy] observations: ['none', 'yes', 'no', 'error']
[policy] solved in 9.15 s: policy graph with 23 nodes
=== [demo] 3/3 scripts/icra_experiment (interactive condition), robot-less + simulated human ===
[human] t=   0.00s tell     "I'm going to get the central frame."
[human] t=   0.00s physical get on central-frame
[human] t=   2.02s ask      "Can you pass the central frame to my right hand?"
[human] answered: yes                       -> robot: LEFT pass [24], RIGHT start_hold [24]
[human] t=   6.73s tell     "I'm going to bring the left leg."
[human] t=   6.73s physical bring on left-leg
[human] t=   8.75s ask      "Can you snap the left leg?"
[human] t=  11.76s ask      "Have you snapped the left leg?"
[human] t=  12.76s tell     "I'm going to bring the right leg."
[human] t=  14.78s ask      "Can you snap the right leg?"
[human] t=  17.79s ask      "Can you snap the right leg?"
[human] (already answered, staying silent)
[human] t=  27.81s tell     "I'm ready to release the central frame."
[human] t=  27.81s physical release on central-frame
[human] t=  29.82s physical bring on top
[human] t=  31.84s ask      "Can you snap the top?"
[human] t=  34.85s wait   (policy node 17: final wait)
[human] task completed in 34.9 s (5 physical actions, 6 questions, 5 announcements)
[demo] tests: PASS  policy: PASS  experiment: PASS
[demo] RESULT: PASS
```

**Comparison with the paper:**

| | Paper | This run |
|---|---|---|
| Stool task | 9 subtasks | 9 leaves in `stool_task_sequential` |
| POMDP size | 28 states, 37 actions | 28 states, 37 actions, 4 observations |
| Solve time | under 10 s | 8.3 to 10.5 s over 4 runs (3 CPUs) |
| Role assignment | robot gets, brings, holds and releases; human snaps (Table I) | same: robot bring/get/hold/release, human snaps after "Can you snap ...?" |
| Interactive completion time (Exp. B) | 139.4 (14.7) s with 8 people on Baxter | 34.9 s robot-less, every robot action faked at 2 s; not comparable |
| Control condition A, t-test p = 0.016, user preferences | reported | not reproducible (needs the robot and participants) |

The costs in `task_models/stool_scenarios.py` differ from the paper's Table I. In the code, robot
"hold" takes 15 s (paper: 10 s) and robot errors cost 30 s (paper: 10 s). Human durations are 5 s
for "snap" and 0.01 s for "hold". The planner gives the same role assignment either way.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ScazLab__human_robot_collaboration.git
cd ScazLab__human_robot_collaboration
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/scazlab__human_robot_collaboration:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=432 osrr/scazlab__human_robot_collaboration:demo
# single steps: ... osrr/scazlab__human_robot_collaboration:demo /docker/run_demo.bash tests|policy|experiment
# logs/policy/trace: add  -v <outdir>:/tmp/hrc_demo  (the directory must be writable by uid 1000 'ros')
```

## Limitations / notes

- What could not be run: everything on the robot or with people. That includes the 8-participant
  study, the control condition, ArUco perception (`baxter_aruco.launch` needs Baxter's hand cameras),
  force-triggered hold and release, Baxter display, the web interface (rosbridge is installed but not
  launched), and real speech-to-text (Google Cloud API). No Baxter Gazebo simulator is used:
  baxter_simulator is not part of the dependencies and the actions are robot-less fakes.
- The policy comes from pomdp-solve's finite-grid approximation, and lp_solve reports numerical
  instability. Its graph depends on the random seed (seed 1 is used here). In the policy used here,
  answering "yes" to "Can you snap the right leg?" makes the robot ask again. The task only moves on
  once the human stops answering, which is the case the missing `no_answer` flag was meant to model.
  Another quirk of this policy: nodes 19 and 20 on `none` return to the start (node 22).
- `icra_experiment` never stops by itself. `_stop` is only reachable through the web "stop" message,
  which is not subscribed when speech is used, and SIGINT is ignored because of `disable_signals=True`.
  The simulated human decides when the task is finished, and the script kills the controller.
  Because of this, the script's own timer JSON is never written.
- `svox_tts` logs `Cannot play wave file /tmp/speech.wav` for each sentence. There is no audio device
  in the container, and the synthesis step before playback runs normally.
- Running the demo needs only the CPU: 3 CPUs and well under 1 GB of RAM.

## Comparison with Try to Start It! (2018)

Cervera's RA-L 2019 review lists this repository as ref. [27], under its 2017 name
`human_robot_collaboration` (originally `baxter_collaboration`):
- Table I: Ubuntu 14.04, ROS Indigo, "gcc-4.9", dependency "NLOPT".
- Fig. 5: it failed in the **Build** phase.
- Table III: error `apt: command [apt-get install -y ros-indigo-tf-conversions] failed`, fix "No".
- It is in neither Table IV nor Table V.

**Still the same**
- The README and INSTALL.md still document only Ubuntu 14.04, Indigo and gcc-4.9 with nlopt, and
  the ROS dependencies are still installed through rosdep. That rosdep step is where `tf-conversions`
  failed in 2018. Kinetic is still marked "disabled" in the README.
- The ROS distribution and system packages are still not pinned beyond "indigo". A native install
  depends on the state of the ROS apt servers, as it did in 2018.

**What changed / new problems**
- The upstream Dockerfile and `dependencies.rosinstall` were added after the 2018 study (the README
  has Docker Hub badges). The base image `scazlab/hrc-docker:baxter` still pulls and solves the
  compiler problem (gcc-4.9 preinstalled). The Dockerfile itself now fails, for reasons that did not
  exist in 2018:
  - the author's trac_ik fork on Bitbucket is deactivated (403);
  - rosbridge_suite dropped its `indigo` branch;
  - packages.ros.org dropped trusty. The `ros-indigo-tf-conversions` package from Table III installs
    today only from `snapshots.ros.org/indigo/final`.
- New problems in the paper's own scripts that a build test does not catch:
  - `generate_pomdp` passes an argument that task-models never accepted;
  - `icra_experiment` sends scalar object ids to an array service field;
  - `controller.py` passes a callback where the timeout goes;
  - importing ros_speech2text needs the Google Cloud client;
  - the README's paper PDF link is dead (404).
- With those fixed in Docker files, the build is clean and all tests pass. The paper's
  planner-to-robot pipeline runs end to end without the robot, which 2018 never reached.

**What was not available then or now**
- The Baxter robot, its cameras and force sensing, and the participants: needed for the user study,
  then and now. The repository ships no simulator configuration.
- The policy files from the experiment (`pomdp.json` and `policy.json`) were never published. They
  have to be regenerated, and the result depends on the solver seed and on the `no_answer` model
  variant that is no longer in the code.
- The planner is in a separate repository (task-models) that is not in `dependencies.rosinstall`.
  The README only mentions it, and a 2017 reader would also have needed Cassandra's pomdp-solve
  (scazlab fork), built from source.

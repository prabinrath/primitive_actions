---
venue: IROS
year: 2026
repo: prabinrath__primitive_actions
url: https://github.com/prabinrath/primitive_actions
commit: 5f384ef
paper: "StageCraft: Execution Aware Mitigation of Distractor and Obstruction Failures in VLA Models"
languages: Python, CMake (ROS 2 action definitions)
ros: ROS 2 Humble
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/mock_fr3.py, docker/demo_check.py
base_image: ros:humble-ros-base-jammy
gpu_required: "no"
data: none
demo: upstream cartesian_path_action_server + primitive_action_planner driving a kinematic mock FR3 arm/gripper; upstream test_cartesian_circle and test_primitive_actions clients, EE pose checked by FK
run_command: docker build -t osrr/prabinrath__primitive_actions:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=66 osrr/prabinrath__primitive_actions:demo
result: partial
result_detail: "Mock FR3: 5 cm circle tracked with 0.06 mm max radial error; pick/place goals reached at gripper command within 0.16/0.11 mm (open loop) and 4.2 mm (closed loop, 5 mm threshold), gripper open-close-open, carry height 0.300 m; RESULT: PASS in both modes. No real robot, no VLA/VLM part, no paper numbers compared"
fixes: placo 0.13 needs numpy>=2 (cmeel-boost 1.90) so numpy 2.2.6 + scipy 1.15.3 from pip; placo installed --no-deps to skip viser (pip 22 backtracking); kinematic mock arm + Grasp server replaces franka_ros2 hardware
image_size: 1.29 GB
build_minutes: 5
work_minutes: 45
date: "2026-12-17"
---

## Summary

`primitive_actions` is the robot-side execution layer of StageCraft: a ROS 2 Humble package with a
Cartesian path-following action server (placo IK, open- or closed-loop) and top-down Pick/Place
action servers for a Franka FR3. The repository does not contain the VLA/VLM failure-detection and
mitigation part of the paper, nor any experiment data. It built cleanly on ROS 2 Humble in Docker
(CPU only). Because no robot is available, a kinematic mock (`docker/mock_fr3.py`) stands in for the
FR3 joint trajectory controller and the `franka_gripper/grasp` action. The upstream example clients
ran to completion in both execution modes, and the end-effector poses measured by FK matched the
commanded targets. Result: `partial`. The code path the paper uses runs, but only against an ideal
mock. The paper's real-robot success rates cannot be reproduced from this repository.

## Repository

- `action/` (CartesianPathFollow, Pick, Place), `primitive_actions/*.py` (6 nodes/clients),
  `launch/` (real-robot bringup through franka_ros2, ros2_control and spacenav), `urdf/` (FR3 kinematics),
  `config/` (ros2_control controllers). No Dockerfile, no tests, no data.
- The paper (StageCraft) also needs a VLA policy and a VLM planner, which are not in this repo.

## Steps

1. Read the package. Runtime deps: rclpy, franka_msgs (Grasp, Move), control_msgs,
   controller_manager_msgs, placo, scipy. The real-robot launch needs franka_ros2 hardware
   (`franka_bringup`, `franka_gripper`, an FCI IP) and a spacemouse.
2. `ros-humble-franka-msgs` 1.0.0 is in the ROS apt repo, so franka_ros2 does not have to be built from source.
3. First build with `pip install "numpy<2" "scipy<1.14" placo==0.13.0`: pip 22 (jammy) backtracked
   through every viser release (placo's visualisation dependency) for more than 5 minutes. I stopped it.
4. I installed placo `--no-deps` with its core deps pinned. That failed:
   `numpy.distutils.system_info.NotFoundError: No BLAS/LAPACK libraries found` (pip fell back to building
   scipy 1.6 from source). Cause: `cmeel-boost 1.90.0` (required by eigenpy 3.13 / libcoal 3.0.3)
   requires `numpy>=2.0`. Fix: numpy 2.2.6 + scipy 1.15.3 from pip. The ROS Humble message
   modules (built against numpy 1.21) still imported and worked.
5. colcon build (`--parallel-workers 3`, `MAKEFLAGS=-j3`): `primitive_actions` finished in 7.7 s.
6. Wrote `docker/mock_fr3.py`. It publishes `/joint_states` at 200 Hz from the neutral posture and
   executes `JointTrajectory` messages on `/fr3_arm_controller/joint_trajectory` with time-interpolated
   ideal tracking. It also serves `/franka_gripper/grasp` and reports gripper commands on a topic.
   `docker/run_demo.sh` starts the mock, the upstream `cartesian_path_action_server` and
   `primitive_action_planner` (parameters copied from `launch/primitive_actions.launch.py`), then
   `docker/demo_check.py`. That script runs the upstream `test_cartesian_circle` and
   `test_primitive_actions` clients as subprocesses while recording the EE pose (placo FK on the
   package URDF), and then checks the results.
7. First run: all motions were correct, but the demo reported FAIL. My height check was wrong: it
   included the 0.488 m start pose, so I restricted it to the carry phase. The checker also aborted
   at exit (`terminate called without an active exception`); fixed by joining the executor thread.
   Re-ran with open loop (the launch default) and closed loop (`DEMO_OPEN_LOOP=false`). Both PASS.
8. All runs: `--cpus=3`, `-e NVIDIA_VISIBLE_DEVICES=void`, `ROS_DOMAIN_ID=66`, non-root user `demo`.

## Result

Open loop (default):
```
[demo] circle: radius 50 mm, radial error max 0.06 mm mean 0.02 mm, span x 100.0 z 100.0 mm, orientation drift 0.00 deg, end-start 0.87 mm -> OK
  ... Pick SUCCESS: Pick completed successfully.
  ... Place SUCCESS: Place completed successfully.
  ... Pick-and-place sequence complete.
[demo] pick: EE at gripper command [0.4, -0.1999, 0.0501], target [0.4, -0.2, 0.05], pos err 0.16 mm, orientation err 0.01 deg
[demo] place: EE at gripper command [0.3999, 0.2, 0.0501], target [0.4, 0.2, 0.05], pos err 0.11 mm, orientation err 0.01 deg
[demo] gripper sequence ['open', 'close', 'open'], max EE z while carrying 0.3001 m (approach height 0.3 m)
[demo] RESULT: PASS
```
Closed loop (`-e DEMO_OPEN_LOOP=false`; the circle client always requests open loop):
```
[demo] pick: EE at gripper command [0.4, -0.1999, 0.0542], target [0.4, -0.2, 0.05], pos err 4.24 mm, orientation err 0.00 deg
[demo] place: EE at gripper command [0.4, 0.2, 0.0543], target [0.4, 0.2, 0.05], pos err 4.25 mm, orientation err 0.00 deg
[demo] gripper sequence ['open', 'close', 'open'], max EE z while carrying 0.3000 m (approach height 0.3 m)
[demo] RESULT: PASS
```
The ~4.2 mm closed-loop error matches the server's 5 mm `position_threshold`: each waypoint counts
as reached once the EE is inside it. Each demo run takes about 30 s on CPU.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/prabinrath__primitive_actions.git
cd prabinrath__primitive_actions
docker build -t osrr/prabinrath__primitive_actions:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=66 osrr/prabinrath__primitive_actions:demo
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=66 -e DEMO_OPEN_LOOP=false osrr/prabinrath__primitive_actions:demo
```

## Limitations / notes

- The robot is an ideal kinematic mock (perfect tracking, no dynamics, no contact, no object). The
  run validates the IK/trajectory/primitive logic and the ROS interfaces, not real-robot behaviour.
- `franka_move_to_start`, `franka_error_recovery`, and the franka/ros2_control/spacenav launch files
  need the real FR3 (libfranka/FCI) and were not run.
- StageCraft's VLA policy and VLM-based failure mitigation are not in this repository, so none of
  the paper's success-rate results can be compared.
- placo 0.13 forces numpy 2 next to ROS Humble's numpy-1 build. It worked for every message type
  used here, but it is not an officially supported combination.

## Reviewer note (2026-12-17)

Checked in the source and the logs:
- The repo contains only the ROS 2 execution layer: Cartesian path and Pick/Place action servers, launch files, a kinematics URDF and two test clients. StageCraft's VLA/VLM part is absent.
- cartesian_path_action_server.py:49 declares `position_threshold` 0.005, which matches the ~4.2 mm closed-loop error.
- placo is used for forward kinematics (test_cartesian_circle.py:29 and :71).
- run_ol_true.log and run_ol_false.log both show a circle radial error of at most 0.06 mm and `[demo] RESULT: PASS`.
- Only untracked files were added to the repo.

The result stays partial: the robot is an ideal mock joint follower, no real FR3 was used, and none of the paper's numbers could be compared.

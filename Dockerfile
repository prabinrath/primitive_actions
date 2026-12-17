# primitive_actions (StageCraft, IROS 2026) -- ROS 2 Humble pick/place primitives
# for a Franka FR3, built and exercised headless against a kinematic mock robot.
#
# Build (from the repository root):
#   docker build -t osrr/prabinrath__primitive_actions:demo .
#
# Run the headless demo (mock FR3 arm + gripper, upstream cartesian_path_action_server
# and primitive_action_planner, upstream test_primitive_actions pick-and-place client,
# then docker/demo_check.py which measures the end-effector tracking with FK):
#   docker run --rm --cpus=3 -e ROS_DOMAIN_ID=66 osrr/prabinrath__primitive_actions:demo
# It ends with "[demo] RESULT: PASS" or "[demo] RESULT: FAIL".
#
# Options (environment variables):
#   DEMO_OPEN_LOOP=true|false   open-loop (precomputed, default) or closed-loop IK execution
#   DEMO_OUT=/some/dir          where logs and demo_summary.json are written (default: a temp dir)
#
# On the real robot (not part of this image) the upstream launch file is used instead:
#   ros2 launch primitive_actions primitive_actions.launch.py robot_ip:=<fci-ip>
# which additionally needs franka_ros2 (franka_bringup, franka_gripper), ros2_control and spacenav.

FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    MAKEFLAGS=-j3

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip python3-colcon-common-extensions \
        ros-humble-franka-msgs ros-humble-control-msgs \
        ros-humble-controller-manager-msgs \
    && rm -rf /var/lib/apt/lists/*

# placo (IK / FK) is not packaged for apt. placo 0.13 needs cmeel-boost 1.90, which needs
# numpy>=2, so numpy 2 + a matching scipy are installed from pip next to the jammy packages.
# placo's optional visualisation deps (viser, pycollada, ischedule) are skipped: pip 22 on
# jammy backtracks endlessly through viser releases, and they are not used here.
RUN python3 -m pip install "numpy==2.2.6" "scipy==1.15.3" \
        "cmeel-boost==1.90.0" "eigenpy==3.13.0" "libcoal==3.0.3" \
        rhoban-cmeel-jsoncpp "cmeel-tinyxml2==11.0.0" \
    && python3 -m pip install --no-deps "placo==0.13.0" \
    && python3 -c "import placo, numpy, scipy; print('placo ok, numpy', numpy.__version__, 'scipy', scipy.__version__)"

COPY . /ws/src/primitive_actions
WORKDIR /ws
RUN . /opt/ros/humble/setup.sh \
    && colcon build --parallel-workers 3 --event-handlers console_direct+ \
    && chmod +x /ws/src/primitive_actions/docker/*.sh

RUN useradd -m -u 1000 demo
USER demo
ENV ROS_LOG_DIR=/home/demo/.ros/log

CMD ["/ws/src/primitive_actions/docker/run_demo.sh"]

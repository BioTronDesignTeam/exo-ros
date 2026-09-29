# syntax=docker/dockerfile:1
#
# ROS 2 Jazzy environment for exo-ros. No local ROS install needed.
#
#   docker compose up --build        # build + launch bringup (see README)
#
# Stages:
#   deps    - ROS Jazzy + every system/ROS dependency of the packages in src/
#             (used by the VS Code dev container, which mounts the source)
#   runtime - deps + the built workspace in /ws (used by docker compose)
#
# mujoco_ros2_control is not built here: nothing in bringup uses it yet and it
# is the slowest package to build. See README "Building with MuJoCo".

ARG ROS_DISTRO=jazzy
FROM osrf/ros:${ROS_DISTRO}-desktop-full AS deps

ENV DEBIAN_FRONTEND=noninteractive \
    LIBGL_ALWAYS_SOFTWARE=1

# Only package.xml files are copied first, so the (slow) dependency install
# layer is cached until a dependency actually changes.
COPY src/exo_description/package.xml /tmp/deps/src/exo_description/package.xml
COPY src/bringup_robot/package.xml   /tmp/deps/src/bringup_robot/package.xml
COPY src/exo_controller/package.xml  /tmp/deps/src/exo_controller/package.xml
COPY src/exo_msgs/package.xml        /tmp/deps/src/exo_msgs/package.xml
COPY src/input_mapper/package.xml    /tmp/deps/src/input_mapper/package.xml
COPY src/ps_ros2_common/package.xml  /tmp/deps/src/ps_ros2_common/package.xml
COPY src/state_estimator/package.xml /tmp/deps/src/state_estimator/package.xml

RUN apt-get update \
 && rosdep update --rosdistro ${ROS_DISTRO} \
 && rosdep install --from-paths /tmp/deps/src --ignore-src -y --rosdistro ${ROS_DISTRO} \
 && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-joy \
      ros-${ROS_DISTRO}-foxglove-bridge \
      python3-colcon-common-extensions \
 && rm -rf /var/lib/apt/lists/* /tmp/deps

# Source ROS (and the workspace, once built) in every interactive shell,
# for root and for the 'ubuntu' user the dev container uses.
RUN printf '%s\n' \
      "source /opt/ros/${ROS_DISTRO}/setup.bash" \
      '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' \
      >> /etc/bash.bashrc

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]

WORKDIR /ws
CMD ["bash"]

FROM deps AS runtime

COPY src /ws/src
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
 && colcon build --packages-skip mujoco_ros2_control \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

CMD ["ros2", "launch", "bringup_robot", "bringup.launch.py"]

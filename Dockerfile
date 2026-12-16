# syntax=docker/dockerfile:1
#
# ROS 2 Jazzy environment for exo-ros. No local ROS install needed.
#
#   docker compose up --build        # build + launch bringup (see README)
#
# Stages:
#   deps    - ROS Jazzy + every system/ROS dependency of the packages in src/,
#             the policy runtime and (WITH_SIM=1) the sim and exo-RL-mujoco
#             (used by the VS Code dev container, which mounts the source)
#   runtime - deps + the built workspace in /ws (used by docker compose)
#
# Build args:
#   BASE_IMAGE   osrf/ros:jazzy-desktop-full (amd64, RViz); the Jetson uses ros:jazzy-ros-base
#   WITH_SIM     1: add the MuJoCo sim packages (the Jetson leaves them out)
#   ML_REPO_URL, ML_REPO_REF  exo-RL-mujoco, cloned to /opt (exo_policy needs its deploy/ code)
#   ROSDEP_SKIP  rosdep keys not to install (the Jetson skips rviz2)
#
# mujoco_ros2_control is not built here: nothing in bringup uses it yet and it
# is the slowest package to build. See README "Building with MuJoCo".

ARG BASE_IMAGE=osrf/ros:jazzy-desktop-full
FROM ${BASE_IMAGE} AS deps

ARG ROS_DISTRO=jazzy
ARG WITH_SIM=1
ARG ROSDEP_SKIP=""
ARG ML_REPO_URL=https://github.com/BioTronDesignTeam/exo-RL-mujoco.git
ARG ML_REPO_REF=main

ENV DEBIAN_FRONTEND=noninteractive \
    LIBGL_ALWAYS_SOFTWARE=1 \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_NO_CACHE_DIR=1

# Only package.xml files are copied first, so the (slow) dependency install
# layer is cached until a dependency actually changes.
COPY src/exo_description/package.xml /tmp/deps/src/exo_description/package.xml
COPY src/bringup_robot/package.xml   /tmp/deps/src/bringup_robot/package.xml
COPY src/exo_controller/package.xml  /tmp/deps/src/exo_controller/package.xml
COPY src/exo_msgs/package.xml        /tmp/deps/src/exo_msgs/package.xml
COPY src/exo_operator/package.xml    /tmp/deps/src/exo_operator/package.xml
COPY src/exo_sim/package.xml         /tmp/deps/src/exo_sim/package.xml
COPY src/exo_policy/package.xml      /tmp/deps/src/exo_policy/package.xml

RUN apt-get update \
 && rosdep update --rosdistro ${ROS_DISTRO} \
 && rosdep install --from-paths /tmp/deps/src --ignore-src -y --rosdistro ${ROS_DISTRO} \
      ${ROSDEP_SKIP:+--skip-keys "${ROSDEP_SKIP}"} \
 && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-foxglove-bridge \
      python3-colcon-common-extensions \
      python3-pip git \
 && rm -rf /var/lib/apt/lists/* /tmp/deps

# Python packages pip installs next to ROS's. numpy stays at Ubuntu's 1.26:
# ROS's own Python modules are built against it.
COPY docker/requirements-policy.txt docker/requirements-sim.txt /tmp/req/
RUN echo "numpy<2" > /tmp/req/constraints.txt \
 && pip install -c /tmp/req/constraints.txt -r /tmp/req/requirements-policy.txt \
 && if [ "${WITH_SIM}" = "1" ]; then \
      pip install -c /tmp/req/constraints.txt -r /tmp/req/requirements-sim.txt; \
    fi \
 && rm -rf /tmp/req \
 && git clone --depth 1 --branch "${ML_REPO_REF}" "${ML_REPO_URL}" /opt/exo-RL-mujoco

# Default ml_repo for bringup. Mount your own clone over it to use your trained policies.
ENV EXO_ML_REPO=/opt/exo-RL-mujoco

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

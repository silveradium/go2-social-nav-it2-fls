# ROS 2 Humble + Gazebo Classic 11 development image
# Base is pinned by tag; capture the digest with:  docker image inspect osrf/ros:humble-desktop
FROM osrf/ros:humble-desktop

# ---- Build-time arguments -------------------------------------------------
ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000
ARG RENDER_GID=992
ARG VIDEO_GID=44

ENV DEBIAN_FRONTEND=noninteractive

# ###########################################################################
# DEPENDENCIES FIRST.
# Everything below up to the "SOURCE BUILDS" banner is pure dependency
# installation (apt + pip + vendored data) — the stable, expensive-to-download
# part of the image. Placed before any git clone / colcon build so that
# editing a build step never invalidates these layers.
# ###########################################################################

# ---- apt (1/2): base ROS 2 + Gazebo Classic + build tooling ----------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-gazebo-ros-pkgs \
        ros-humble-gazebo-ros2-control \
        ros-humble-teleop-twist-keyboard \
        ros-humble-xacro \
        ros-humble-tf2-tools \
        ros-humble-tf2-ros \
        python3-colcon-common-extensions \
        build-essential \
        cmake \
        git \
        nano \
        mesa-utils \
        sudo \
    && rm -rf /var/lib/apt/lists/*

# ---- Non-root user ---------------------------------------------------------
RUN groupadd --gid ${USER_GID} ${USERNAME} \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} \
    && (getent group ${RENDER_GID} || groupadd --gid ${RENDER_GID} hostrender) \
    && (getent group ${VIDEO_GID}  || groupadd --gid ${VIDEO_GID}  hostvideo) \
    && usermod -aG ${RENDER_GID},${VIDEO_GID} ${USERNAME} \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME}

# ---- apt (2/2): all remaining ROS / system dependencies --------------------
#   HuNavSim: behaviortree_cpp, nav2 bt/msgs/util, tf-transformations,
#     filters, gazebo-plugins, pandas, eigen.
#   Nav2 baselines (DWA/TEB): navigation2 + nav2_bringup.
#   TEB build deps: libg2o, SuiteSparse, OpenCV, cv_bridge.
#   Go2 lidar: velodyne-simulator.
#   FLS: python3-pip (for scikit-fuzzy).
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-behaviortree-cpp \
        ros-humble-nav2-behavior-tree \
        ros-humble-nav2-msgs \
        ros-humble-nav2-util \
        ros-humble-tf-transformations \
        ros-humble-filters \
        ros-humble-gazebo-plugins \
        python3-pandas \
        libeigen3-dev \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
        ros-humble-libg2o \
        libsuitesparse-dev \
        libopencv-dev \
        ros-humble-cv-bridge \
        ros-humble-velodyne-simulator \
        python3-pip \
    && rm -rf /var/lib/apt/lists/*

# ---- pip: FLS Python runtime deps ------------------------------------------
# scikit-fuzzy is the standard Type-1 FLS library; pulls scipy + networkx.
# numpy<2 is pinned: the apt scipy/pandas above were compiled against NumPy 1.x
# and NumPy 2.x breaks their C extensions (ABI mismatch).
RUN pip3 install --no-cache-dir \
        "numpy<2" \
        networkx \
        scikit-fuzzy

# ---- Vendored Gazebo models (cafe world data; stable) ----------------------
RUN git clone --depth 1 --filter=blob:none --sparse \
        https://github.com/osrf/gazebo_models.git /opt/gazebo_models \
    && cd /opt/gazebo_models \
    && git sparse-checkout set cafe cafe_table ground_plane sun \
    && rm -rf /opt/gazebo_models/.git
ENV GAZEBO_MODEL_PATH=/opt/gazebo_models

# ###########################################################################
# SOURCE BUILDS.
# ###########################################################################

# ---- lightsfm (Social Force Model library, make-installed system-wide) -----
ARG LIGHTSFM_COMMIT=b30327cca189af2fb90443a5d0040cceb46d7195
RUN git clone https://github.com/robotics-upo/lightsfm.git /tmp/lightsfm \
    && cd /tmp/lightsfm && git checkout ${LIGHTSFM_COMMIT} \
    && make && make install \
    && rm -rf /tmp/lightsfm

# ---- HuNavSim packages prebuilt into an image overlay (/opt/hunav_ws) ------
ARG PEOPLE_COMMIT=0ae47f6e0208cedd84d19d066743fdc1d05fcafa
ARG HUNAV_SIM_COMMIT=8ecd594d57e921ce735d330782a008b7850672c5
ARG HUNAV_GAZEBO_WRAPPER_COMMIT=70b11896a105cb77d7faad9a9d518d92bafd8076
RUN mkdir -p /opt/hunav_ws/src && cd /opt/hunav_ws/src \
    && git clone -b ros2 https://github.com/wg-perception/people.git \
       && git -C people checkout ${PEOPLE_COMMIT} \
    && git clone -b v2.0 https://github.com/robotics-upo/hunav_sim.git \
       && git -C hunav_sim checkout ${HUNAV_SIM_COMMIT} \
    && git clone -b v2.0 https://github.com/robotics-upo/hunav_gazebo_wrapper.git \
       && git -C hunav_gazebo_wrapper checkout ${HUNAV_GAZEBO_WRAPPER_COMMIT} \
    && cd /opt/hunav_ws \
    && . /opt/ros/humble/setup.sh \
    && colcon build \
        --packages-up-to hunav_agent_manager hunav_evaluator hunav_gazebo_wrapper \
    && rm -rf /opt/hunav_ws/build /opt/hunav_ws/log

# Patch HuNavPlugin null-deref crash: guard the physics::Actor cast so the
# (non-actor) robot model in the agent list doesn't abort gzserver.
RUN sed -i \
      "s#ignition::math::Pose3d actorPose = actor->WorldPose();#if (!actor) continue;  // skip non-actor models (e.g. the robot)\n    ignition::math::Pose3d actorPose = actor->WorldPose();#g" \
      /opt/hunav_ws/src/hunav_gazebo_wrapper/src/HuNavPlugin.cpp \
    && cd /opt/hunav_ws && . /opt/ros/humble/setup.sh \
    && colcon build --packages-select hunav_gazebo_wrapper \
    && rm -rf /opt/hunav_ws/build /opt/hunav_ws/log

# agents_cafe only ships BT XMLs for agents 1-3; add agent 4 by copying agent 1
# (the XML is a template — the agent ID is passed at runtime, not baked in).
RUN BT_DIR=/opt/hunav_ws/install/hunav_gazebo_wrapper/share/hunav_gazebo_wrapper/behavior_trees \
    && cp ${BT_DIR}/agents_cafe__agent_1_bt.xml ${BT_DIR}/agents_cafe__agent_4_bt.xml

RUN chown -R ${USER_UID}:${USER_GID} /opt/hunav_ws

# ---- TEB local planner (built from source, no Humble binary) ----------------
ARG COSTMAP_CONVERTER_COMMIT=9565858432664e9cfe0b3556e1809336c4ab06d4
ARG TEB_COMMIT=630a22e88dc9fd45be726a762edbb5b776bef231
RUN mkdir -p /opt/teb_ws/src && cd /opt/teb_ws/src \
    && git clone -b humble https://github.com/rst-tu-dortmund/costmap_converter.git \
       && git -C costmap_converter checkout ${COSTMAP_CONVERTER_COMMIT} \
    && git clone -b humble-devel https://github.com/rst-tu-dortmund/teb_local_planner.git \
       && git -C teb_local_planner checkout ${TEB_COMMIT} \
    && cd /opt/teb_ws \
    && . /opt/ros/humble/setup.sh \
    && colcon build --packages-up-to teb_local_planner \
    && rm -rf /opt/teb_ws/build /opt/teb_ws/log

# ---- Entry point + interactive shell setup ---------------------------------
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

USER ${USERNAME}
WORKDIR /home/${USERNAME}/ros2_ws

RUN echo "source /opt/ros/humble/setup.bash" >> /home/${USERNAME}/.bashrc \
    && echo "[ -f /opt/hunav_ws/install/setup.bash ] && source /opt/hunav_ws/install/setup.bash" >> /home/${USERNAME}/.bashrc \
    && echo "[ -f /opt/teb_ws/install/setup.bash ] && source /opt/teb_ws/install/setup.bash" >> /home/${USERNAME}/.bashrc \
    && echo "[ -f /home/${USERNAME}/ros2_ws/install/setup.bash ] && source /home/${USERNAME}/ros2_ws/install/setup.bash" >> /home/${USERNAME}/.bashrc

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]

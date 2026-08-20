FROM osrf/ros:humble-desktop-full

ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=${USER_UID}

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        bash-completion \
        build-essential \
        git \
        python3-colcon-common-extensions \
        python3-pip \
        python3-rosdep \
        python3-vcstool \
        ros-humble-gazebo-ros-pkgs \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
        ros-humble-rmw-cyclonedds-cpp \
        ros-humble-slam-toolbox \
        ros-humble-turtlebot3 \
        ros-humble-turtlebot3-gazebo \
        ros-humble-turtlebot3-navigation2 \
        sudo \
    && rm -rf /var/lib/apt/lists/* \
    && if getent group "${USER_GID}" >/dev/null; then \
         existing_group="$(getent group "${USER_GID}" | cut -d: -f1)"; \
         useradd --create-home --uid "${USER_UID}" --gid "${existing_group}" --shell /bin/bash "${USERNAME}"; \
       else \
         groupadd --gid "${USER_GID}" "${USERNAME}"; \
         useradd --create-home --uid "${USER_UID}" --gid "${USER_GID}" --shell /bin/bash "${USERNAME}"; \
       fi \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}" \
    && chmod 0440 "/etc/sudoers.d/${USERNAME}" \
    && echo 'source /opt/ros/humble/setup.bash' >> "/home/${USERNAME}/.bashrc" \
    && echo '[ -f /workspaces/route-server/install/setup.bash ] && source /workspaces/route-server/install/setup.bash' >> "/home/${USERNAME}/.bashrc" \
    && echo 'export TURTLEBOT3_MODEL=${TURTLEBOT3_MODEL:-burger}' >> "/home/${USERNAME}/.bashrc" \
    && chown "${USER_UID}:${USER_GID}" "/home/${USERNAME}/.bashrc"

ENV DEBIAN_FRONTEND=dialog \
    ROS_DISTRO=humble \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    TURTLEBOT3_MODEL=burger \
    LIBGL_ALWAYS_SOFTWARE=1 \
    QT_X11_NO_MITSHM=1

COPY entrypoint.sh /usr/local/bin/route-server-entrypoint
RUN chmod +x /usr/local/bin/route-server-entrypoint

USER ${USERNAME}
WORKDIR /workspaces/route-server

ENTRYPOINT ["/usr/local/bin/route-server-entrypoint"]
CMD ["sleep", "infinity"]

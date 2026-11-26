FROM ros:jazzy AS base

# Setup user
ARG USERNAME=rosdev
ARG USER_UID=1000
ARG USER_GID=${USER_UID}
ARG ROS_DISTRO=jazzy

#####################################
##### Create user               #####
#####################################

RUN if id -u $USER_UID ; then userdel `id -un $USER_UID` ; fi

RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME \
    #
    # [Optional] Add sudo support. Omit if you don't need to install software after connecting.
    && apt-get update \
    && apt-get install -y sudo \
    && echo $USERNAME ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME

# Avoid prompts with apt-get
ARG DEBIAN_FRONTEND=noninteractive

####################
##### Installs #####
####################

# Install Utilities
RUN apt-get update && apt-get install -y \
  sudo \
  nano \
  net-tools \
  unzip \
  git \
  curl \
  mono-devel \
  libmono-cil-dev

# Install Node.js (LTS). rclnodejs requires Node >= 20.20.2, and its install
# script require()s an ESM file from lib/, which needs Node >= 22.12 to work
# without a flag. Ubuntu's apt "npm" package pulls a much older bundled
# Node (18.x on noble), which is too old on both counts, so install from
# NodeSource instead.
RUN curl -fsSL https://deb.nodesource.com/setup_22.x | bash - \
  && apt-get install -y nodejs

# Install Interfaces
RUN apt-get update && apt-get install -y python3-pip

# Install Zenoh for better ros2 network performance
RUN apt-get update && apt-get install -y ros-jazzy-rmw-zenoh-cpp

# Other ROS packages
RUN apt-get update && apt-get install -y \
  ros-jazzy-xacro \
  ros-jazzy-rviz2 \
  ros-jazzy-rqt* \
  ros-jazzy-rclpy-message-converter

# Define ROS environment variables
ENV ROS_DISTRO=jazzy
ENV AMENT_PREFIX_PATH=/opt/ros/jazzy
ENV LD_LIBRARY_PATH=/opt/ros/jazzy/lib
ENV PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages
ENV PATH=/opt/ros/jazzy/bin:$PATH


# ROS packages for KUKA robot
RUN apt-get update && apt-get install -y \
  ros-jazzy-backward-ros\
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers\
  ros-jazzy-tinyxml-vendor\
  ros-jazzy-moveit\
  ros-jazzy-pymoveit2
   
# Install python packages
RUN pip3 install --break-system-packages \
  fastapi 


RUN curl 'https://docs.planarmotor.com/__attachments/a_5c1f0de298dead946b17fa2a02944adde6c35638bec1b666ee1b2e5097113c99/pmclib-117.15.01-py3.zip?cb=62e2837c13837f91e7a42b6cb1044ded' -o pmclib.zip \
  && mkdir pmclib \
  && unzip pmclib.zip -d pmclib  \
  && rm pmclib.zip \
  && cd pmclib \
  && pip3 install --break-system-packages ./pmclib-117.15.1-py3-none-any.whl \
  && cd .. \
  && rm -rf pmclib


# Install rclnodejs
WORKDIR /home/ws

# rclnodejs' postinstall generates messages from AMENT_PREFIX_PATH, so ROS
# must be sourced in the same RUN (env doesn't persist between RUN steps)
RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && npm install RobotWebTools/rclnodejs#develop"

RUN chmod -R 777 /home/ws/node_modules
RUN chmod -R 777 /home/ws/package.json
RUN chmod -R 777 /home/ws/package-lock.json

#####################################
##### Copy and set up workspace #####
#####################################

# Create workspace directory
RUN mkdir -p /home/ws && chown -R $USERNAME:$USERNAME /home/ws

COPY src/ /home/ws/src

USER $USERNAME

RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && rosdep update && rosdep install --from-paths /home/ws/src --ignore-src -y -r"

USER root

FROM base AS dev

COPY docker/entrypoints/dev.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

# Switch to non-root user
USER $USERNAME

# Set working directory
WORKDIR /home/ws

RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && colcon build" || true

ENTRYPOINT ["/entrypoint.sh"]

FROM base AS prod

COPY docker/entrypoints/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

# Clean up
RUN rm -rf /var/lib/apt/lists/*

# Switch to non-root user
USER $USERNAME

# Set working directory
WORKDIR /home/ws

RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && colcon build" || true

ENTRYPOINT ["/entrypoint.sh"]
# Enjoy ;)

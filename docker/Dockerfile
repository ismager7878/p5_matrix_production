#   ________                            .__         #
#  /  _____/ __ __  ____    ____   ____ |__|______  #
# /   \  ___|  |  \/    \  / ___\ /    \|  \_  __ \ #
# \    \_\  \  |  /   |  \/ /_/  >   |  \  ||  | \/ #
#  \______  /____/|___|  /\___  /|___|  /__||__|    #
#         \/           \//_____/      \/            #
FROM ros:jazzy AS base

# Setup user
ARG USERNAME=rosdev
ARG USER_UID=1000
ARG USER_GID=${USER_UID}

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

# Install Interfaces
RUN apt-get update && apt-get install -y python3-pip

# Install Zenoh for better ros2 network performance
RUN apt-get update && apt-get install -y ros-jazzy-rmw-zenoh-cpp

# Other ROS packages
RUN apt-get update && apt-get install -y \
  ros-jazzy-xacro \
  ros-jazzy-rviz2 


RUN curl 'https://docs.planarmotor.com/__attachments/a_5c1f0de298dead946b17fa2a02944adde6c35638bec1b666ee1b2e5097113c99/pmclib-117.15.01-py3.zip?cb=62e2837c13837f91e7a42b6cb1044ded' -o pmclib.zip \
  && mkdir pmclib \
  && unzip pmclib.zip -d pmclib  \
  && rm pmclib.zip \
  && cd pmclib \
  && pip3 install --break-system-packages ./pmclib-117.15.1-py3-none-any.whl \
  && cd .. \
  && rm -rf pmclib


#####################################
##### Copy and set up workspace #####
#####################################

# Create workspace directory
RUN mkdir -p /home/ws && chown $USERNAME:$USERNAME /home/ws

COPY src/ /home/ws/src

FROM base AS dev

COPY docker/entrypoints/dev.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

# Switch to non-root user
USER $USERNAME

# Set working directory
WORKDIR /home/ws

RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && \
                  colcon build"

ENTRYPOINT ["/entrypoint.sh"]


FROM base AS prod

COPY docker/entrypoints/gungnir.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

# Switch to non-root user
USER $USERNAME

# Set working directory
WORKDIR /home/ws

# Clean up
RUN rm -rf /var/lib/apt/lists/*

RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && \
                  colcon build"

ENTRYPOINT ["/entrypoint.sh"]
# Enjoy ;)

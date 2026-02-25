# Origin Navigation - ROS2 Humble Development Environment
# Base: Official ROS2 Humble on Ubuntu 22.04
FROM ros:humble-ros-base

# Metadata
LABEL maintainer="Robotics Software Apprentice Candidate"
LABEL description="TurtleBot3 Navigation with Trajectory Smoothing"

# Set environment variables to prevent interactive prompts
ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble

# Install essential tools and dependencies
RUN apt-get update && apt-get install -y \
    # Build tools
    build-essential \
    cmake \
    git \
    wget \
    curl \
    # Python 3 and scientific computing libraries
    python3-pip \
    python3-dev \
    python3-numpy \
    python3-scipy \
    # ROS2 development tools
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-vcstool \
    # TurtleBot3 dependencies
    ros-${ROS_DISTRO}-gazebo-ros-pkgs \
    ros-${ROS_DISTRO}-cartographer \
    ros-${ROS_DISTRO}-cartographer-ros \
    ros-${ROS_DISTRO}-navigation2 \
    ros-${ROS_DISTRO}-nav2-bringup \
    ros-${ROS_DISTRO}-turtlebot3-msgs \
    ros-${ROS_DISTRO}-dynamixel-sdk \
    # Testing frameworks
    python3-pytest \
    python3-pytest-cov \
    # Utilities
    nano \
    vim \
    && rm -rf /var/lib/apt/lists/*

# Install additional Python packages for trajectory generation
RUN pip3 install --no-cache-dir \
    scipy \
    matplotlib \
    pytest-mock \
    black \
    flake8 \
    pylint

# Set up workspace
WORKDIR /ros2_ws

# Initialize rosdep
RUN rosdep update

# Set TurtleBot3 model (Burger for this assignment)
ENV TURTLEBOT3_MODEL=burger

# Source ROS2 setup in bashrc for interactive shells
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc
RUN echo "if [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi" >> ~/.bashrc

# Create entrypoint script
RUN echo '#!/bin/bash\n\
set -e\n\
\n\
# Source ROS2\n\
source /opt/ros/${ROS_DISTRO}/setup.bash\n\
\n\
# Source workspace if it exists\n\
if [ -f /ros2_ws/install/setup.bash ]; then\n\
    source /ros2_ws/install/setup.bash\n\
fi\n\
\n\
exec "$@"' > /ros_entrypoint.sh && \
    chmod +x /ros_entrypoint.sh

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]

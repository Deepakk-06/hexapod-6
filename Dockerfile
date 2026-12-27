# Jazzy by default. For Humble: DISTRO=humble docker compose build
ARG DISTRO=jazzy
FROM ros:${DISTRO}-ros-base

WORKDIR /ws
COPY src src

# rosdep reads each package.xml and installs what it needs
RUN echo 'APT::Install-Recommends "false";' > /etc/apt/apt.conf.d/99-no-recommends \
    && apt-get update \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src -y \
    && rm -rf /var/lib/apt/lists/*

RUN . /opt/ros/${ROS_DISTRO}/setup.sh && colcon build

# so every new terminal is ready to use
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash && source /ws/install/setup.bash" >> /root/.bashrc

CMD ["bash"]

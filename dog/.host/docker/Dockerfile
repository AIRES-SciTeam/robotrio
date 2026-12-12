# ===================================================
# Stage: simdog
# Base image: ros:rolling-ros-base-resolute 
# Contains: Ubuntu 26.04 Resolute Raccoon
#         + ROS2 Rolling Ridley
#         + Gazebo Rotary
# ===================================================
FROM ros:rolling-ros-base-resolute AS simdog

ENV DEBIAN_FRONTEND=nointeractive
ENV HISTFILE=/robotrio/.bash_history

RUN echo 'shopt -s histappend' >> /root/.bashrc && \
    echo 'PROMPT_COMMAND="history -a"' >> /root/.bashrc

# apt requirements
COPY requirements.apt.txt /tmp/requirements.apt.txt
RUN apt-get update && \
    xargs -a /tmp/requirements.apt.txt apt-get install -y --no-install-recommends \
&& rm -rf /var/lib/apt/lists/*

# ROS2 setup
RUN echo "source /opt/ros/rolling/setup.bash" >> /root/.bashrc

# Gazebo Rotary
RUN curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
RUN echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
RUN apt-get update && apt-get install -y \
    ros-rolling-ros-gz \
    ros-rolling-gz-ros2-control \
    ros-rolling-controller-manager \
    ros-rolling-joint-state-broadcaster \
    ros-rolling-forward-command-controller \
    ros-rolling-robot-state-publisher \
    ros-rolling-ros2launch \
&& rm -rf /var/lib/apt/lists/*
RUN test -f /opt/ros/rolling/lib/libgz_ros2_control-system.so
ENV GZ_SIM_RESOURCE_PATH="/robotrio/scene:/robotrio/models:$GZ_SIM_RESOURCE_PATH"
ENV GZ_SIM_SYSTEM_PLUGIN_PATH="/opt/ros/rolling/lib:$GZ_SIM_SYSTEM_PLUGIN_PATH"

# Python venv
RUN python3 -m venv --system-site-packages /opt/python-venv
ENV PATH="/opt/python-venv/bin:$PATH"

# Python requirements
COPY requirements.py.txt /tmp/requirements.py.txt
RUN pip3 install --no-cache-dir -r /tmp/requirements.py.txt

WORKDIR /robotrio

CMD ["tmux", "new-session", "-s", "dev"]

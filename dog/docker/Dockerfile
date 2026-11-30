FROM ros:rolling-ros-base-resolute AS robotrio_ros

COPY requirements.apt.txt /tmp/requirements.apt.txt
RUN apt-get update && \
    DEBIAN_FRONTEND=noninteractive xargs -r -a /tmp/requirements.apt.txt \
        apt-get install -y --no-install-recommends && \
    rm -rf /var/lib/apt/lists/*

RUN python3 -m venv --system-site-packages /opt/python-venv

ENV PATH="/opt/python-venv/bin:$PATH"

COPY requirements.py.txt /tmp/requirements.py.txt
RUN python -m pip install --no-cache-dir -r /tmp/requirements.py.txt

RUN echo "source /opt/ros/rolling/setup.bash" >> /root/.bashrc
RUN echo "source /opt/python-venv/bin/activate" >> /root/.bashrc

WORKDIR /robotrio

# Keep the base image's /ros_entrypoint.sh, which sources ROS for commands.
CMD ["/bin/bash"]

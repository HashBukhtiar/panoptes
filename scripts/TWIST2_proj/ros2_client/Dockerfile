# ROS 2 Jazzy client for the TWIST2 Isaac Lab simulation.
# Runs the Zenoh router the simulation connects to, plus the keyboard teleop and camera viewer.
FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-rmw-zenoh-cpp \
        ros-jazzy-rqt-image-view \
        python3-tk \
    && rm -rf /var/lib/apt/lists/*

ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp

COPY twist2_teleop.py /opt/twist2/twist2_teleop.py
COPY bin/ /usr/local/bin/
RUN sed -i 's/\r$//' /usr/local/bin/twist2-* /opt/twist2/twist2_teleop.py \
    && chmod +x /usr/local/bin/twist2-* \
    && echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

CMD ["twist2-router"]

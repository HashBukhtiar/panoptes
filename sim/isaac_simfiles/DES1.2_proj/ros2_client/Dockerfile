# ROS 2 Jazzy client for the DES1.2 Isaac Lab simulation, on Ubuntu 24.04 LTS (noble).
# Runs the Zenoh router the simulation connects to, plus the keyboard teleop and camera viewer.
FROM ros:jazzy-ros-base-noble

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-rmw-zenoh-cpp \
        ros-jazzy-rqt-image-view \
        python3-tk \
    && rm -rf /var/lib/apt/lists/*

ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp

COPY des12_teleop.py /opt/des12/des12_teleop.py
COPY bin/ /usr/local/bin/
RUN sed -i 's/\r$//' /usr/local/bin/des12-* /opt/des12/des12_teleop.py \
    && chmod +x /usr/local/bin/des12-* \
    && echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

CMD ["des12-router"]

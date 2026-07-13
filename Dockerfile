FROM osrf/ros:noetic-desktop-full

RUN sed -i 's/archive.ubuntu.com/mirrors.aliyun.com/g' /etc/apt/sources.list && \
    sed -i 's/security.ubuntu.com/mirrors.aliyun.com/g' /etc/apt/sources.list

RUN apt-get update && apt-get install -y \
    ros-noetic-moveit \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-cv-bridge \
    ros-noetic-image-transport \
    ros-noetic-dynamic-reconfigure \
    ros-noetic-gazebo-ros-control \
    ros-noetic-ros-controllers \
    ros-noetic-trac-ik \
    ros-noetic-aruco-ros \
    ros-noetic-gazebo-plugins \
    ros-noetic-joint-trajectory-controller \
    ros-noetic-serial \
    ros-noetic-move-base-msgs \
    ros-noetic-moveit-visual-tools \
    ros-noetic-visp-hand2eye-calibration \
    python3-catkin-tools \
    libopencv-dev \
    libnlopt-dev \
    xauth \
    && rm -rf /var/lib/apt/lists/*

COPY catkin_ws /root/catkin_ws

WORKDIR /root/catkin_ws

RUN /bin/bash -c "source /opt/ros/noetic/setup.bash && catkin_make -DCMAKE_BUILD_TYPE=Release"

RUN echo "source /root/catkin_ws/devel/setup.bash" >> /root/.bashrc && \
    echo "export GAZEBO_MODEL_DATABASE_URI=\"\"" >> /root/.bashrc && \
    echo "export GAZEBO_MODEL_PATH=/root/catkin_ws/src/robot_sim/experiment/grasp/urdf:/opt/ros/noetic/share/gazebo_models:/opt/ros/noetic/share:/root/catkin_ws/src" >> /root/.bashrc

CMD ["bash"]
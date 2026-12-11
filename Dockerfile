# SVPLAN (ICRA 2025) - swept-volume-aware trajectory planning + MPC tracking for a
# multi-axle swerve-drive AMR, ROS 2 Humble + Gazebo 11 + CUDA 12.2 (swept-volume SDF kernel).
#
# Build (from the repository root):
#   docker build --progress=plain -t osrr/ccwss-maker__svplan:demo .
#
# Headless closed-loop demo (Gazebo city world, A* -> MINCO init. opt. -> GPU swept-volume SDF
# opt. -> MPC tracking; prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --gpus all --cpus=3 -e ROS_DOMAIN_ID=45 --name osrr_svplan \
#       osrr/ccwss-maker__svplan:demo
#   Options (env): GOAL_X, GOAL_Y (odom frame, default 60 0), DEMO_TIMEOUT (s of wall time),
#   LIDAR_H_SAMPLES / LIDAR_V_SAMPLES / LIDAR_RATE (the upstream VLP-like gpu_ray is 3600x128 @ 60 Hz,
#   rendered in software under Xvfb; the demo lowers it by default, see docker/run_demo.sh).
#
# Interactive (GUI as in the upstream README, needs X forwarding):
#   docker run -it --rm --gpus all -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#       osrr/ccwss-maker__svplan:demo bash
#   ros2 launch multi_axle_vehicle_model car.launch.py   # + route_planning, control_mpc
#
# Notes: route_planning is compiled without -march=native: with AVX enabled Eigen aligns to 32 bytes
# while the apt PCL 1.12 was built for 16, and freeing a pcl::PointCloud in the A* callback crashes
# (upstream avoids this by building PCL 1.14 from source, which uses -march=native too).
# The upstream hard-codes absolute config/plugin paths (/root/PersonalData/...); they are
# rewritten with sed on the copy inside the image (tracked files are not modified).
FROM ros:humble

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# CUDA 12.2 compiler + runtime only (the SDF kernel needs nvcc and libcudart)
RUN apt-get update && apt-get install -y --no-install-recommends wget ca-certificates gnupg && \
    wget -q https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/cuda-keyring_1.1-1_all.deb && \
    dpkg -i cuda-keyring_1.1-1_all.deb && rm cuda-keyring_1.1-1_all.deb && \
    apt-get update && apt-get install -y --no-install-recommends \
        cuda-nvcc-12-2 cuda-cudart-dev-12-2 && \
    rm -rf /var/lib/apt/lists/*
ENV PATH=/usr/local/cuda/bin:${PATH} \
    LIBRARY_PATH=/usr/local/cuda/lib64 \
    LD_LIBRARY_PATH=/usr/local/lib:/usr/local/cuda/lib64

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-controller-manager \
        ros-humble-xacro ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
        ros-humble-robot-state-publisher ros-humble-pcl-conversions ros-humble-tf2-geometry-msgs \
        ros-humble-message-filters ros-humble-tf2-ros \
        libpcl-dev libyaml-cpp-dev libeigen3-dev gfortran git cmake build-essential \
        python3-colcon-common-extensions xvfb mesa-utils procps && \
    rm -rf /var/lib/apt/lists/*

# Third-party libraries at the versions of the upstream README (PCL/Eigen from apt: 1.12 / 3.4.0)
RUN cd /tmp && git clone --depth 1 --branch v1.0.0 https://github.com/osqp/osqp.git && \
    cmake -S osqp -B osqp/build -DCMAKE_BUILD_TYPE=Release && cmake --build osqp/build -j3 && cmake --install osqp/build && \
    git clone --depth 1 --branch v0.10.0 https://github.com/robotology/osqp-eigen.git && \
    cmake -S osqp-eigen -B osqp-eigen/build -DCMAKE_BUILD_TYPE=Release && cmake --build osqp-eigen/build -j3 && cmake --install osqp-eigen/build && \
    git clone --depth 1 --branch v0.4.0 https://github.com/yixuan/LBFGSpp.git && \
    cmake -S LBFGSpp -B LBFGSpp/build -DCMAKE_BUILD_TYPE=Release && cmake --install LBFGSpp/build && \
    rm -rf /tmp/* && ldconfig

WORKDIR /ws
# upstream packages only (docker/ is copied after the build so demo edits do not trigger a rebuild)
COPY control_mpc /ws/src/svplan/control_mpc
COPY gazebo_ros_velodyne_changed /ws/src/svplan/gazebo_ros_velodyne_changed
COPY msgs /ws/src/svplan/msgs
COPY multi_axle_vehicle_model /ws/src/svplan/multi_axle_vehicle_model
COPY odom_pub /ws/src/svplan/odom_pub
COPY road_visualization /ws/src/svplan/road_visualization
COPY route_planning /ws/src/svplan/route_planning
RUN cd /ws/src/svplan && \
    sed -i 's#/root/PersonalData/Program/multi-axle-all-wheel-steering-vehicles_ws/src/route_planning/config/#/ws/src/svplan/route_planning/config/#' \
        route_planning/src/*.cpp && \
    sed -i 's#/root/PersonalData/Program/multi-axle-all-wheel-steering-vehicles_ws/src/control_mpc/config/#/ws/src/svplan/control_mpc/config/#' \
        control_mpc/src/*.cpp && \
    sed -i 's#/root/PersonalData/Program/multi-axle-all-wheel-steering-vehicles_ws/install/#/ws/install/#' \
        multi_axle_vehicle_model/xacro/laser-32.xacro && \
    sed -i 's/ -march=native//' route_planning/CMakeLists.txt && \
    ! grep -rn PersonalData --include=*.cpp --include=*.xacro . && \
    mkdir -p /root/.gazebo && cp -rT multi_axle_vehicle_model/worlds/models /root/.gazebo/models

RUN source /opt/ros/humble/setup.bash && \
    MAKEFLAGS=-j3 colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release \
        2>&1 | tail -n 60 && test -x /ws/install/route_planning/lib/route_planning/route_planning && \
    test -x /ws/install/control_mpc/lib/control_mpc/control_mpc

ENV GAZEBO_MODEL_PATH=/root/.gazebo/models
COPY docker /ws/src/svplan/docker
RUN echo "source /ws/install/setup.bash" >> /root/.bashrc && chmod +x /ws/src/svplan/docker/*.sh /ws/src/svplan/docker/*.py
CMD ["/ws/src/svplan/docker/run_demo.sh"]

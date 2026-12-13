# Star-Searcher (RA-L 2024): autonomous UAV target search in unknown environments.
# ROS 1 Noetic + Gazebo 11 workspace with the search planner, RotorS, the
# Velodyne/RealSense Gazebo plugins and the MAP1/MAP2 worlds.
#
# Build:
#   docker build -t star-searcher .
#
# Headless demo (Gazebo server + search planner on MAP1; the search is
# triggered automatically and the run stops after DEMO_DURATION seconds,
# printing the explored-voxel ratio and "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
#       star-searcher
#   docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
#       -e DEMO_DURATION=300 -e DEMO_WORLD=MAP2 star-searcher
# The Gazebo camera and GPU lidar are rendered on the NVIDIA GPU through
# VirtualGL (EGL back end) on Xvfb. Without a GPU, Mesa llvmpipe renders the
# sensors at only 2-3 Hz, the planner's map stays empty and the search ends
# at once (RESULT: FAIL); a GPU is effectively required.
#
# Interactive (upstream README workflow, Linux host with X11):
#   xhost +local:docker
#   docker run --rm -it --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
#       -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix star-searcher bash
#   then: roslaunch exploration_manager env_simulation.launch, uav_simulation.launch,
#         rviz.launch, search_map1.launch and click "2D Nav Goal" in RViz.

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git \
        libnlopt-dev libnlopt-cxx-dev libarmadillo-dev libgoogle-glog-dev \
        libprotobuf-dev protobuf-compiler libyaml-cpp-dev \
        ros-noetic-mavros-msgs ros-noetic-octomap-ros ros-noetic-octomap-msgs \
        ros-noetic-joy ros-noetic-pcl-ros ros-noetic-cv-bridge \
        ros-noetic-gazebo-plugins ros-noetic-gazebo-ros-pkgs \
        xvfb mesa-utils x11-utils unzip curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# VirtualGL: headless GPU rendering of the Gazebo camera and GPU-lidar sensors
# (GLX on Xvfb redirected to the NVIDIA driver through EGL).
ARG VIRTUALGL_VERSION=3.1.1
RUN curl -fsSL -o /tmp/virtualgl.deb \
        https://github.com/VirtualGL/virtualgl/releases/download/${VIRTUALGL_VERSION}/virtualgl_${VIRTUALGL_VERSION}_amd64.deb \
    && apt-get update && apt-get install -y --no-install-recommends /tmp/virtualgl.deb \
    && rm -rf /tmp/virtualgl.deb /var/lib/apt/lists/*

# Gazebo models referenced by MAP1/MAP2. Gazebo would otherwise try to fetch
# them from the old online model database at every start (minutes of delay,
# and 'europallet'/'small_box' are not there at all).
#  - osrf/gazebo_models (pinned commit): cafe_table, car_wheel, mars_rover,
#    person_standing, person_walking, pioneer3at, quadrotor, warehouse_robot
#  - Gazebo Fuel 'OpenRobotics/Euro pallet', mesh renamed to europallet.dae
#  - small_box: stand-in box mesh written by docker/make_small_box.py
ARG GAZEBO_MODELS_COMMIT=8163eb4b5e7e21985c6591d1c0bfb56468c0093f
COPY docker/make_small_box.py /opt/gazebo_models/make_small_box.py
RUN git clone --filter=blob:none --no-checkout https://github.com/osrf/gazebo_models.git /tmp/gm \
    && git -C /tmp/gm sparse-checkout set cafe_table car_wheel mars_rover person_standing \
           person_walking pioneer3at quadrotor warehouse_robot \
    && git -C /tmp/gm checkout -q ${GAZEBO_MODELS_COMMIT} \
    && mv /tmp/gm/cafe_table /tmp/gm/car_wheel /tmp/gm/mars_rover /tmp/gm/person_standing \
          /tmp/gm/person_walking /tmp/gm/pioneer3at /tmp/gm/quadrotor /tmp/gm/warehouse_robot \
          /opt/gazebo_models/ \
    && rm -rf /tmp/gm \
    && curl -fsSL -o /tmp/europallet.zip \
           "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Euro%20pallet/3/Euro%20pallet.zip" \
    && mkdir -p /opt/gazebo_models/europallet \
    && unzip -q /tmp/europallet.zip -d /opt/gazebo_models/europallet \
    && mv /opt/gazebo_models/europallet/meshes/pallet.dae /opt/gazebo_models/europallet/meshes/europallet.dae \
    && sed -i "s#euro_pallet/meshes/pallet.dae#europallet/meshes/europallet.dae#" /opt/gazebo_models/europallet/model.sdf \
    && rm /tmp/europallet.zip \
    && python3 /opt/gazebo_models/make_small_box.py /opt/gazebo_models

RUN useradd -m -s /bin/bash searcher \
    && mkdir -p /catkin_ws/src \
    && chown -R searcher:searcher /catkin_ws

USER searcher
WORKDIR /catkin_ws
COPY --chown=searcher:searcher Star-Searcher /catkin_ws/src/Star-Searcher

RUN . /opt/ros/noetic/setup.sh \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)" \
    && rm -rf build/CMakeFiles

COPY --chown=searcher:searcher docker /catkin_ws/docker

ENV GAZEBO_MODEL_PATH=/catkin_ws/src/Star-Searcher:/opt/gazebo_models \
    GAZEBO_MODEL_DATABASE_URI="" \
    DEMO_DURATION=180 \
    DEMO_WORLD=MAP1

CMD ["/catkin_ws/docker/run_demo.sh"]

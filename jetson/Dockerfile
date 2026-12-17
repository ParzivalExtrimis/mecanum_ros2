# The robot's whole ROS 2 Jazzy workspace for the Jetson Orin Nano (arm64), without simulation.
#
# Every package of src/ except mecanum_simulation (Gazebo) and mecanum_lidar (the L2, off the
# robot in the containerization phase): the drive, the sensor boards, the C1, the safety gate,
# the EKF, slam_toolbox, AMCL, Nav2, docking, the booth demo and its pages, PS5 teleop, and
# tools/. RViz is not installed: it runs on the development laptop.
#
# Runs on any JetPack: the host only provides the kernel, USB, Bluetooth and the udev links
# (jetson/udev); everything ROS lives in this Ubuntu 24.04 image. No GPU is needed.
#
# Build from the repository root (the context is filtered by .dockerignore):
#     docker compose -f jetson/compose.yaml build
# See jetson/README.md (operation) and jetson/AGENT_SETUP.md (first setup and checks).

FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=jazzy

# rosdep keys left out of the image:
#   simulation    gz_ros2_control gz_sim_vendor ros_gz_* mecanum_simulation
#   the L2        mecanum_lidar rko_lio pcl_ros pointcloud_to_laserscan
#                 spatio_temporal_voxel_layer (the voxel layer reads only the D435i and the L2;
#                 config/nav2_hardware.yaml takes it out of the costmaps, shortcut H2)
#   GUI           rviz2 joint_state_publisher_gui nav2_rviz_plugins
# Put them back here (and in nav2_hardware.yaml) when the L2 returns.
ARG SKIP_KEYS="gz_ros2_control gz_sim_vendor ros_gz_bridge ros_gz_interfaces ros_gz_sim \
mecanum_simulation mecanum_lidar rko_lio pcl_ros pointcloud_to_laserscan \
spatio_temporal_voxel_layer rviz2 joint_state_publisher_gui nav2_rviz_plugins"

# Layer 1, the dependencies: only the package.xml files, so that a code change does not
# reinstall them. Build, run and export dependencies; no test dependencies (no tests here).
RUN echo 'APT::Install-Recommends "0";' > /etc/apt/apt.conf.d/99-no-recommends
WORKDIR /ws
COPY src/mecanum_base/package.xml src/mecanum_base/
COPY src/mecanum_bringup/package.xml src/mecanum_bringup/
COPY src/mecanum_controllers/package.xml src/mecanum_controllers/
COPY src/mecanum_demo/package.xml src/mecanum_demo/
COPY src/mecanum_description/package.xml src/mecanum_description/
COPY src/mecanum_hardware/package.xml src/mecanum_hardware/
COPY src/mecanum_interfaces/package.xml src/mecanum_interfaces/
COPY src/mecanum_localization/package.xml src/mecanum_localization/
COPY src/mecanum_navigation/package.xml src/mecanum_navigation/
COPY src/mecanum_panel/package.xml src/mecanum_panel/
COPY src/mecanum_safety/package.xml src/mecanum_safety/
COPY src/mecanum_sensors/package.xml src/mecanum_sensors/
COPY src/mecanum_washroom_demo/package.xml src/mecanum_washroom_demo/
RUN apt-get update \
    && (rosdep update --rosdistro jazzy || rosdep update --rosdistro jazzy) \
    && rosdep install --from-paths src --ignore-src -y --rosdistro jazzy \
        --dependency-types build --dependency-types buildtool \
        --dependency-types build_export --dependency-types buildtool_export \
        --dependency-types exec \
        --skip-keys "${SKIP_KEYS}" \
    && apt-get install -y \
        ros-jazzy-rmw-cyclonedds-cpp \
        usbutils \
        less \
    && rm -rf /var/lib/apt/lists/*

# Layer 2, the workspace.
COPY src src
COPY tools tools
COPY jetson jetson
RUN . /opt/ros/jazzy/setup.sh \
    && colcon build --merge-install --cmake-args -DBUILD_TESTING=OFF \
        --event-handlers console_direct- \
    && rm -rf build log

# Same middleware as the development laptop, so RViz there sees the robot.
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    ROS_DOMAIN_ID=0

COPY jetson/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh /ws/tools/*.py \
    && echo 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash' >> /root/.bashrc
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]

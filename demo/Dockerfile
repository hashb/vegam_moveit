# RViz + MoveIt demo of vegam_moveit on the Panda arm, rendered headless with
# Xvfb and Mesa so it runs anywhere Docker does (including Apple Silicon).
# Build context: a folder with src/vegam (C++ library) and src/vegam_moveit.
# demo/record.sh assembles that folder for you.
FROM ros:jazzy

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-moveit \
      ros-jazzy-moveit-resources-panda-moveit-config \
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      ros-jazzy-rviz2 \
      libeigen3-dev \
      xvfb ffmpeg x11-utils xdotool \
      libgl1-mesa-dri mesa-utils fonts-dejavu-core \
      python3-matplotlib python3-numpy python3-pyqt5 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src/ src/
RUN . /opt/ros/jazzy/setup.sh \
 && apt-get update \
 && rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy \
 && rm -rf /var/lib/apt/lists/* \
 && colcon build --packages-up-to vegam_moveit \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

COPY demo/ /demo/
ENV LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1
CMD ["/demo/run_demo.sh"]

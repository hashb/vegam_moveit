# Reproducible MoveIt 2 benchmark comparing TOTG, TOTG+Ruckig, and vegam_moveit.
# Build context is assembled by comparison/run.sh:
#   src/vegam, src/vegam_moveit, src/vegam_moveit_comparison, comparison/*.py
FROM ros:jazzy

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-moveit \
      ros-jazzy-moveit-resources-panda-moveit-config \
      libeigen3-dev \
      python3-matplotlib \
      python3-numpy \
      python3-yaml \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src/ src/
RUN . /opt/ros/jazzy/setup.sh \
 && apt-get update \
 && rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy \
 && rm -rf /var/lib/apt/lists/* \
 && colcon build --packages-up-to vegam_moveit_comparison \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

COPY comparison/ /comparison/
CMD ["/bin/bash", "-c", ". /opt/ros/jazzy/setup.bash && . /ws/install/setup.bash && python3 /comparison/run_in_container.py"]

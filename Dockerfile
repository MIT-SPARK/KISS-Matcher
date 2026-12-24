# KISS-Matcher with a reproduction of the KITTI 10 m benchmark (Table I of the paper). CPU only.
#
#   docker build -t kiss-matcher:kitti .
#   docker run --rm kiss-matcher:kitti                  # last 30 pairs of the list, downloads about 120 MB
#   docker run --rm --user "$(id -u)" -e HOME=/tmp -e PAIRS=556 -e DATA=/data -e OUT=/data/out \
#       -v <data>:/data kiss-matcher:kitti              # all 556 pairs, 2.2 GB of scans kept in <data>
#
# The ROS 2 base image is needed by the ground segmentation of the authors (Patchwork, the "geometric suppression" of
# the paper), which includes rclcpp. The ROS 2 package in ros/ is not built here.
FROM ros:humble-perception
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG JOBS=2
ARG TEASER_COMMIT=52a9c52ee7d4c838c5e8a75458c33178be5bfb70
ARG PATCHWORK_COMMIT=70a2854b5558e0a55bb339a0b548b2f1fc4313fd

RUN apt-get -o Acquire::Retries=5 update \
 && apt-get -o Acquire::Retries=5 install -y --no-install-recommends \
      build-essential cmake git libeigen3-dev libflann-dev liblz4-dev libtbb-dev libboost-all-dev \
      python3-numpy python3-requests \
 && rm -rf /var/lib/apt/lists/*

# Baseline of the paper and ground segmentation, pinned.
RUN git clone https://github.com/MIT-SPARK/TEASER-plusplus.git /opt/teaser \
 && git -C /opt/teaser checkout -q "$TEASER_COMMIT" \
 && cmake -S /opt/teaser -B /opt/teaser/build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_DOC=OFF \
      -DBUILD_PYTHON_BINDINGS=OFF -DBUILD_MATLAB_BINDINGS=OFF -DBUILD_TEASER_FPFH=OFF \
 && cmake --build /opt/teaser/build -j "$JOBS" \
 && cmake --install /opt/teaser/build
RUN git clone https://github.com/LimHyungTae/patchwork.git /opt/patchwork \
 && git -C /opt/patchwork checkout -q "$PATCHWORK_COMMIT"

# The steps of "make cppinstall", with the TBB of the system because PCL uses it too.
COPY cpp /opt/kiss_matcher/cpp
RUN cd /opt/kiss_matcher \
 && cmake -S cpp/kiss_matcher -B cpp/kiss_matcher/build -DCMAKE_BUILD_TYPE=Release \
      -DUSE_SYSTEM_ROBIN=OFF -DUSE_SYSTEM_TBB=ON \
 && cmake --build cpp/kiss_matcher/build -j "$JOBS" \
 && cmake --install cpp/kiss_matcher/build \
 && cmake --install cpp/kiss_matcher/build/_deps/robin-build \
 && ldconfig

COPY docker/kitti_benchmark /opt/kitti_benchmark
RUN source /opt/ros/humble/setup.bash \
 && cmake -S /opt/kitti_benchmark -B /opt/kitti_benchmark/build \
      -DEXAMPLES_DIR=/opt/kiss_matcher/cpp/examples -DPATCHWORK_DIR=/opt/patchwork \
 && cmake --build /opt/kitti_benchmark/build -j "$JOBS" \
 && cmake --install /opt/kitti_benchmark/build

RUN useradd --create-home demo
ENV OMP_THREAD_LIMIT=2 ROS_LOG_DIR=/tmp/ros_log
USER demo
WORKDIR /home/demo
CMD ["/opt/kitti_benchmark/run_benchmark.sh"]

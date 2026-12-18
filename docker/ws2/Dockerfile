# vS-Graphs (passage detection) for the shared lab workstation ws2 (RTX 5090 = compute capability 12.0, CUDA >= 12.8).
# Differences from ../Jazzy.Dockerfile: builds THIS checkout (not GitHub master), PyTorch cu129, public https clones
# (no ssh agent), no sudo user, headless. Build context = repository root; use build.sh.
FROM nvcr.io/nvidia/cuda-dl-base:25.04-cuda12.9-devel-ubuntu24.04

# --- Segmenter python stack. Same instructions as baseline_dockers/ivsgraphs/Dockerfile, to share its cached layers ---
ARG DEBIAN_FRONTEND=noninteractive
ARG DETECTRON2_COMMIT=fd27788985af0f4ca800bca563acdb700bb890e2
ENV PIP_BREAK_SYSTEM_PACKAGES=1 TORCH_CUDA_ARCH_LIST=12.0 FORCE_CUDA=1 MPLBACKEND=Agg PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install -y --no-install-recommends python3 python3-pip python3-dev \
    && rm -rf /var/lib/apt/lists/*

RUN python3 -m pip install --no-cache-dir "numpy<2" \
    && python3 -m pip install --no-cache-dir --index-url https://download.pytorch.org/whl/cu129 \
         torch==2.9.1 torchvision==0.24.1
RUN python3 -m pip install --no-cache-dir "numpy<2" fvcore timm pycocotools tabulate scipy matplotlib pyyaml \
         rosbags opencv-python-headless==4.10.0.84
ARG MAX_JOBS=8
RUN MAX_JOBS=${MAX_JOBS} python3 -m pip install --no-cache-dir --no-build-isolation \
         "git+https://github.com/facebookresearch/detectron2.git@${DETECTRON2_COMMIT}"

# --- ROS 2 Jazzy and the C++ dependencies ---
# the base image's OpenMPI (HPC-X) hides Ubuntu's, which PCL/VTK look up under this path
RUN mkdir -p /opt/hpcx/ompi/lib/x86_64-linux-gnu \
    && ln -s /opt/hpcx/ompi /opt/hpcx/ompi/lib/x86_64-linux-gnu/openmpi
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates curl git \
    && V=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
           | grep -F tag_name | cut -d'"' -f4) \
    && curl -fsSL -o /tmp/ros.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.noble_all.deb" \
    && apt-get install -y /tmp/ros.deb && rm /tmp/ros.deb \
    && apt-get update && apt-get install -y --no-install-recommends \
         build-essential cmake ccache python3-colcon-common-extensions \
         libeigen3-dev libopencv-dev libpcl-dev libssl-dev libboost-system-dev libboost-serialization-dev \
         libepoxy-dev libgl1-mesa-dev libglu1-mesa-dev freeglut3-dev libglew-dev \
         ros-jazzy-ros-base ros-jazzy-rviz2 ros-jazzy-rosbag2-storage-mcap ros-jazzy-cv-bridge \
         ros-jazzy-image-transport ros-jazzy-image-transport-plugins ros-jazzy-message-filters \
         ros-jazzy-tf2-geometry-msgs ros-jazzy-pcl-ros ros-jazzy-depth-image-proc \
         ros-jazzy-rviz-visual-tools ros-jazzy-backward-ros ros-jazzy-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

ARG JOBS=16
RUN git clone --branch v0.9.1 --depth 1 https://github.com/stevenlovegrove/Pangolin.git /tmp/Pangolin \
    && cmake -S /tmp/Pangolin -B /tmp/Pangolin/build -DCMAKE_BUILD_TYPE=Release \
         -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_PANGOLIN_PYTHON=OFF \
    && cmake --build /tmp/Pangolin/build -j${JOBS} && cmake --install /tmp/Pangolin/build \
    && rm -rf /tmp/Pangolin && ldconfig

RUN python3 -m pip install --no-cache-dir "numpy<2" evo

# --- Workspace: pinned dependencies first, so that editing vS-Graphs does not rebuild them ---
WORKDIR /ws
ARG SEGMENTER_COMMIT=576c356505a9f045a9c37802976d65164efc7003
ARG SGRAPHS_MSGS_COMMIT=34bd3ec1c2c84cfa1f51cea7084b78e12ea3ba40
RUN git clone https://github.com/snt-arg/scene_segment_ros.git src/scene_segment_ros \
    && git -C src/scene_segment_ros checkout -q ${SEGMENTER_COMMIT} \
    && git clone https://github.com/snt-arg/situational_graphs_msgs.git src/situational_graphs_msgs \
    && git -C src/situational_graphs_msgs checkout -q ${SGRAPHS_MSGS_COMMIT}
RUN curl -fsSL -o src/scene_segment_ros/include/yoso_res50_coco.pth \
         https://github.com/hujiecpp/YOSO/releases/download/v0.1/yoso_res50_coco.pth \
    && echo "2d1bc4959e742902b240ea7fbe630ff94edd3d8ba194622be885fcc56d88c4c3  src/scene_segment_ros/include/yoso_res50_coco.pth" \
         | sha256sum -c -
RUN . /opt/ros/jazzy/setup.sh && MAKEFLAGS=-j${JOBS} colcon build --symlink-install \
         --cmake-args -DCMAKE_BUILD_TYPE=Release

# --- vS-Graphs from the local checkout (ccache keeps rebuilds after small edits short) ---
# DBoW2 and g2o go first: CMakeLists.txt links their .so by path without a target dependency, so a parallel build races
# --symlink-install is required: a plain install strips the RUNPATH and ros_rgbd no longer finds libvs_graphs_lib.so
COPY . src/visual_sgraphs
RUN --mount=type=cache,target=/ccache,id=david-vsgraphs-passage-ccache \
    . /opt/ros/jazzy/setup.sh && . install/setup.sh \
    && export CCACHE_DIR=/ccache MAKEFLAGS=-j${JOBS} \
    && build() { colcon build --symlink-install --packages-select vs_graphs --event-handlers console_direct+ "$@" \
         --cmake-args -DCMAKE_BUILD_TYPE=Release \
         -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache; } \
    && build --cmake-target DBoW2 && build --cmake-target g2o && build \
    && ccache -s

COPY docker/ws2/scripts /opt/passage
RUN chmod +x /opt/passage/*.sh
ENTRYPOINT ["/opt/passage/run_bag.sh"]

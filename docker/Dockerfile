# ========= Base =========
FROM ros:jazzy-ros-core-noble AS base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    curl \
    software-properties-common \
    python3-pip \
    acl \
    libsuitesparse-dev \
    libboost-all-dev \
    libtbb-dev \
    && rm -rf /var/lib/apt/lists/*

COPY entrypoint.sh /home/ubuntu/workspace/entrypoint.sh
RUN chmod +x /home/ubuntu/workspace/entrypoint.sh

# ========= Preparing dependencies =========
FROM base AS deps

RUN apt-get update && apt-get install --no-install-recommends -y \
    build-essential \
    git \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-vcstool \
    && rm -rf /var/lib/apt/lists/*

RUN rosdep init && rosdep update

WORKDIR /home/ubuntu/workspace/deps

COPY ros2.repos.core .

COPY ros2.repos.base .

RUN mkdir src && vcs import src < ros2.repos.core && vcs import src < ros2.repos.base

RUN apt-get update \
    && rosdep install -y --from-paths src --ignore-src --simulate --dependency-types=exec \
    | grep 'apt-get install' \
    | awk '{gsub(/'\''/,"",$4); print $4}' \
    | sort -u > /home/ubuntu/workspace/deps/packages.txt \
    && rosdep install -y --from-paths src --ignore-src \
    && rm -rf /var/lib/apt/lists/*

# ========= Builder =========
FROM deps AS builder

ARG BUILD_DIR_CORE="/home/ubuntu/workspace/bin/core/build"

ARG BUILD_DIR_BASE="/home/ubuntu/workspace/bin/base/build"

ARG INSTALL_DIR_CORE="/home/ubuntu/workspace/bin/core/install"

ARG INSTALL_DIR_BASE="/home/ubuntu/workspace/bin/base/install"

WORKDIR /home/ubuntu/workspace/deps

RUN . /opt/ros/jazzy/setup.sh \
    && colcon build --build-base ${BUILD_DIR_CORE} --install-base ${INSTALL_DIR_CORE} --base-paths src/core \
    && rm -rf ${BUILD_DIR_CORE}

RUN . ${INSTALL_DIR_CORE}/setup.sh \
    && colcon build --build-base ${BUILD_DIR_BASE} --install-base ${INSTALL_DIR_BASE} --base-paths src/base \
    --packages-skip image_pipeline image_rotate image_view camera_calibration image_proc depth_image_proc stereo_image_proc \
    && rm -rf ${BUILD_DIR_BASE}

WORKDIR /home/ubuntu/workspace
ENTRYPOINT ["/home/ubuntu/workspace/entrypoint_builder.sh"]

# ========= Runtime =========
FROM base AS runtime

WORKDIR /home/ubuntu/workspace
ENTRYPOINT ["/home/ubuntu/workspace/entrypoint.sh"]
# FACT: Fast and Active Coordinate Initialization for Vision-Based Drone Swarms (RAL 2025)
# Ubuntu 20.04 + ROS Noetic + CUDA 11.1 (GPU depth rendering of the simulator) + Ceres + MOSEK 10.1 binaries.
#
# Build:   docker build -t fact .
#
# Run the headless 6-drone simulation (default: Levenberg-Marquardt solver, no licence needed),
# then evaluate the results with results/process_data.py:
#          docker run --rm --gpus all fact
#          docker run --rm --gpus all fact /ws/docker/run_demo.bash GaussNewton
#
# The paper's SDP solver uses MOSEK, which needs a licence (free for academics). Mount it to use SDP:
#          docker run --rm --gpus all -v /path/to/mosek.lic:/licenses/mosek.lic:ro \
#              -e MOSEKLM_LICENSE_FILE=/licenses/mosek.lic fact /ws/docker/run_demo.bash SDP
#
# Results are written to $FACT_RESULTS_DIR (default: a fresh temporary directory); mount a host
# folder there to keep them:  -v $PWD/out:/out -e FACT_RESULTS_DIR=/out
#
# Build parallelism can be limited with --build-arg JOBS=3.

FROM nvidia/cuda:11.1.1-devel-ubuntu20.04

ARG JOBS=3
ARG MOSEK_VERSION=10.1.22
ARG CUDA_ARCH=86
ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=noetic

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        curl gnupg2 lsb-release ca-certificates bzip2 \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
        > /etc/apt/sources.list.d/ros1.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git \
        ros-noetic-desktop ros-noetic-pcl-ros ros-noetic-cv-bridge ros-noetic-image-transport \
        ros-noetic-tf2-geometry-msgs ros-noetic-cmake-modules \
        python3-catkin-tools python3-numpy \
        libeigen3-dev libceres-dev libarmadillo-dev libpcl-dev libopencv-dev \
    && rm -rf /var/lib/apt/lists/*

# MOSEK 10.1 binaries (the download itself needs no licence; only solving with SDP does).
RUN curl -fsSL "https://download.mosek.com/stable/${MOSEK_VERSION}/mosektoolslinux64x86.tar.bz2" \
        | tar -xj -C /opt \
    && make -C /opt/mosek/10.1/tools/platform/linux64x86/src/fusion_cxx install -j"${JOBS}"
ENV MOSEK_DIR=/opt/mosek/10.1/tools/platform/linux64x86 \
    LD_LIBRARY_PATH=/opt/mosek/10.1/tools/platform/linux64x86/bin:${LD_LIBRARY_PATH}

WORKDIR /ws
COPY src /ws/src

# The CUDA depth renderer is compiled for sm_75 upstream; build for the local GPU (RTX 30xx = sm_86)
# on a copy of the CMakeLists so that the tracked file stays untouched.
RUN sed -i "s/arch=compute_75,code=sm_75/arch=compute_${CUDA_ARCH},code=sm_${CUDA_ARCH}/" \
        src/uav_simulator/local_sensing/CMakeLists.txt \
    && source /opt/ros/noetic/setup.bash \
    && catkin_make -j"${JOBS}" -DCMAKE_BUILD_TYPE=Release -DMOSEK_DIR="${MOSEK_DIR}"

COPY results/process_data.py /ws/results/process_data.py
COPY docker /ws/docker
RUN chmod +x /ws/docker/run_demo.bash

RUN useradd -m -s /bin/bash fact && chown -R fact:fact /ws
USER fact
CMD ["/ws/docker/run_demo.bash", "LM"]

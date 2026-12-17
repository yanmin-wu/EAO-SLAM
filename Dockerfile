# EAO-SLAM (IROS 2020): monocular semi-dense object SLAM with ensemble data association.
#
# Ubuntu 18.04 gives the library versions the code was written for (OpenCV 3.2, Eigen 3.3,
# CGAL 4.11, Boost 1.65); Pangolin v0.5 is built from source.
#
# Build:
#   docker build -t eao-slam .
#   (add --build-arg JOBS=N to change the number of parallel compile jobs, default 3)
#
# Data: the demo uses the TUM RGB-D sequence fr3_long_office_household (1.5 GB):
#   wget https://cvg.cit.tum.de/rgbd/dataset/freiburg3/rgbd_dataset_freiburg3_long_office_household.tgz
#   tar xzf rgbd_dataset_freiburg3_long_office_household.tgz -C <data>
# The offline YOLO detections (data/yolo_txts) and the ORB vocabulary are in the repository.
#
# Run the paper's full demo headless (viewers inside Xvfb); prints the object map, the
# keyframe ATE against the TUM ground truth and "[demo] RESULT: PASS|FAIL":
#   docker run --rm -v <data>:/data:ro eao-slam
# Other modes of the paper's experiments (README sections 3.1 and 3.2):
#   docker run --rm -v <data>:/data:ro eao-slam ./docker/demo/run_demo.sh EAO   # or IoU, NP, NA, LineAndiForest, iForest, None
# Keep the outputs (KeyFrameTrajectory.txt, objects.txt, slam.log):
#   docker run --rm -v <data>:/data:ro -v "$PWD/out":/out -e EAO_OUT_DIR=/out eao-slam
# Interactive viewers on a Linux X11 host:
#   xhost +local:docker
#   docker run --rm -it -e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix -v <data>:/data:ro eao-slam \
#       ./Examples/Monocular/mono_tum Full /data/rgbd_dataset_freiburg3_long_office_household
#   (the output directory must be writable by uid 1000, the image's user)
# Runs take ~1 min (EAO, 405 frames) and ~6 min (Full, 2585 frames, played back in real time).

FROM ubuntu:18.04

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates patch pkg-config \
        libopencv-dev libeigen3-dev libcgal-dev libboost-all-dev \
        liblapack-dev libblas-dev libglew-dev libgl1-mesa-dev libegl1-mesa-dev \
        libgtk2.0-dev xvfb xauth python3 python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# Pangolin v0.5 (the version used by ORB-SLAM2-era code)
RUN git clone --depth 1 --branch v0.5 https://github.com/stevenlovegrove/Pangolin.git /opt/Pangolin \
    && mkdir /opt/Pangolin/build && cd /opt/Pangolin/build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF -DBUILD_PANGOLIN_PYTHON=OFF \
    && make -j"${JOBS}" install && cd / \
    && rm -rf /opt/Pangolin && ldconfig

# Same sequence as build.sh (CMake 3.10: no -S/-B), with a bounded number of jobs.
# Some sources miss standard headers that GCC 7 no longer pulls in transitively
# (std::cout in Line3Dpp/serialization.h, std::iota in src/detect_3d_cuboid):
# docker/compat-launcher.sh force-includes them.
COPY docker/compat-launcher.sh /usr/local/bin/eao-compat-launcher
ENV EAO_CMAKE_ARGS="-DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER_LAUNCHER=/usr/local/bin/eao-compat-launcher"
COPY Thirdparty /eao/Thirdparty
RUN for d in DBoW2 g2o Line3Dpp; do \
        mkdir -p /eao/Thirdparty/$d/build && cd /eao/Thirdparty/$d/build \
        && cmake .. ${EAO_CMAKE_ARGS} \
        && make -j"${JOBS}" || exit 1; \
    done

COPY . /eao
WORKDIR /eao

# CGAL 4.11 replaces CMAKE_CXX_FLAGS (dropping -march=native, -fopenmp, -std=c++11 and the
# CARV defines) unless CGAL_DONT_OVERRIDE_CMAKE_FLAGS is set; the dropped -march=native made
# libORB_SLAM2 and libg2o disagree on Eigen alignment and crash in the first bundle adjustment.
# docker/patches/demo-fixes.patch: Shutdown() also stops the viewer thread (otherwise it never
# returns), System exposes the map for the object report, and LocalMapping takes the map-update
# lock that Tracking holds while it edits the objects (data race -> crash in object merging),
# the first-frame ground-truth lookup falls back to the nearest pose (it aborted in cv::gemm when
# the initial frame had no exact match), and EAO_SKIP_LINE3DPP=1 (set by run_demo.sh) skips the
# final Line3D++ line reconstruction, which aborts with heap corruption here.
RUN patch -p1 < docker/patches/demo-fixes.patch \
    && tar -xzf data/yolo_txts.tar.gz -C data \
    && mkdir -p build && cd build \
    && cmake .. ${EAO_CMAKE_ARGS} -DCGAL_DONT_OVERRIDE_CMAKE_FLAGS=ON \
    && make -j"${JOBS}" \
    && mkdir -p /eao/docker/demo/build && cd /eao/docker/demo/build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j"${JOBS}"

# OpenMP threads for the semi-dense mapping (nproc ignores --cpus; oversubscription slows the
# real-time playback a lot). Override with -e OMP_NUM_THREADS=N.
ENV OMP_NUM_THREADS=3

RUN useradd -m -u 1000 eao && chown -R eao:eao /eao
USER eao

CMD ["./docker/demo/run_demo.sh", "Full"]

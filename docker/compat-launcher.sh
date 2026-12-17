#!/bin/sh
# CMake compiler launcher used for every C++ target of the image (replication helper).
# * adds standard headers that some sources use without including them
#   (std::iota in src/detect_3d_cuboid, std::cout in Thirdparty/Line3Dpp/serialization.h);
# * overrides the upstream -march=native with generic x86-64 code and caps Eigen's alignment
#   at 16 bytes, as with the Eigen 3.2 the code was tested with: with Eigen 3.3 and AVX,
#   Eigen wants 32-byte aligned members that the classes here (Frame, Tracking, ...) do not
#   guarantee, and the program crashes. It also makes the image portable between CPUs.
exec "$@" -march=x86-64 -mtune=generic -include iostream -include numeric \
    -DEIGEN_MAX_ALIGN_BYTES=16 -DEIGEN_MAX_STATIC_ALIGN_BYTES=16

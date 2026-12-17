# Builds the headless demo driver against the already-built libORB_SLAM2.so (replication helper).
cmake_minimum_required(VERSION 2.8)
project(eao_demo)

set(EAO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -march=native -std=c++11 -DCOMPILEDWITHC11")
list(APPEND CMAKE_MODULE_PATH ${EAO_ROOT}/cmake_modules)

find_package(OpenCV 3.0 REQUIRED)
find_package(Eigen3 3.1.0 REQUIRED)
find_package(Pangolin REQUIRED)
find_package(OpenMP)
if(OPENMP_FOUND)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

include_directories(
  ${EAO_ROOT} ${EAO_ROOT}/include ${EIGEN3_INCLUDE_DIR} ${Pangolin_INCLUDE_DIRS}
  ${EAO_ROOT}/Thirdparty/Line3Dpp ${EAO_ROOT}/Thirdparty/Line3Dpp/build ${EAO_ROOT}/Thirdparty/EDTest)

add_executable(eao_demo eao_demo.cc)
target_link_libraries(eao_demo ${EAO_ROOT}/lib/libORB_SLAM2.so ${OpenCV_LIBS} ${Pangolin_LIBRARIES}
  boost_system boost_filesystem boost_serialization)

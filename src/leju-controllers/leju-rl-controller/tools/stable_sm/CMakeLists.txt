# Standalone offline target: reuses the platform ONNX backend, without SDK/DDS.
cmake_minimum_required(VERSION 3.16)
project(leju_stable_sm_offline LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
if(EIGEN3_INCLUDE_DIR)
  add_library(Eigen3::Eigen INTERFACE IMPORTED)
  set_target_properties(Eigen3::Eigen PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "${EIGEN3_INCLUDE_DIR}")
else()
  find_package(Eigen3 REQUIRED)
endif()
get_filename_component(RL_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
get_filename_component(PLATFORM "${RL_ROOT}/../../.." ABSOLUTE)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(ORT_NAME onnxruntime-linux-aarch64)
else()
  set(ORT_NAME onnxruntime-linux-x64-1.18.0)
endif()
set(ORT "${RL_ROOT}/3rd_party/onnxruntime_toolkit/${ORT_NAME}")
add_executable(stable_sm_offline
  ../stable_sm_offline.cpp
  ../../src/rl/stable_sm_policy.cpp
  ../../src/inference/onnxruntime_model.cpp)
target_compile_definitions(stable_sm_offline PRIVATE USE_ONNXRUNTIME)
target_include_directories(stable_sm_offline PRIVATE
  "${RL_ROOT}/include" "${ORT}/include"
  "${PLATFORM}/src/lejusdk/lejusdk-recorder/thirdparty/nlohmann-json/include")
target_link_libraries(stable_sm_offline PRIVATE Eigen3::Eigen "${ORT}/lib/libonnxruntime.so.1.18.0")

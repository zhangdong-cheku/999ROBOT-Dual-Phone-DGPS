cmake_minimum_required(VERSION 3.22)
project(orb999 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)

# build_orb.py stages the exact, patched source subset alongside this file.
set(orb "${CMAKE_CURRENT_SOURCE_DIR}/orb")
set(g2o "${orb}/Thirdparty/g2o")
configure_file("${g2o}/config.h.in" "${g2o}/config.h")
include_directories(SYSTEM ../math/eigen ../math/boost ../opencv/include)
add_compile_definitions(COMPILEDWITHC11 UNIX)
add_compile_options(-O2 -g0 -ffunction-sections -fdata-sections
    "-ffile-prefix-map=${CMAKE_CURRENT_SOURCE_DIR}/..=."
    -Wno-deprecated-declarations -Wno-inconsistent-missing-override)

file(GLOB graph "${g2o}/g2o/types/*.cpp" "${g2o}/g2o/core/*.cpp" "${g2o}/g2o/stuff/*.cpp")
list(FILTER graph EXCLUDE REGEX "/(sparse_block_matrix_test|optimization_algorithm_dogleg|se3mat)\\.cpp$")
file(GLOB vocabulary "${orb}/Thirdparty/DBoW2/*/*.cpp")
add_library(slam_support STATIC ${graph} ${vocabulary})
target_precompile_headers(slam_support PRIVATE <Eigen/Dense>)

file(GLOB engine "${orb}/src/*.cc" "${orb}/src/*.cpp" "${orb}/src/CameraModels/*.cpp")
list(FILTER engine EXCLUDE REGEX "/(FrameDrawer|MapDrawer|Viewer)\\.cc$")
add_library(orb999 SHARED orb_jni.cpp ${engine})
target_include_directories(orb999 PRIVATE "${orb}" "${orb}/include" "${orb}/include/CameraModels" "${orb}/Thirdparty/Sophus")
target_precompile_headers(orb999 PRIVATE <unistd.h> <fstream> <System.h>)
target_link_libraries(orb999 PRIVATE slam_support
    "${CMAKE_CURRENT_SOURCE_DIR}/../math/libboost_serialization.a"
    "${CMAKE_CURRENT_SOURCE_DIR}/../opencv/libopencv_java4.so" log android)
target_link_options(orb999 PRIVATE -Wl,--gc-sections -Wl,-z,max-page-size=16384 -Wl,--no-undefined)

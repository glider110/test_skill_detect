cmake_minimum_required(VERSION 3.10)
project(SimpleObstacleDetection)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找依赖
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)
find_package(Glog REQUIRED)
find_package(OpenCV REQUIRED)

# 包含目录
include_directories(
    ${PCL_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
    ${GTEST_INCLUDE_DIRS}
    ${GLOG_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/impl
)

# 链接目录
link_directories(${PCL_LIBRARY_DIRS})

# 添加定义
add_definitions(${PCL_DEFINITIONS})

# 源文件
set(SOURCES
    impl/simple_obstacle_detect.cpp
    impl/simple_obstacle_detect_para.cpp
    impl/simple_obstacle_yaml_config_loader.cpp
)

# 测试源文件
set(TEST_SOURCES
    simple_obstacle_detect_test.cpp
)

# 创建库
add_library(simple_obstacle_detection_lib ${SOURCES})
target_link_libraries(simple_obstacle_detection_lib
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
)

# 创建测试可执行文件
add_executable(simple_obstacle_detection_test ${TEST_SOURCES})
target_link_libraries(simple_obstacle_detection_test
    simple_obstacle_detection_lib
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
    GTest::gtest
    GTest::gtest_main
    glog::glog
)

# 添加测试
enable_testing()
add_test(NAME SimpleObstacleDetectorTest COMMAND simple_obstacle_detection_test)

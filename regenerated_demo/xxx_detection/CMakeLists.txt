cmake_minimum_required(VERSION 3.10)
project(xxx_detection_demo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Dependencies
find_package(PCL REQUIRED)
find_package(GTest REQUIRED)
find_package(glog REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)

add_library(xxx_detection_lib
    impl/xxx_detect.cpp
    impl/xxx_yaml_config_loader.cpp
)

target_include_directories(xxx_detection_lib
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/impl
        ${PCL_INCLUDE_DIRS}
)

target_link_libraries(xxx_detection_lib
    PUBLIC
        ${PCL_LIBRARIES}
        glog::glog
        ${OpenCV_LIBS}
)

target_compile_definitions(xxx_detection_lib PUBLIC ${PCL_DEFINITIONS})

add_executable(xxx_detection_test
    xxx_detect_test.cpp
)

target_include_directories(xxx_detection_test
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/impl
)

target_link_libraries(xxx_detection_test
    PRIVATE
        xxx_detection_lib
        GTest::gtest
        GTest::gtest_main
)

enable_testing()
add_test(NAME XxxDetectionTest COMMAND xxx_detection_test)

cmake_minimum_required(VERSION 3.5)
project(pl_control)

set(CMAKE_CXX_STANDARD 20)

add_compile_options(-Wall -Wextra -Wpedantic -Werror -Wno-unused-parameter)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

find_package(px4_ros2_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pl_msgs REQUIRED)

include_directories(${Eigen3_INCLUDE_DIRS})

add_executable(precision_land
    PrecisionLand.cpp
)

ament_target_dependencies(precision_land rclcpp Eigen3 px4_ros2_cpp pl_msgs geometry_msgs std_srvs std_msgs)

target_compile_features(precision_land PUBLIC c_std_99 cxx_std_17)

install(TARGETS precision_land DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(camera_extrinsics_test test/camera_extrinsics_test.cpp)
    target_link_libraries(camera_extrinsics_test Eigen3::Eigen)
    ament_add_gtest(continuous_condition_test test/continuous_condition_test.cpp)
    ament_add_gtest(horizontal_gains_test test/horizontal_gains_test.cpp)
    target_link_libraries(horizontal_gains_test Eigen3::Eigen)
    ament_add_gtest(delayed_target_filter_test test/delayed_target_filter_test.cpp)
    target_link_libraries(delayed_target_filter_test Eigen3::Eigen)
    ament_add_gtest(timed_vehicle_state_test test/timed_vehicle_state_test.cpp)
    target_link_libraries(timed_vehicle_state_test Eigen3::Eigen)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()

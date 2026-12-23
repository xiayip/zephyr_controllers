cmake_minimum_required(VERSION 3.16)
project(tcp_wrench_estimator LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(geometry_msgs REQUIRED)
find_package(pinocchio REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(wrench_model STATIC src/arm_model.cpp src/estimator.cpp)
target_compile_features(wrench_model PUBLIC cxx_std_17)
target_include_directories(wrench_model PUBLIC src)
target_link_libraries(wrench_model PUBLIC Eigen3::Eigen PRIVATE pinocchio::pinocchio)

add_executable(${PROJECT_NAME} src/node.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE wrench_model)
ament_target_dependencies(${PROJECT_NAME} PUBLIC
  control_msgs geometry_msgs rclcpp sensor_msgs std_msgs)
install(TARGETS ${PROJECT_NAME} DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_estimator test/test_estimator.cpp)
  target_link_libraries(test_estimator wrench_model)
endif()

ament_package()

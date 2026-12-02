cmake_minimum_required(VERSION 3.16)
project(nssur_cpp_follower)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(intersection_path_follower intersection_path_follower.cpp)
target_compile_features(intersection_path_follower PRIVATE cxx_std_17)
target_compile_options(intersection_path_follower PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(intersection_path_follower builtin_interfaces nav_msgs rclcpp std_msgs)
target_link_libraries(intersection_path_follower nlohmann_json::nlohmann_json)
install(TARGETS intersection_path_follower DESTINATION lib/${PROJECT_NAME})

ament_package()

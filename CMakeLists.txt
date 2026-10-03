cmake_minimum_required(VERSION 3.8)
project(robochief_gazebo)

find_package(ament_cmake REQUIRED)
find_package(gazebo REQUIRED)

# Gazebo model plugin: pivots a payload onto the formation's robots.
add_library(payload_mount SHARED src/payload_mount.cpp)
target_include_directories(payload_mount PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(payload_mount ${GAZEBO_LIBRARIES})
target_compile_features(payload_mount PRIVATE cxx_std_17)
install(TARGETS payload_mount LIBRARY DESTINATION lib)

install(DIRECTORY launch urdf config maps DESTINATION share/${PROJECT_NAME})

ament_package()

cmake_minimum_required(VERSION 3.20)

project(ulam
    VERSION 0.1.0
    LANGUAGES C CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

add_subdirectory(external/voxlvoxl)

# ROS-independent localizer core library
set(LOCALIZER_CORE ${PROJECT_NAME}_localizer_core)
add_library(${LOCALIZER_CORE} SHARED
    src/lio/iterated_error_state_kalman_filter.cpp
    src/lio/ulam_lio.cpp
)
# target_compile_options(${LOCALIZER_CORE} PRIVATE 
#     -O2 
#     # -march=native 
#     -ffast-math
# )
target_include_directories(${LOCALIZER_CORE} PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include/${LOCALIZER_CORE}>
)
find_package(yaml-cpp REQUIRED)
target_link_libraries(${LOCALIZER_CORE} PUBLIC yaml-cpp::yaml-cpp)
find_package(Eigen3 REQUIRED)
target_link_libraries(${LOCALIZER_CORE} PUBLIC Eigen3::Eigen)
find_package(PCL REQUIRED)
target_link_libraries(${LOCALIZER_CORE} PUBLIC pcl_common pcl_filters)
find_package(spdlog REQUIRED)
target_link_libraries(${LOCALIZER_CORE} PUBLIC spdlog::spdlog)
# find_package(voxlvoxl REQUIRED)
target_link_libraries(${LOCALIZER_CORE} PUBLIC voxlvoxl)
find_package(OpenMP REQUIRED)
target_link_libraries(${LOCALIZER_CORE} PUBLIC OpenMP::OpenMP_CXX)
install(TARGETS ${LOCALIZER_CORE}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)


# ROS wrapper
find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)

find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)
set(srv_files
    "ulam_msgs/srv/InitializeLocalizer.srv"
)
rosidl_generate_interfaces(${PROJECT_NAME}
  ${srv_files}
  DEPENDENCIES std_msgs geometry_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

set(LOCALIZER_MODULE ${PROJECT_NAME}_localizer_node)
add_executable(${LOCALIZER_MODULE}
    src/ulam_lio_node.cpp
)
target_include_directories(${LOCALIZER_MODULE} PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include/${LOCALIZER_MODULE}>
)
target_link_libraries(${LOCALIZER_MODULE} ${LOCALIZER_CORE})
target_link_libraries(${LOCALIZER_MODULE} "${cpp_typesupport_target}")
ament_target_dependencies(${LOCALIZER_MODULE}
  rclcpp
  rclcpp_components
  std_msgs
  nav_msgs
  sensor_msgs
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
)
install(TARGETS ${LOCALIZER_MODULE}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/)
ament_export_dependencies(
    rclcpp
    rclcpp_components
    std_msgs
    nav_msgs
    sensor_msgs
    geometry_msgs
    tf2_ros
    tf2_geometry_msgs
    pcl_conversions
)
ament_package()
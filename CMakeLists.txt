cmake_minimum_required(VERSION 3.8)
project(segmentation_cam)

# ── C++17 ────────────────────────────────────────────────────────────────────
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

# ── Dependencies ─────────────────────────────────────────────────────────────
find_package(ament_cmake        REQUIRED)
find_package(rclcpp             REQUIRED)
find_package(sensor_msgs        REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions    REQUIRED)
find_package(pcl_ros            REQUIRED)
find_package(PCL                REQUIRED COMPONENTS common filters segmentation)

# ── CSF ──────────────────────────────────────────────────────────────────────
find_library(CSF_LIBRARY NAMES CSF PATHS /usr/local/lib REQUIRED)
find_path(CSF_INCLUDE_DIR NAMES CSF.h PATHS /usr/local/include REQUIRED)

# ── Executable ───────────────────────────────────────────────────────────────
add_executable(ground_segmentation_node
  src/ground_segmentation_node.cpp
)

target_include_directories(ground_segmentation_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${CSF_INCLUDE_DIR}
)

target_link_libraries(ground_segmentation_node
  ${PCL_LIBRARIES}
  ${CSF_LIBRARY}
)

ament_target_dependencies(ground_segmentation_node
  rclcpp
  sensor_msgs
  visualization_msgs
  pcl_conversions
  pcl_ros
)

# ── Install ───────────────────────────────────────────────────────────────────
install(TARGETS ground_segmentation_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()

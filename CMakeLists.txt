cmake_minimum_required(VERSION 3.8)
project(segmentation_cam)

# ── C++ standard ────────────────────────────────────────────────
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -O2)
endif()

# ── ROS2 dependencies ────────────────────────────────────────────
find_package(ament_cmake     REQUIRED)
find_package(rclcpp          REQUIRED)
find_package(sensor_msgs     REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros         REQUIRED)
find_package(std_msgs REQUIRED)
# ── PCL ─────────────────────────────────────────────────────────
find_package(PCL REQUIRED COMPONENTS
  common
  io
  filters
  segmentation
  features
  search
  kdtree
)

# ── CSF (Cloth Simulation Filter) ───────────────────────────────
# مطمئن شو که CSF در این مسیر نصب شده
# اگر مسیر متفاوت است، تغییر بده
find_path(CSF_INCLUDE_DIR CSF.h
  HINTS
    /usr/local/include
    /usr/include
    ${CMAKE_SOURCE_DIR}/../CSF/src
)

find_library(CSF_LIBRARY
  NAMES CSF
  HINTS
    /usr/local/lib
    /usr/lib
    ${CMAKE_SOURCE_DIR}/../CSF/build
)

if(NOT CSF_INCLUDE_DIR OR NOT CSF_LIBRARY)
  message(FATAL_ERROR
    "CSF library not found!\n"
    "Clone and build: https://github.com/jianboqi/CSF\n"
    "Then set CSF_INCLUDE_DIR and CSF_LIBRARY manually")
endif()

message(STATUS "CSF include: ${CSF_INCLUDE_DIR}")
message(STATUS "CSF library: ${CSF_LIBRARY}")

# ── Executable ───────────────────────────────────────────────────
add_executable(ground_seg src/ground_seg.cpp)

target_include_directories(ground_seg
  PUBLIC
    ${PCL_INCLUDE_DIRS}
    ${CSF_INCLUDE_DIR}
)

target_link_libraries(ground_seg
  ${PCL_LIBRARIES}
  ${CSF_LIBRARY}
)

ament_target_dependencies(ground_seg
  rclcpp
  sensor_msgs
  pcl_conversions
  pcl_ros
  std_msgs
)

# ── Install ──────────────────────────────────────────────────────
install(TARGETS ground_seg
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

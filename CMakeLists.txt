cmake_minimum_required(VERSION 3.22)
project(segmentation_cam)

# هشدارهای کامپایلر
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# پیدا کردن وابستگی‌ها
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(CSF REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)


# include paths عمومی
include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)

link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})


add_executable(ground_segmentation_node src/ground_segmentation_node.cpp)
ament_target_dependencies(ground_segmentation_node rclcpp sensor_msgs pcl_conversions CSF   tf2
  tf2_ros
  tf2_sensor_msgs
  geometry_msgs)
target_link_libraries(ground_segmentation_node CSF)

# =========================
# Install Targets
# =========================
install(TARGETS
  ground_segmentation_node
  DESTINATION lib/${PROJECT_NAME}
)

# =========================
# Testing / Linting
# =========================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

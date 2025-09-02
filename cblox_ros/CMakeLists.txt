cmake_minimum_required(VERSION 3.15)
project(cblox_ros)

set(CMAKE_CXX_STANDARD 17)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -fPIC)
endif()
set(AMENT_ENABLE_TESTING 0)
set(CMAKE_MACOSX_RPATH 0)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies()

#############
# LIBRARIES #
#############
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/submap_server.cc
  src/active_submap_visualizer.cc
  src/trajectory_visualizer.cc
  src/submap_conversions.cc
)

############
# BINARIES #
############
set(node_plugins "")

ament_auto_add_library(tsdf_submap_server SHARED
  src/tsdf_submap_server_node.cc
)
target_link_libraries(tsdf_submap_server ${PROJECT_NAME})
rclcpp_components_register_node(tsdf_submap_server PLUGIN "cblox::TSDFSubmapServerNode" EXECUTABLE tsdf_submap_server_node EXECUTOR MultiThreadedExecutor)
set(node_plugins "${node_plugins}cblox::TSDFSubmapServerNode;$<TARGET_FILE:tsdf_submap_server_node>\n")

ament_auto_add_library(esdf_submap_server SHARED
  src/esdf_submap_server_node.cc
)
target_link_libraries(esdf_submap_server ${PROJECT_NAME})
rclcpp_components_register_node(esdf_submap_server PLUGIN "cblox::ESDFSubmapServerNode" EXECUTABLE esdf_submap_server_node EXECUTOR MultiThreadedExecutor)
set(node_plugins "${node_plugins}cblox::ESDFSubmapServerNode;$<TARGET_FILE:esdf_submap_server_node>\n")


file(GENERATE
OUTPUT
"${CMAKE_CURRENT_BINARY_DIR}/test_ament_index/$<CONFIG>/share/ament_index/resource_index/node_plugin/${PROJECT_NAME}"
CONTENT "${node_plugins}")

##########
# EXPORT #
##########

ament_auto_package()

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
)

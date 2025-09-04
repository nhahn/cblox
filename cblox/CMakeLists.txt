cmake_minimum_required(VERSION 3.15)
project(cblox)

set(CMAKE_CXX_STANDARD 14)
add_definitions(-Wall -Wextra -fPIC)

set(AMENT_ENABLE_TESTING 0)
set(CMAKE_MACOSX_RPATH 0)

# Load necessary ROS 2 packages
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)
find_package(Protobuf REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(glog REQUIRED)

ament_auto_find_build_dependencies()

############
# PROTOBUF #
############
set(PROTOBUF_COMPILE_PYTHON true)

set(PROTO_FILES
    proto/cblox/QuatTransformation.proto
    proto/cblox/Submap.proto
    proto/cblox/SubmapCollection.proto
)

# Generate C++ headers from .proto files
ament_auto_add_library(${PROJECT_NAME}_proto SHARED
  ${PROTO_FILES}
)
protobuf_generate(TARGET ${PROJECT_NAME}_proto
                  IMPORT_DIRS proto)

target_include_directories(${PROJECT_NAME}_proto PUBLIC  
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>  
  $<INSTALL_INTERFACE:include> 
)
#############
# LIBRARIES #
#############

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

ament_auto_add_library(${PROJECT_NAME}_lib SHARED
  src/core/tsdf_submap.cpp
  src/core/tsdf_esdf_submap.cpp
  src/integrator/tsdf_submap_collection_integrator.cpp
  src/utils/quat_transformation_protobuf_utils.cpp
  src/mesh/submap_mesher.cpp
  src/io/transformation_io.cpp
)

target_include_directories(${PROJECT_NAME}_lib PUBLIC  
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>  
  $<INSTALL_INTERFACE:include> 
)

target_link_libraries(${PROJECT_NAME}_lib 
  ${PROJECT_NAME}_proto
  glog::glog
)

##########
# EXPORT #
##########

install(
    DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/cblox
    DESTINATION include
)

ament_export_dependencies(ament_cmake)
ament_export_include_directories(include)
ament_export_libraries(
  ${PROJECT_NAME}_proto
  ${PROJECT_NAME}_lib
  ${Protobuf_LIBRARIES}
)
ament_auto_package()

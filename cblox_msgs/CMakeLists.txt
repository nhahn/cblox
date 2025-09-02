cmake_minimum_required(VERSION 3.5)
project(cblox_msgs)

set(CMAKE_CXX_STANDARD 17)

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# message generation
rosidl_generate_interfaces(
    ${PROJECT_NAME}
        "msg/MapHeader.msg"
        "msg/MapLayer.msg"
        "msg/MapPoseEstimate.msg"
        "msg/MapPoseUpdates.msg"
        "srv/SubmapSrv.srv"
    DEPENDENCIES 
        std_msgs 
        geometry_msgs
        voxblox_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
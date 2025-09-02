#pragma once

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <minkindr_conversions/kindr_msg.h>

#include <cblox/core/common.h>

namespace cblox {

inline void posesToMsg(const TransformationVector& pose_array,
                       geometry_msgs::msg::PoseArray* pose_array_msg_ptr) {
  CHECK_NOTNULL(pose_array_msg_ptr);
  // Converting
  for (const Transformation& submap_pose : pose_array) {
    geometry_msgs::msg::Pose pose_msg;
    tf2::poseKindrToMsg(submap_pose.cast<double>(), &pose_msg);
    pose_array_msg_ptr->poses.push_back(pose_msg);
  }
}

}  // namespace cblox

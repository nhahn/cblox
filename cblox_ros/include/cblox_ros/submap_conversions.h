#pragma once

#include <geometry_msgs/msg/pose.h>
#include <minkindr_conversions/kindr_msg.h>

#include <cblox/core/common.h>
#include <cblox/core/submap_collection.h>

#include <cblox_msgs/msg/map_pose_updates.hpp>
#include <cblox_msgs/msg/map_layer.hpp>

namespace cblox {
enum class MapLayerTypes : uint8_t { kTsdf = 0u, kEsdf = 1u };

template <typename SubmapType>
std_msgs::msg::Header generateHeaderMsg(const SubmapType& submap,
                                   const rclcpp::Time& timestamp);

template <typename SubmapType>
cblox_msgs::msg::MapHeader generateSubmapHeaderMsg(const SubmapType& submap);

template <typename SubmapType>
void serializePoseToMsg(const SubmapType& submap, cblox_msgs::msg::MapLayer* msg, const rclcpp::Time& timestamp);

template <typename SubmapType>
void serializeSubmapToMsg(const SubmapType& submap, cblox_msgs::msg::MapLayer* msg, const rclcpp::Time& timestamp);
template <>
void serializeSubmapToMsg<TsdfEsdfSubmap>(const TsdfEsdfSubmap& submap,
                                          cblox_msgs::msg::MapLayer* msg, const rclcpp::Time& timestamp);

template <typename SubmapType>
SubmapID deserializeMsgToSubmap(
    cblox_msgs::msg::MapLayer* msg_ptr,
    typename SubmapCollection<SubmapType>::Ptr submap_collection_ptr);

template <typename SubmapType>
typename SubmapType::Ptr deserializeMsgToSubmapPtr(
    cblox_msgs::msg::MapLayer* msg_ptr,
    typename SubmapCollection<SubmapType>::Ptr submap_collection_ptr);

template <typename SubmapType>
bool deserializeMsgToSubmapContent(cblox_msgs::msg::MapLayer* msg_ptr,
                                   typename SubmapType::Ptr submap_ptr);
template <>
bool deserializeMsgToSubmapContent<TsdfEsdfSubmap>(
    cblox_msgs::msg::MapLayer* msg_ptr, TsdfEsdfSubmap::Ptr submap_ptr);

void deserializeMsgToPose(const cblox_msgs::msg::MapPoseUpdates::ConstSharedPtr msg,
                          SubmapIdPoseMap* id_pose_map);

SubmapID deserializeMsgToSubmapID(cblox_msgs::msg::MapLayer* msg_ptr);

Transformation deserializeMsgToSubmapPose(cblox_msgs::msg::MapLayer* msg_ptr);

}  // namespace cblox


#include "cblox_ros/submap_conversions_inl.h"

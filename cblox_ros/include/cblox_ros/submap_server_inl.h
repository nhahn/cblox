#pragma once

#include <memory>
#include <mutex>
#include <thread>

#include <geometry_msgs/msg/pose_array.hpp>
#include <minkindr_conversions/kindr_msg.h>
#include <nav_msgs/msg/path.hpp>
#include <pcl/conversions.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <voxblox/utils/planning_utils.h>
#include <voxblox/utils/timing.h>
#include <voxblox_ros/ros_parameters.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cblox/io/submap_io.h>
#include <cblox_msgs/srv/submap_srv.hpp>

#include "cblox_ros/pointcloud_conversions.h"
#include "cblox_ros/pose_vis.h"
#include "cblox_ros/ros_params.h"
#include "cblox_ros/submap_conversions.h"

namespace cblox {

template <typename SubmapType>
SubmapServer<SubmapType>::SubmapServer(rclcpp::Node * node)
    : SubmapServer<SubmapType>(
          node,
          getSubmapConfigFromRosParam<SubmapType>(node),
          voxblox::getTsdfIntegratorConfigFromRosParam(node),
          getTsdfIntegratorTypeFromRosParam(node),
          voxblox::getMeshIntegratorConfigFromRosParam(node)) {}

template <typename SubmapType>
SubmapServer<SubmapType>::SubmapServer(
    rclcpp::Node * node,
    const typename SubmapType::Config& submap_config,
    const voxblox::TsdfIntegratorBase::Config& tsdf_integrator_config,
    const voxblox::TsdfIntegratorType& tsdf_integrator_type,
    const voxblox::MeshIntegratorConfig& mesh_config)
    : 
      node_(node),
      verbose_(false),
      world_frame_("world"),
      transformer_(node),
      color_map_(new voxblox::GrayscaleColorMap()),
      num_integrated_frames_current_submap_(0),
      num_integrated_frames_per_submap_(kDefaultNumFramesPerSubmap),
      truncation_distance_(tsdf_integrator_config.default_truncation_distance),
      min_time_between_msgs_(std::chrono::seconds(0)) {
  RCLCPP_INFO(node_->get_logger(), "Creating a TSDF Server");

  // Initial interaction with ROS
  getParametersFromRos();
  subscribeToTopics();
  advertiseTopics();

  // Creating the submap collection
  submap_collection_ptr_.reset(new SubmapCollection<SubmapType>(submap_config));

  // Creating an integrator and targetting the collection
  tsdf_submap_collection_integrator_ptr_.reset(
      new TsdfSubmapCollectionIntegrator(tsdf_integrator_config,
                                         tsdf_integrator_type,
                                         submap_collection_ptr_));

  // An object to visualize the submaps
  submap_mesher_ptr_.reset(new SubmapMesher(submap_config, mesh_config));
  std::lock_guard<std::mutex> lock(visualizer_mutex_);
  active_submap_visualizer_ptr_.reset(
      new ActiveSubmapVisualizer(mesh_config, submap_collection_ptr_));
  active_submap_visualizer_ptr_->setVerbose(verbose_);
  float opacity = 1.0;
  node_->declare_parameter("mesh_opacity", opacity);
  node_->get_parameter("mesh_opacity", opacity);
  active_submap_visualizer_ptr_->setOpacity(opacity);

  // An object to visualize the trajectory
  trajectory_visualizer_ptr_.reset(new TrajectoryVisualizer);
}

template <typename SubmapType>
void SubmapServer<SubmapType>::subscribeToTopics() {
  // Subscribing to the input pointcloud
  int pointcloud_queue_size = kDefaultPointcloudQueueSize;
  node_->declare_parameter("pointcloud_queue_size", pointcloud_queue_size);
  node_->get_parameter("pointcloud_queue_size", pointcloud_queue_size);

  pointcloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>("pointcloud", pointcloud_queue_size,
                          std::bind(&SubmapServer<SubmapType>::pointcloudCallback, this,
                                            std::placeholders::_1));

  // Subscribing to new submaps and submap pose updates
  constexpr int kQueueSize = 20;
  submap_sub_ = node_->create_subscription<cblox_msgs::msg::MapLayer>("submap_in", kQueueSize,
                          std::bind(&SubmapServer<SubmapType>::SubmapCallback, this,
                                            std::placeholders::_1));
  pose_sub_ = node_->create_subscription<cblox_msgs::msg::MapPoseUpdates>("submap_pose_in", kQueueSize,
                          std::bind(&SubmapServer<SubmapType>::PoseCallback, this,
                                            std::placeholders::_1));
}

template <typename SubmapType>
void SubmapServer<SubmapType>::advertiseTopics() {
  // Services for saving meshes to file
  generate_separated_mesh_srv_ = node_->create_service<std_srvs::srv::Empty>("generate_separated_mesh", 
    std::bind(&SubmapServer<SubmapType>::generateSeparatedMeshCallback, this, std::placeholders::_1, std::placeholders::_2));
  
  generate_combined_mesh_srv_ = node_->create_service<std_srvs::srv::Empty>("generate_combined_mesh", 
    std::bind(&SubmapServer<SubmapType>::generateCombinedMeshCallback, this, std::placeholders::_1, std::placeholders::_2));
    
  save_map_srv_ = node_->create_service<voxblox_msgs::srv::FilePath>("save_map", 
    std::bind(&SubmapServer<SubmapType>::saveMapCallback, this, std::placeholders::_1, std::placeholders::_2));
    
  load_map_srv_ = node_->create_service<voxblox_msgs::srv::FilePath>("load_map", 
    std::bind(&SubmapServer<SubmapType>::loadMapCallback, this, std::placeholders::_1, std::placeholders::_2));
    
  // Real-time publishing for rviz
  active_submap_mesh_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("separated_mesh",
                                                             1);
  submap_poses_pub_ =
      node_->create_publisher<geometry_msgs::msg::PoseArray>("submap_baseframes", 1);
  trajectory_pub_ = node_->create_publisher<nav_msgs::msg::Path>("trajectory", 1);

  // Publisher for submaps
  pose_pub_ =
      node_->create_publisher<cblox_msgs::msg::MapPoseUpdates>("submap_pose_out", 1);
  submap_pub_ =
      node_->create_publisher<cblox_msgs::msg::MapLayer>("tsdf_submap_out", 1);
  sdf_slice_pub_ =
      node_->create_publisher<visualization_msgs::msg::MarkerArray>("sdf_slice", 1);
  // Service for submaps
  publish_active_submap_srv_ = node_->create_service<cblox_msgs::srv::SubmapSrv>("publish_active_submap", 
    std::bind(&SubmapServer<SubmapType>::publishActiveSubmapCallback, this, std::placeholders::_1, std::placeholders::_2));
  
  publish_submap_poses_srv_ = node_->create_service<std_srvs::srv::Empty>("publish_submap_poses", 
    std::bind(&SubmapServer<SubmapType>::publishSubmapPosesCallback, this, std::placeholders::_1, std::placeholders::_2));

}

template <typename SubmapType>
void SubmapServer<SubmapType>::getParametersFromRos() {
  RCLCPP_DEBUG(node_->get_logger(),"Getting params from ROS");
  node_->declare_parameter("verbose", verbose_);
  node_->get_parameter("verbose", verbose_);
  node_->declare_parameter("world_frame", world_frame_);
  node_->get_parameter("world_frame", world_frame_);
  // Throttle frame integration
  double min_time_between_msgs_sec = 0.0;
  node_->declare_parameter("min_time_between_msgs_sec", min_time_between_msgs_sec);
  node_->get_parameter("min_time_between_msgs_sec", min_time_between_msgs_sec);
  min_time_between_msgs_.from_seconds(min_time_between_msgs_sec);
  node_->declare_parameter("mesh_filename", mesh_filename_);
  node_->get_parameter("mesh_filename", mesh_filename_);
  // Timed updates for submap mesh publishing.
  double update_mesh_every_n_sec = 0.0;
  node_->declare_parameter("update_mesh_every_n_sec", update_mesh_every_n_sec);
  node_->get_parameter("update_mesh_every_n_sec", update_mesh_every_n_sec);
  if (update_mesh_every_n_sec > 0.0) {
    update_mesh_timer_ = node_->create_wall_timer(std::chrono::duration<double>(update_mesh_every_n_sec),
      std::bind(&SubmapServer<SubmapType>::updateMeshEvent, this));
  }
  // Frequency of submap creation
  node_->declare_parameter("num_integrated_frames_per_submap", num_integrated_frames_per_submap_);
  node_->get_parameter("num_integrated_frames_per_submap", num_integrated_frames_per_submap_);
}

template <typename SubmapType>
void SubmapServer<SubmapType>::pointcloudCallback(
    sensor_msgs::msg::PointCloud2::UniquePtr pointcloud_msg_in) {
  // Pushing this message onto the queue for processing
  addMesageToPointcloudQueue(std::move(pointcloud_msg_in));
  // Processing messages in the queue
  servicePointcloudQueue();
}

template <typename SubmapType>
void SubmapServer<SubmapType>::addMesageToPointcloudQueue(
    sensor_msgs::msg::PointCloud2::UniquePtr pointcloud_msg_in) {
  // Pushing this message onto the queue for processing
  if ((rclcpp::Time(pointcloud_msg_in->header.stamp) - last_msg_time_ptcloud_).seconds() >
      min_time_between_msgs_.seconds()) {
    last_msg_time_ptcloud_ = rclcpp::Time(pointcloud_msg_in->header.stamp);
    pointcloud_queue_.push(std::move(pointcloud_msg_in));
  }
}

template <typename SubmapType>
void SubmapServer<SubmapType>::servicePointcloudQueue() {
  // NOTE(alexmilane): T_G_C - Transformation between Camera frame (C) and
  //                           global tracking frame (G).
  Transformation T_G_C;
  sensor_msgs::msg::PointCloud2::SharedPtr pointcloud_msg;
  bool processed_any = false;
  while (
      getNextPointcloudFromQueue(&pointcloud_queue_, &pointcloud_msg, &T_G_C)) {
    constexpr bool is_freespace_pointcloud = false;

    processPointCloudMessageAndInsert(pointcloud_msg, T_G_C,
                                      is_freespace_pointcloud);

    if (newSubmapRequired()) {
      createNewSubmap(T_G_C, pointcloud_msg->header.stamp);
    }

    trajectory_visualizer_ptr_->addPose(T_G_C);
    visualizeTrajectory();

    processed_any = true;
  }

  // Note(alex.millane): Currently the timings aren't printing. Outputs too much
  // to the console. But it is occassionally useful so I'm leaving this here.
  constexpr bool kPrintTimings = false;
  if (kPrintTimings) {
    if (processed_any) {
      RCLCPP_INFO_STREAM(node_->get_logger(),"Timings: " << std::endl << timing::Timing::Print());
    }
  }
}

template <typename SubmapType>
bool SubmapServer<SubmapType>::getNextPointcloudFromQueue(
    std::queue<sensor_msgs::msg::PointCloud2::SharedPtr>* queue,
    sensor_msgs::msg::PointCloud2::SharedPtr* pointcloud_msg, Transformation* T_G_C) {
  const size_t kMaxQueueSize = 10;
  if (queue->empty()) {
    return false;
  }
  *pointcloud_msg = queue->front();
  if (transformer_.lookupTransform((*pointcloud_msg)->header.frame_id,
                                   world_frame_,
                                   (*pointcloud_msg)->header.stamp, T_G_C)) {
    queue->pop();
    return true;
  } else {
    if (queue->size() >= kMaxQueueSize) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 60,
                         "Input pointcloud queue getting too long! Dropping "
                         "some pointclouds. Either unable to look up transform "
                         "timestamps or the processing is taking too long.");
      while (queue->size() >= kMaxQueueSize) {
        queue->pop();
      }
    }
  }
  return false;
}

template <typename SubmapType>
void SubmapServer<SubmapType>::processPointCloudMessageAndInsert(
    const sensor_msgs::msg::PointCloud2::SharedPtr& pointcloud_msg,
    const Transformation& T_G_C, const bool is_freespace_pointcloud) {
  // Convert the PCL pointcloud into our awesome format.
  Pointcloud points_C;
  Colors colors;
  convertPointcloudMsg(*color_map_, pointcloud_msg, &points_C, &colors);

  if (verbose_) {
    RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Integrating a pointcloud with %lu points.",
             points_C.size());
  }

  if (!mapIntialized()) {
    RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Initializing map.");
    intializeMap(T_G_C);
  }

  rclcpp::Time start = node_->now();
  integratePointcloud(T_G_C, points_C, colors, is_freespace_pointcloud);
  rclcpp::Time end = node_->now();
  num_integrated_frames_current_submap_++;
  if (verbose_) {
    RCLCPP_INFO(node_->get_logger(),
        "[CbloxServer] Finished integrating in %f seconds, have %lu blocks. "
        "%u frames integrated to current submap.",
        (end - start).seconds(),
        submap_collection_ptr_->getActiveTsdfMap()
            .getTsdfLayer()
            .getNumberOfAllocatedBlocks(),
        num_integrated_frames_current_submap_);
  }
}

template <typename SubmapType>
void SubmapServer<SubmapType>::integratePointcloud(
    const Transformation& T_G_C, const Pointcloud& ptcloud_C,
    const Colors& colors, const bool /*is_freespace_pointcloud*/) {
  // Note(alexmillane): Freespace pointcloud option left out for now.
  CHECK_EQ(ptcloud_C.size(), colors.size());
  tsdf_submap_collection_integrator_ptr_->integratePointCloud(T_G_C, ptcloud_C,
                                                              colors);
}

template <typename SubmapType>
void SubmapServer<SubmapType>::intializeMap(const Transformation& T_G_C) {
  // Just creates the first submap
  createNewSubmap(T_G_C, node_->now());
}

template <typename SubmapType>
bool SubmapServer<SubmapType>::newSubmapRequired() const {
  return (num_integrated_frames_current_submap_ >
          num_integrated_frames_per_submap_);
}

template <typename SubmapType>
void SubmapServer<SubmapType>::createNewSubmap(const Transformation& T_G_C,
                                               const rclcpp::Time& timestamp) {
  // finishing up the last submap
  if (!submap_collection_ptr_->empty()) {
    std::thread finish_submap_thread(
        &SubmapServer<SubmapType>::finishSubmap, this,
        submap_collection_ptr_->getActiveSubmapID());
    finish_submap_thread.detach();
  }

  // Creating the submap
  const SubmapID submap_id = submap_collection_ptr_->createNewSubmap(T_G_C);
  // Activating the submap in the frame integrator
  tsdf_submap_collection_integrator_ptr_->switchToActiveSubmap();
  // Resetting current submap counters
  num_integrated_frames_current_submap_ = 0;

  // Updating the active submap mesher
  active_submap_visualizer_ptr_->switchToActiveSubmap();

  // Publish the baseframes
  visualizeSubmapBaseframes();

  // Time the start of recording
  submap_collection_ptr_->getActiveSubmapPtr()->startMappingTime(
      timestamp.nanoseconds());

  if (verbose_) {
    RCLCPP_INFO_STREAM(node_->get_logger(), "Created a new submap with id: "
                    << submap_id << ". Total submap number: "
                    << submap_collection_ptr_->size());
  }
}

template <typename SubmapType>
void SubmapServer<SubmapType>::finishSubmap(const SubmapID submap_id) {
  if (submap_collection_ptr_->exists(submap_id)) {
    typename SubmapType::Ptr submap_ptr =
        submap_collection_ptr_->getSubmapPtr(submap_id);
    // Stopping the mapping interval.
    submap_ptr->stopMappingTime(node_->now().nanoseconds());
    // Finish submap.
    submap_ptr->finishSubmap();
    // publishing the old submap
    publishSubmap(submap_id);
    RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Finished submap %d", submap_id);
  }
}

template <typename SubmapType>
void SubmapServer<SubmapType>::visualizeSubmapMesh(const SubmapID submap_id) {
  if (active_submap_mesh_pub_->get_subscription_count() < 1) {
    return;
  }

  if (submap_collection_ptr_->getSubmapPtr(submap_id)
          ->getTsdfMapPtr()
          ->getTsdfLayerPtr()
          ->getNumberOfAllocatedBlocks() == 0) {
    RCLCPP_WARN(node_->get_logger(),"[CbloxServer] Submap %d has no allocated blocks yet to visualize",
             submap_id);
    return;
  }

  std::lock_guard<std::mutex> lock(visualizer_mutex_);
  active_submap_visualizer_ptr_->switchToSubmap(submap_id);
  active_submap_visualizer_ptr_->updateMeshLayer();
  // Getting the display mesh
  visualization_msgs::msg::Marker marker;
  active_submap_visualizer_ptr_->getDisplayMesh(&marker);
  marker.header.frame_id = world_frame_;
  visualization_msgs::msg::MarkerArray marker_array;
  marker_array.markers.push_back(marker);
  // Publishing
  active_submap_mesh_pub_->publish(marker_array);
}

template <typename SubmapType>
void SubmapServer<SubmapType>::visualizeWholeMap() {
  // Looping through the whole map, meshing and publishing.
  for (const SubmapID submap_id : submap_collection_ptr_->getIDs()) {
    visualizeSubmapMesh(submap_id);
  }
}

template <typename SubmapType>
bool SubmapServer<SubmapType>::generateSeparatedMeshCallback(
      [[maybe_unused]] std_srvs::srv::Empty::Request::SharedPtr request,     // NOLINT
      [[maybe_unused]] std_srvs::srv::Empty::Response::SharedPtr response) {  // NO LINT
  // Saving mesh to file if required
  if (!mesh_filename_.empty()) {
    // Getting the requested mesh type from the mesher
    voxblox::MeshLayer seperated_mesh_layer(
        submap_collection_ptr_->block_size());
    submap_mesher_ptr_->generateSeparatedMesh(*submap_collection_ptr_,
                                              &seperated_mesh_layer);
    bool success = outputMeshLayerAsPly(mesh_filename_, seperated_mesh_layer);
    if (success) {
      RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Output file as PLY: %s", mesh_filename_.c_str());
      return true;
    } else {
      RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Failed to output mesh as PLY: %s",
               mesh_filename_.c_str());
    }
  } else {
    RCLCPP_ERROR(node_->get_logger(),"[CbloxServer] No path to mesh specified in ros_params.");
  }
  return false;
}

template <typename SubmapType>
bool SubmapServer<SubmapType>::generateCombinedMeshCallback(
      [[maybe_unused]] std_srvs::srv::Empty::Request::SharedPtr request,     // NOLINT
      [[maybe_unused]] std_srvs::srv::Empty::Response::SharedPtr response) {  // NO LINT
  // Saving mesh to file if required
  if (!mesh_filename_.empty()) {
    // Getting the requested mesh type from the mesher
    voxblox::MeshLayer combined_mesh_layer(
        submap_collection_ptr_->block_size());
    submap_mesher_ptr_->generateCombinedMesh(*submap_collection_ptr_,
                                             &combined_mesh_layer);
    bool success = outputMeshLayerAsPly(mesh_filename_, combined_mesh_layer);
    if (success) {
      RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Output file as PLY: %s", mesh_filename_.c_str());
      return true;
    } else {
      RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Failed to output mesh as PLY: %s",
               mesh_filename_.c_str());
    }
  } else {
    RCLCPP_ERROR(node_->get_logger(),"[CbloxServer] No path to mesh specified in ros_params.");
  }
  return false;
}

template <typename SubmapType>
void SubmapServer<SubmapType>::updateMeshEvent() {
  if (mapIntialized()) {
    visualizeSubmapMesh(submap_collection_ptr_->getActiveSubmapID());
    visualizeSlice(submap_collection_ptr_->getActiveSubmapID());
  }
}

template <typename SubmapType>
void SubmapServer<SubmapType>::visualizeSubmapBaseframes() const {
  // Get poses
  TransformationVector submap_poses;
  submap_collection_ptr_->getSubmapPoses(&submap_poses);
  // Transform to message
  geometry_msgs::msg::PoseArray pose_array_msg;
  posesToMsg(submap_poses, &pose_array_msg);
  pose_array_msg.header.frame_id = world_frame_;
  // Publish
  submap_poses_pub_->publish(pose_array_msg);
}

template <typename SubmapType>
void SubmapServer<SubmapType>::visualizeTrajectory() const {
  nav_msgs::msg::Path path_msg;
  CHECK(trajectory_visualizer_ptr_);
  trajectory_visualizer_ptr_->getTrajectoryMsg(&path_msg);
  path_msg.header.frame_id = world_frame_;
  trajectory_pub_->publish(path_msg);
}

template <typename SubmapType>
bool SubmapServer<SubmapType>::saveMap(const std::string& file_path) {
  return io::SaveSubmapCollection(*submap_collection_ptr_, file_path);
}

template <typename SubmapType>
bool SubmapServer<SubmapType>::loadMap(const std::string& file_path) {
  bool success =
      io::LoadSubmapCollection<SubmapType>(file_path, &submap_collection_ptr_);
  if (success) {
    RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Successfully loaded SubmapCollection.");
    constexpr bool kVisualizeMapOnLoad = true;
    if (kVisualizeMapOnLoad) {
      RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Publishing loaded map's mesh.");
      visualizeWholeMap();
    }
  }
  return success;
}

template <typename SubmapType>
bool SubmapServer<SubmapType>::saveMapCallback(
    voxblox_msgs::srv::FilePath::Request::SharedPtr request,
    [[maybe_unused]] voxblox_msgs::srv::FilePath::Response::SharedPtr response /*response*/) {
  return saveMap(request->file_path);
}

template <typename SubmapType>
bool SubmapServer<SubmapType>::loadMapCallback(
    voxblox_msgs::srv::FilePath::Request::SharedPtr request,
    [[maybe_unused]] voxblox_msgs::srv::FilePath::Response::SharedPtr response/*response*/) {
  bool success = loadMap(request->file_path);
  return success;
}

template <typename SubmapType>
void SubmapServer<SubmapType>::publishSubmap(SubmapID submap_id) const {
  if (submap_pub_->get_subscription_count() == 0) {
    return;
  }
  if (verbose_) {
    RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Publishing submap %d", submap_id);
  }

  CHECK(submap_collection_ptr_->exists(submap_id))
      << "[CbloxServer] Submap " << submap_id << " does not exist!";
  cblox_msgs::msg::MapLayer submap_msg;
  serializeSubmapToMsg<SubmapType>(submap_collection_ptr_->getSubmap(submap_id),
                                   &submap_msg, node_->now());
  submap_pub_->publish(submap_msg);
}

template <typename SubmapType>
bool SubmapServer<SubmapType>::publishActiveSubmapCallback(
    [[maybe_unused]] cblox_msgs::srv::SubmapSrv::Request::SharedPtr request,
    cblox_msgs::srv::SubmapSrv::Response::SharedPtr response) {
  std::lock_guard<std::mutex> lock(visualizer_mutex_);

  SubmapID submap_id = submap_collection_ptr_->getActiveSubmapID();
  if (!submap_collection_ptr_->exists(submap_id)) {
    RCLCPP_ERROR(node_->get_logger(),"[CbloxServer] Active submap does not exist");
    return false;
  }
  const TsdfSubmap& submap = submap_collection_ptr_->getSubmap(submap_id);
  if (submap.getTsdfMap().getTsdfLayer().getNumberOfAllocatedBlocks() == 0) {
    if (verbose_) {
      RCLCPP_WARN(node_->get_logger(),"[CbloxServer] Active submap has no allocated blocks yet");
    }
    return false;
  }

  cblox_msgs::msg::MapLayer submap_msg;
  serializeSubmapToMsg<TsdfSubmap>(submap, &submap_msg, node_->now());
  response->submap_msg = submap_msg;
  return true;
}

template <typename SubmapType>
bool SubmapServer<SubmapType>::publishActiveSubmap() {
  if (submap_collection_ptr_->empty()) {
    RCLCPP_WARN(node_->get_logger(),"[CbloxPlanner] Active submap does not exist!");
    return false;
  }
  SubmapID submap_id = submap_collection_ptr_->getActiveSubmapID();
  submap_collection_ptr_->getSubmapPtr(submap_id)->prepareForPublish();
  publishSubmap(submap_id);
  return true;
}

template <typename SubmapType>
void SubmapServer<SubmapType>::publishSubmapPoses() const {
  if (pose_pub_->get_subscription_count() == 0) {
    return;
  }
  if (verbose_) {
    RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Publishing submap poses");
  }

  cblox_msgs::msg::MapPoseUpdates pose_msg;
  pose_msg.header.frame_id = world_frame_;
  pose_msg.header.stamp = node_->now();
  for (SubmapID submap_id : submap_collection_ptr_->getIDs()) {
    const SubmapType& submap = submap_collection_ptr_->getSubmap(submap_id);
    pose_msg.map_headers.emplace_back(
        generateSubmapHeaderMsg<SubmapType>(submap));
  }
  pose_pub_->publish(pose_msg);
}

template <typename SubmapType>
void SubmapServer<SubmapType>::PoseCallback(const cblox_msgs::msg::MapPoseUpdates::ConstSharedPtr msg) {
  if (verbose_) {
    RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Received pose update");
  }
  std::thread process_thread(&SubmapServer<SubmapType>::processPoseUpdate, this,
                             msg);
  process_thread.detach();
}

template <typename SubmapType>
void SubmapServer<SubmapType>::processPoseUpdate(
    const cblox_msgs::msg::MapPoseUpdates::ConstSharedPtr msg) {
  {
    std::lock_guard<std::mutex> lock(visualizer_mutex_);
    SubmapIdPoseMap id_pose_map;
    deserializeMsgToPose(msg, &id_pose_map);
    submap_collection_ptr_->setSubmapPoses(id_pose_map);
  }

  visualizeWholeMap();
}

template <typename SubmapType>
void SubmapServer<SubmapType>::SubmapCallback(cblox_msgs::msg::MapLayer::UniquePtr msg_in) {
  // push newest message in queue to service
  if (verbose_) {
    RCLCPP_INFO(node_->get_logger(),"[CbloxPlanner] Received submap msg");
  }
  submap_queue_.push(std::move(msg_in));

  // service message in queue
  if (!submap_queue_.empty()) {
    SubmapID submap_id = deserializeMsgToSubmap<SubmapType>(
        submap_queue_.front().get(), getSubmapCollectionPtr());
    submap_queue_.pop();
    visualizeSubmapMesh(submap_id);
  }
}

template <typename SubmapType>
bool SubmapServer<SubmapType>::publishSubmapPosesCallback(
        [[maybe_unused]] std_srvs::srv::Empty::Request::SharedPtr request,     // NOLINT
        [[maybe_unused]] std_srvs::srv::Empty::Response::SharedPtr response) {
  publishSubmapPoses();
  return true;
}

template <typename SubmapType>
void SubmapServer<SubmapType>::publishWholeMap() const {
  for (const SubmapID submap_id : submap_collection_ptr_->getIDs()) {
    publishSubmap(submap_id);
    // delay to allow for processing of sent maps
    // ros::Duration sleepy(0.1);
    // sleepy.sleep();
  }
}

template <typename SubmapType>
void SubmapServer<SubmapType>::visualizeSlice(const SubmapID submap_id) const {
  if (sdf_slice_pub_->get_subscription_count() < 1) {
    return;
  }
  if (!submap_collection_ptr_->exists(submap_id)) {
    RCLCPP_WARN(node_->get_logger(),"[CbloxServer] Submap %d does not exist.", submap_id);
    return;
  }

  if (verbose_) {
    RCLCPP_INFO(node_->get_logger(),"[CbloxServer] Visualizing ESDF slice of submap %d at height %.2f",
             submap_id, slice_height_);
  }

  visualization_msgs::msg::MarkerArray marker_array;
  visualization_msgs::msg::Marker vertex_marker;
  vertex_marker.header.frame_id = world_frame_;
  vertex_marker.ns = std::string("esdf_slice_") + std::to_string(submap_id);
  vertex_marker.ns = "esdf_slice";
  vertex_marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
  Transformation pose =
      submap_collection_ptr_->getSubmapPtr(submap_id)->getPose();
  vertex_marker.pose.orientation.w = 1.0;
  vertex_marker.scale.x =
      submap_collection_ptr_->getActiveTsdfMapPtr()->voxel_size();
  vertex_marker.scale.y = vertex_marker.scale.x;
  vertex_marker.scale.z = vertex_marker.scale.x;
  geometry_msgs::msg::Point point_msg;
  std_msgs::msg::ColorRGBA color_msg;
  color_msg.r = 0.0;
  color_msg.g = 0.0;
  color_msg.b = 0.0;
  color_msg.a = 1.0;

  // find maximum distance in SDF
  float max_dist = 0;
  typename SubmapType::Ptr submap_ptr =
      submap_collection_ptr_->getSubmapPtr(submap_id);
  voxblox::Layer<EsdfVoxel>* layer =
      submap_ptr->getEsdfMapPtr()->getEsdfLayerPtr();
  voxblox::BlockIndexList block_list;
  layer->getAllAllocatedBlocks(&block_list);

  for (const voxblox::BlockIndex& block_id : block_list) {
    if (!layer->hasBlock(block_id)) continue;
    voxblox::Block<EsdfVoxel>::Ptr block = layer->getBlockPtrByIndex(block_id);
    for (size_t voxel_id = 0; voxel_id < block->num_voxels(); voxel_id++) {
      const EsdfVoxel& voxel = block->getVoxelByLinearIndex(voxel_id);
      max_dist = std::max(max_dist, voxel.distance);
    }
  }

  // visualize SDF as colored voxel markers
  int block_num = 0;
  for (const voxblox::BlockIndex& block_id : block_list) {
    if (!layer->hasBlock(block_id)) continue;
    voxblox::Block<EsdfVoxel>::Ptr block = layer->getBlockPtrByIndex(block_id);
    for (size_t voxel_id = 0; voxel_id < block->num_voxels(); voxel_id++) {
      const EsdfVoxel& voxel = block->getVoxelByLinearIndex(voxel_id);
      voxblox::Point position =
          submap_ptr->getPose() *
          block->computeCoordinatesFromLinearIndex(voxel_id);

      if (!voxel.observed) {
        continue;
      }

      color_msg.r = 0.0;
      color_msg.g = 0.0;
      if (voxel.observed) {
        color_msg.r = std::max(
            std::min((max_dist - voxel.distance) / 2.0 / max_dist, 1.0), 0.0);
        color_msg.g = std::max(
            std::min((max_dist + voxel.distance) / 2.0 / max_dist, 1.0), 0.0);
      }

      if (std::abs(position.z() - slice_height_) <
          submap_ptr->getEsdfMapPtr()->voxel_size() / 2) {
        vertex_marker.id =
            block_num +
            voxel_id * std::pow(10, std::round(std::log10(block_list.size())));
        eigen_conversions::pointEigenToMsg(position.cast<double>(), point_msg);

        vertex_marker.points.push_back(point_msg);
        vertex_marker.colors.push_back(color_msg);
      }
    }
    block_num++;
  }

  marker_array.markers.push_back(vertex_marker);
  sdf_slice_pub_->publish(marker_array);
}
template <>
void SubmapServer<TsdfSubmap>::visualizeSlice(const SubmapID submap_id) const;

template <typename SubmapType>
TsdfMap::Ptr SubmapServer<SubmapType>::projectAndVisualizeIteratively() {
  // prep global map
  TsdfMap::Ptr projected_tsdf_map_ptr =
      std::make_shared<TsdfMap>(submap_collection_ptr_->getConfig());
  Layer<voxblox::TsdfVoxel>* combined_tsdf_layer_ptr =
      projected_tsdf_map_ptr->getTsdfLayerPtr();
  // prep visualizing
  voxblox::MeshIntegratorConfig mesh_config =
      voxblox::getMeshIntegratorConfigFromRosParam(node_);

  // Looping over the current submaps
  for (const SubmapID submap_id : submap_collection_ptr_->getIDs()) {
    // Getting the tsdf submap and its pose
    const TsdfMap& tsdf_map =
        submap_collection_ptr_->getSubmapPtr(submap_id)->getTsdfMap();
    const Transformation& T_G_S =
        submap_collection_ptr_->getSubmapPtr(submap_id)->getPose();
    // Merging layers the submap into the global layer
    mergeLayerAintoLayerB(tsdf_map.getTsdfLayer(), T_G_S,
                          combined_tsdf_layer_ptr);

    // visualize
    voxblox::MeshLayer::Ptr mesh_layer;
    mesh_layer.reset(
        new voxblox::MeshLayer(combined_tsdf_layer_ptr->block_size()));
    voxblox::MeshIntegrator<TsdfVoxel> mesh_integrator(
        mesh_config, combined_tsdf_layer_ptr, mesh_layer.get());
    constexpr bool only_mesh_updated_blocks = false;
    constexpr bool clear_updated_flag = true;
    mesh_integrator.generateMesh(only_mesh_updated_blocks, clear_updated_flag);

    visualization_msgs::msg::Marker marker;
    SubmapMesher::colorMeshLayer(voxblox::Color::Gray(), mesh_layer.get());
    const voxblox::ColorMode color_mode = voxblox::ColorMode::kLambertColor;
    voxblox::fillMarkerWithMesh(mesh_layer, color_mode, &marker);
    marker.id = submap_id;
    marker.header.frame_id = world_frame_;

    visualization_msgs::msg::MarkerArray marker_array;
    marker_array.markers.push_back(marker);
    active_submap_mesh_pub_->publish(marker_array);
  }

  // Returning the new map
  return projected_tsdf_map_ptr;
}

}  // namespace cblox

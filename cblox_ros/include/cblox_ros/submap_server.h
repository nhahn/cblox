#pragma once

#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <pcl/conversions.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <voxblox/utils/color_maps.h>
#include <voxblox_ros/transformer.h>

#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <voxblox/utils/planning_utils.h>
#include <voxblox/utils/timing.h>
#include <voxblox_ros/ros_parameters.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cblox/io/submap_io.h>
#include <cblox_msgs/srv/submap_srv.hpp>

#include <cblox/core/common.h>
#include <cblox/core/submap_collection.h>
#include <cblox/core/tsdf_submap.h>
#include <cblox/integrator/tsdf_submap_collection_integrator.h>
#include <cblox/mesh/submap_mesher.h>
#include <cblox_msgs/msg/map_layer.hpp>
#include <cblox_msgs/msg/map_pose_updates.hpp>
#include <cblox_msgs/srv/submap_srv.hpp>
#include <voxblox_msgs/srv/file_path.hpp>

#include "cblox_ros/active_submap_visualizer.h"
#include "cblox_ros/trajectory_visualizer.h"
#include "std_srvs/srv/empty.hpp"

namespace cblox {

// Default values for parameters
constexpr bool kDefaultVerbose = true;
constexpr int kDefaultNumFramesPerSubmap = 20;
constexpr double kDefaultMinTimeBetweenMsgsSec = 0.0;

// Data queue sizes
constexpr int kDefaultPointcloudQueueSize = 1;

// Receives ROS Data and produces a collection of submaps
template <typename SubmapType>
class SubmapServer {
 public:
  // Constructor
  explicit SubmapServer(rclcpp::Node * node);
  SubmapServer(
      rclcpp::Node * node,
      const typename SubmapType::Config& submap_config,
      const voxblox::TsdfIntegratorBase::Config& tsdf_integrator_config,
      const voxblox::TsdfIntegratorType& tsdf_integrator_type,
      const voxblox::MeshIntegratorConfig& mesh_config);
  virtual ~SubmapServer() {}

  // Pointcloud data subscriber
  virtual void pointcloudCallback(sensor_msgs::msg::PointCloud2::UniquePtr pointcloud_msg);

  // Saving and Loading callbacks
  bool saveMap(const std::string& file_path);
  bool loadMap(const std::string& file_path);
  bool saveMapCallback(voxblox_msgs::srv::FilePath::Request::SharedPtr request,     // NOLINT
                       voxblox_msgs::srv::FilePath::Response::SharedPtr response);  // NOLINT
  bool loadMapCallback(voxblox_msgs::srv::FilePath::Request::SharedPtr request,     // NOLINT
                       voxblox_msgs::srv::FilePath::Response::SharedPtr response);  // NOLINT

  // Update the mesh and publish for visualization
  void updateMeshEvent();

  // Access Submap Collection Pointer
  inline typename SubmapCollection<SubmapType>::Ptr getSubmapCollectionPtr()
      const {
    return submap_collection_ptr_;
  }
  inline typename SubmapCollection<SubmapType>::ConstPtr
  getSubmapCollectionConstPtr() const {
    return submap_collection_ptr_;
  }

  // Visualizing
  void visualizeSubmapMesh(const SubmapID submap_id);
  void visualizeWholeMap();
  void visualizeSubmapBaseframes() const;
  void visualizeTrajectory() const;
  void visualizeSlice(const SubmapID submap_id) const;
  TsdfMap::Ptr projectAndVisualizeIteratively();

  // Mesh output
  bool generateSeparatedMeshCallback(
      std_srvs::srv::Empty::Request::SharedPtr request,     // NOLINT
      std_srvs::srv::Empty::Response::SharedPtr response);  // NOLINT
  bool generateCombinedMeshCallback(
      std_srvs::srv::Empty::Request::SharedPtr request,     // NOLINT
      std_srvs::srv::Empty::Response::SharedPtr response);  // NOLINT

  // Submap publishing
  void SubmapCallback(cblox_msgs::msg::MapLayer::UniquePtr msg);

  // Parameters
  inline void setVerbose(bool verbose) {
    verbose_ = verbose;
    active_submap_visualizer_ptr_->setVerbose(verbose_);
  };

 protected:
  // Gets parameters
  void subscribeToTopics();
  void advertiseTopics();
  void getParametersFromRos();

  // The two actions on pointcloud callback; add message to queue for
  // processing, and process messages in the queue.
  void addMesageToPointcloudQueue(sensor_msgs::msg::PointCloud2::UniquePtr pointcloud_msg_in);
  void servicePointcloudQueue();

  // Checks if we can get the next message from queue.
  bool getNextPointcloudFromQueue(
      std::queue<sensor_msgs::msg::PointCloud2::SharedPtr>* queue,
      sensor_msgs::msg::PointCloud2::SharedPtr* pointcloud_msg, Transformation* T_G_C);

  // Pointcloud integration
  void processPointCloudMessageAndInsert(
      const sensor_msgs::msg::PointCloud2::SharedPtr& pointcloud_msg,
      const Transformation& T_G_C, const bool is_freespace_pointcloud);
  void integratePointcloud(const Transformation& T_G_C,
                           const Pointcloud& ptcloud_C, const Colors& colors,
                           const bool is_freespace_pointcloud);

  // Initializes the map
  bool mapIntialized() const { return !submap_collection_ptr_->empty(); }
  void intializeMap(const Transformation& T_G_C);

  // Submap creation
  bool newSubmapRequired() const;
  void createNewSubmap(const Transformation& T_G_C, const rclcpp::Time& timestamp);
  void finishSubmap(const SubmapID submap_id);

  // Submap pose updates
  bool publishSubmapPosesCallback( std_srvs::srv::Empty::Request::SharedPtr request,     // NOLINT
                                    std_srvs::srv::Empty::Response::SharedPtr response);
  void publishSubmapPoses() const;
  void PoseCallback(const cblox_msgs::msg::MapPoseUpdates::ConstSharedPtr msg);
  void processPoseUpdate(const cblox_msgs::msg::MapPoseUpdates::ConstSharedPtr msg);

  // Submap publishing
  void publishSubmap(SubmapID submap_id) const;
  void publishWholeMap() const;
  bool publishActiveSubmapCallback(cblox_msgs::srv::SubmapSrv::Request::SharedPtr request,
                                   cblox_msgs::srv::SubmapSrv::Response::SharedPtr response);
  bool publishActiveSubmap();

  // visualization
  float slice_height_ = 1.5;

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
  rclcpp::Subscription<cblox_msgs::msg::MapLayer>::SharedPtr submap_sub_;
  rclcpp::Subscription<cblox_msgs::msg::MapPoseUpdates>::SharedPtr pose_sub_;

  // Publishers
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr active_submap_mesh_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr submap_poses_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr  trajectory_pub_;
  rclcpp::Publisher<cblox_msgs::msg::MapLayer>::SharedPtr  submap_pub_;
  rclcpp::Publisher<cblox_msgs::msg::MapPoseUpdates>::SharedPtr  pose_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr sdf_slice_pub_;

  // Services
  
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr generate_separated_mesh_srv_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr generate_combined_mesh_srv_;
  rclcpp::Service<voxblox_msgs::srv::FilePath>::SharedPtr save_map_srv_;
  rclcpp::Service<voxblox_msgs::srv::FilePath>::SharedPtr load_map_srv_;
  rclcpp::Service<cblox_msgs::srv::SubmapSrv>::SharedPtr publish_active_submap_srv_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr publish_submap_poses_srv_;

  rclcpp::Node * node_;
  // Timers.
  rclcpp::TimerBase::SharedPtr update_mesh_timer_;

  bool verbose_;

  // Global/map coordinate frame. Will always look up TF transforms to this
  std::string world_frame_;

  // The submap collection
  std::shared_ptr<SubmapCollection<SubmapType>> submap_collection_ptr_;

  // The integrator
  std::shared_ptr<TsdfSubmapCollectionIntegrator>
      tsdf_submap_collection_integrator_ptr_;

  // For meshing the entire collection to file
  std::shared_ptr<SubmapMesher> submap_mesher_ptr_;
  std::string mesh_filename_;

  // For meshing the active layer
  std::shared_ptr<ActiveSubmapVisualizer> active_submap_visualizer_ptr_;

  // For visualizing the trajectory
  std::shared_ptr<TrajectoryVisualizer> trajectory_visualizer_ptr_;

  // Transformer object to keep track of either TF transforms or messages from a
  // transform topic.
  voxblox::Transformer transformer_;

  // The queue of unprocessed pointclouds
  std::queue<sensor_msgs::msg::PointCloud2::SharedPtr> pointcloud_queue_;

  // The queue of unprocessed submaps
  std::queue<cblox_msgs::msg::MapLayer::SharedPtr> submap_queue_;

  // Last message times for throttling input.
  rclcpp::Duration min_time_between_msgs_;
  rclcpp::Time last_msg_time_ptcloud_;

  /// Colormap to use for intensity pointclouds.
  std::unique_ptr<voxblox::ColorMap> color_map_;

  // Number of frames integrated to the current submap
  int num_integrated_frames_current_submap_;
  // The number of frames integrated into a submap before requesting a new one.
  int num_integrated_frames_per_submap_;

  // Truncation distance (stored here for visualization purposes)
  float truncation_distance_;

  std::mutex visualizer_mutex_;
};

}  // namespace cblox

#include "cblox_ros/submap_server_inl.h"

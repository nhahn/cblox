#include <cblox_ros/submap_server.h>
#include <glog/logging.h>

namespace cblox {
  class ESDFSubmapServerNode : public rclcpp::Node
  {
    public:
      std::shared_ptr<cblox::SubmapServer<cblox::TsdfEsdfSubmap>> server;
      ESDFSubmapServerNode(rclcpp::NodeOptions ops) : Node("esdf_submap_server", ops.start_parameter_event_publisher(false).start_parameter_services(false))
      {
        google::InitGoogleLogging(get_name());
        google::InstallFailureSignalHandler();
        server = std::make_shared<cblox::SubmapServer<cblox::TsdfEsdfSubmap>>(this);
      }
  };
};

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(cblox::ESDFSubmapServerNode)

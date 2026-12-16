// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <string>
#include <vector>

#include <event_detector/EventDetector.hpp>

#include <event_detector_operator_plugin/EdgeDeploymentRule.hpp>

namespace event_detector_operator_plugin {

void EdgeDeploymentRule::loadLocationParameters() {
  this->loadCommonLocationParameters();
  this->warnAboutLocationStationsWithoutTopics("pointcloud_topics");
}

void EdgeDeploymentRule::loadCommonLocationParameters() {
  this->loadRuleParameter<std::string>("communication_type", communication_type_, communication_type_);
  this->loadRuleParameter<double>("max_distance_to_start_deployment", max_distance_to_start_deployment_,
                                  max_distance_to_start_deployment_);
  this->loadRuleParameter<double>("min_distance_to_stop_deployment", min_distance_to_stop_deployment_,
                                  min_distance_to_stop_deployment_);
  this->loadRuleParameter<std::string>("location_id", location_id_, location_id_);
  this->loadRuleParameter<double>("position_location_x", position_location_x_, position_location_x_);
  this->loadRuleParameter<double>("position_location_y", position_location_y_, position_location_y_);
  this->loadRuleParameter<std::vector<std::string>>("location_stations", location_stations_, location_stations_);
  this->loadRuleParameter<std::string>("node_name_edge_server", node_name_edge_server_, node_name_edge_server_);
}

void EdgeDeploymentRule::warnAboutLocationStationsWithoutTopics(const std::string& parameter_name) {
  // the topics are looked up on demand; a misconfigured sRISU would only show up as missing inputs
  for (const auto& station : location_stations_) {
    if (getTopicsByClient(parameter_name, station).empty()) {
      RCLCPP_WARN(ed_->get_logger(), "[%s] No topics configured for station '%s' of location '%s' (parameter '%s.%s')",
                  this->getRuleName().c_str(), station.c_str(), location_id_.c_str(), parameter_name.c_str(), station.c_str());
    }
  }
}

std::vector<std::string> EdgeDeploymentRule::getEgoDataTopics(const std::string& client) const {
  return getClientDataTypeTopics(client, "perception_msgs__EgoData");
}

std::vector<std::string> EdgeDeploymentRule::getTopicsByClient(const std::string& parameter_name, const std::string& client) {
  // ROS 2 has no map parameters, but the event detector declares all parameters from the parameter file, so the
  // flattened parameter of a known client name can be read directly (default: no topics)
  std::vector<std::string> topics;
  this->loadRuleParameter<std::vector<std::string>>(parameter_name + "." + client, topics, {});
  return topics;
}

std::vector<std::string> EdgeDeploymentRule::getPointcloudTopics(const std::string& client) {
  return getTopicsByClient("pointcloud_topics", client);
}

bool EdgeDeploymentRule::isLocationStation(const std::string& client) const {
  return std::find(location_stations_.begin(), location_stations_.end(), client) != location_stations_.end();
}

bool EdgeDeploymentRule::isCommunicationTypeSupported() const {
  if (communication_type_ == "TYPE_MQTT" || communication_type_ == "TYPE_ZENOH") return true;
  RCLCPP_ERROR(ed_->get_logger(), "[%s] Unknown communication type '%s'", this->getRuleName().c_str(),
               communication_type_.c_str());
  return false;
}

ami::msg::Connection EdgeDeploymentRule::buildConnection(const std::string& source_node_id,
                                                         const std::string& target_node_id,
                                                         const std::vector<std::string>& topics,
                                                         const std::string& requester) const {
  return buildConnection(source_node_id + "/" + target_node_id, source_node_id, target_node_id, topics, topics, requester);
}

ami::msg::Connection EdgeDeploymentRule::buildConnection(const std::string& id,
                                                         const std::string& source_node_id,
                                                         const std::string& target_node_id,
                                                         const std::vector<std::string>& source_topics,
                                                         const std::vector<std::string>& target_topics,
                                                         const std::string& requester) const {
  if (source_topics.size() != target_topics.size()) {
    RCLCPP_ERROR(ed_->get_logger(), "[%s] Connection '%s': %zu source topics, but %zu target topics (mapped by index)",
                 this->getRuleName().c_str(), id.c_str(), source_topics.size(), target_topics.size());
  }

  ami::msg::Connection connection;
  connection.id = id;
  if (communication_type_ == "TYPE_MQTT") {
    connection.type = ami::msg::Connection::TYPE_MQTT;
  } else if (communication_type_ == "TYPE_ZENOH") {
    connection.type = ami::msg::Connection::TYPE_ZENOH;
  }
  connection.broker_node_id = node_name_edge_server_;
  connection.requester_ids.push_back(requester);
  connection.source_node_id = source_node_id;
  connection.target_node_id = target_node_id;
  connection.source_topics = source_topics;
  connection.target_topics = target_topics;
  return connection;
}

}  // namespace event_detector_operator_plugin

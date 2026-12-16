// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <map>
#include <string>
#include <vector>

#include <event_detector/EventDetector.hpp>

#include <event_detector_operator_plugin/rules/collective_perception/CollectivePerceptionRule.hpp>
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(event_detector_operator_plugin::CollectivePerceptionRule, event_detector::AnalysisRule)

namespace event_detector_operator_plugin {

std::string CollectivePerceptionRule::getRuleName() const { return "event_detector_operator_plugin::CollectivePerceptionRule"; }

void CollectivePerceptionRule::loadRuleParameters() { this->loadLocationParameters(); }

void CollectivePerceptionRule::evaluate() {
  rclcpp::Time evaluation_start_stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();

  // fetch list of clients with EgoData
  std::vector<std::string> ego_data_clients = buffer_->perception_msgs__EgoData.getClients();
  if (ego_data_clients.empty()) return;

  // fetch EgoData for all clients
  ed::string_map<StampedEgoData> stamped_ego_data_by_client;
  getEgoData(ego_data_clients, stamped_ego_data_by_client);

  // find requesters (e.g., approaching vehicles) in proximity of the location to evaluate whether to start/stop deployments
  std::vector<std::string> requesters_to_start_deployment;
  std::vector<std::string> requesters_to_stop_deployment;
  std::map<std::string, std::string> client_id_name;
  const auto& client_names = ed_->getConnectedClients();
  for (const auto& client : client_names) {
    client_id_name[client.id] = client.name;
  }

  for (const auto& [client_id, stamped_ego_data] : stamped_ego_data_by_client) {
    const std::string& requester = client_id_name[client_id];

    // stationary sensors at the location (e.g., roadside units) are part of the location, not requesters
    if (isLocationStation(requester)) continue;

    // compute distance between requester and location
    const auto position = perception_msgs::object_access::getPose(stamped_ego_data.msg->state).position;
    const double d = std::hypot(position.x - position_location_x_, position.y - position_location_y_);
    RCLCPP_WARN(ed_->get_logger(), "Distance between client '%s' and location '%s': %.3f m", requester.c_str(),
                location_id_.c_str(), d);

    const bool deployment_active = active_requesters_.count(requester) > 0;
    if (d <= max_distance_to_start_deployment_) {
      // start deployment if within inner distance threshold
      if (!deployment_active) requesters_to_start_deployment.push_back(requester);
    } else if (d > min_distance_to_stop_deployment_) {
      // stop deployment if outside outer distance threshold
      if (deployment_active) requesters_to_stop_deployment.push_back(requester);
    }
  }

  // start new deployments of identified requesters
  for (const auto& requester : requesters_to_start_deployment) {
    auto deployment_request = this->buildStartingDeploymentRequest(requester, evaluation_start_stamp);
    if (!deployment_request.apps.empty() || !deployment_request.connections.empty()) this->sendGoal(deployment_request);
  }

  // stop active deployments of identified requesters
  for (const auto& requester : requesters_to_stop_deployment)
    this->sendGoal(this->buildStoppingDeploymentRequest(requester, evaluation_start_stamp));
}

void CollectivePerceptionRule::getEgoData(const std::vector<std::string>& clients,
                                          ed::string_map<StampedEgoData>& stamped_ego_data_by_client) {
  for (const auto& client : clients) {
    const auto& ego_data = buffer_->perception_msgs__EgoData.get(1, client, "");
    if (!ego_data.empty()) {
      stamped_ego_data_by_client[client] = ego_data[0];
    }
  }
}

ami::action::DeploymentRequest::Goal CollectivePerceptionRule::buildStartingDeploymentRequest(
    const std::string& requester, const rclcpp::Time& evaluation_start_stamp) {
  RCLCPP_WARN(ed_->get_logger(), "[%s] Starting deployment for client '%s' in proximity of location '%s'",
              this->getRuleName().c_str(), requester.c_str(), location_id_.c_str());
  bool shutdown = false;
  auto deployment_request = this->buildDeploymentRequest(requester, evaluation_start_stamp, shutdown);
  if (!deployment_request.apps.empty() || !deployment_request.connections.empty()) active_requesters_.insert(requester);

  return deployment_request;
}

ami::action::DeploymentRequest::Goal CollectivePerceptionRule::buildStoppingDeploymentRequest(
    const std::string& requester, const rclcpp::Time& evaluation_start_stamp) {
  RCLCPP_WARN(ed_->get_logger(), "[%s] Stopping deployment for client '%s' leaving location '%s'", this->getRuleName().c_str(),
              requester.c_str(), location_id_.c_str());
  active_requesters_.erase(requester);
  bool shutdown = true;

  return this->buildDeploymentRequest(requester, evaluation_start_stamp, shutdown);
}

ami::action::DeploymentRequest::Goal CollectivePerceptionRule::buildDeploymentRequest(
    const std::string& requester, const rclcpp::Time& /*evaluation_start_stamp*/, bool shutdown) {
  // build deployment request
  ami::action::DeploymentRequest::Goal deployment;
  deployment.id = location_id_ + "/collective-perception";
  deployment.shutdown = shutdown;

  // connection: check communication type
  if (!isCommunicationTypeSupported()) return deployment;

  // Retrieve EgoData and point cloud topics of the requester
  const std::vector<std::string> requester_ego_data = getEgoDataTopics(requester);
  const std::vector<std::string> requester_pointcloud = getPointcloudTopics(requester);

  // Collective perception at the location, requested by the requester
  ami::msg::Application cp_app;
  cp_app.header.id = node_name_edge_server_ + "/" + location_id_ + "/collective_perception";
  cp_app.header.node_id = node_name_edge_server_;  // the collective perception app runs on the edge server
  cp_app.type = ami::msg::Application::TYPE_COLLECTIVE_PERCEPTION;
  auto& cp = cp_app.collective_perception_app;
  cp.location_id = location_id_;
  cp.requester_ids.push_back(requester);
  for (const auto& topic : requester_ego_data)
    cp.ego_data_topics.push_back(buildTopic(topic, "perception_msgs__EgoData", requester));
  for (const auto& topic : requester_pointcloud)
    cp.pointcloud_topics.push_back(buildTopic(topic, "sensor_msgs__PointCloud2", requester));

  // Connection from the requester to the edge server: EgoData and, if available, point clouds
  std::vector<std::string> requester_topics = requester_ego_data;
  requester_topics.insert(requester_topics.end(), requester_pointcloud.begin(), requester_pointcloud.end());
  deployment.connections.push_back(buildConnection(requester, node_name_edge_server_, requester_topics, requester));

  // Inputs of and connections from the stationary sensors at the location (rule parameter 'pointcloud_topics.<station>')
  for (const auto& station : location_stations_) {
    const std::vector<std::string> station_pointcloud = getPointcloudTopics(station);
    if (station_pointcloud.empty()) continue;
    for (const auto& topic : station_pointcloud)
      cp.location_pointcloud_topics.push_back(buildTopic(topic, "sensor_msgs__PointCloud2", station));
    deployment.connections.push_back(buildConnection(station, node_name_edge_server_, station_pointcloud, requester));
  }
  deployment.apps.push_back(cp_app);

  return deployment;
}

}  // namespace event_detector_operator_plugin

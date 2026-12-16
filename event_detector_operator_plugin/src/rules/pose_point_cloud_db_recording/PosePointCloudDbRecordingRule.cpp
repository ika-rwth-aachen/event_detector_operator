// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <limits>
#include <map>
#include <unordered_map>

#include <event_detector/EventDetector.hpp>

#include <event_detector_operator_plugin/rules/pose_point_cloud_db_recording/PosePointCloudDbRecordingRule.hpp>
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(event_detector_operator_plugin::PosePointCloudDbRecordingRule, event_detector::AnalysisRule)

namespace event_detector_operator_plugin {

std::string PosePointCloudDbRecordingRule::getRuleName() const {
  return "event_detector_operator_plugin::PosePointCloudDbRecordingRule";
}

void PosePointCloudDbRecordingRule::loadRuleParameters() {
  this->loadRuleParameter<std::string>("communication_type", communication_type_, communication_type_);
  this->loadRuleParameter<std::string>("node_name_cloud", node_name_cloud_, node_name_cloud_);
  this->loadRuleParameter<double>("max_distance_to_start_deployment", max_distance_to_start_deployment_,
                                  max_distance_to_start_deployment_);
  this->loadRuleParameter<double>("min_distance_to_stop_deployment", min_distance_to_stop_deployment_,
                                  min_distance_to_stop_deployment_);

  if (!this->isCommunicationTypeSupported()) {
    RCLCPP_ERROR(ed_->get_logger(), "[%s] Unknown communication type '%s', no recordings will be requested",
                 this->getRuleName().c_str(), communication_type_.c_str());
  }
}

void PosePointCloudDbRecordingRule::evaluate() {
  // client IDs are hashes of the client names; the client name is the node ID of the client
  std::unordered_map<std::string, std::string> client_names_by_id;
  for (const auto& client : ed_->getConnectedClients()) client_names_by_id[client.id] = client.name;

  // latest position of each client with point cloud topics (sorted by client name, so that pairs are sorted, too)
  std::map<std::string, geometry_msgs::msg::Point> position_by_client;
  for (const auto& client_id : buffer_->sensor_msgs__PointCloud2.getClients()) {
    const auto client_name_it = client_names_by_id.find(client_id);
    if (client_name_it == client_names_by_id.end()) continue;
    const auto poses = buffer_->geometry_msgs__PoseStamped.get(1, client_id, "");
    if (poses.empty()) continue;
    position_by_client[client_name_it->second] = poses[0].msg->pose.position;
  }

  // compute the distance between each pair of clients
  std::optional<double> active_pair_distance;
  std::optional<std::pair<std::string, std::string>> closest_pair;
  double closest_pair_distance = std::numeric_limits<double>::infinity();
  for (auto it1 = position_by_client.cbegin(); it1 != position_by_client.cend(); ++it1) {
    for (auto it2 = std::next(it1); it2 != position_by_client.cend(); ++it2) {
      const auto& [client1, position1] = *it1;
      const auto& [client2, position2] = *it2;
      const double distance = std::hypot(position1.x - position2.x, position1.y - position2.y);
      RCLCPP_INFO(ed_->get_logger(), "Distance between clients '%s' and '%s': %.3f m", client1.c_str(), client2.c_str(),
                  distance);

      const auto client_pair = std::make_pair(client1, client2);
      if (active_pair_ == client_pair) active_pair_distance = distance;
      if (distance < closest_pair_distance) {
        closest_pair_distance = distance;
        closest_pair = client_pair;
      }
    }
  }

  // stop the active recording once its clients moved apart, keep it in between the two distance thresholds
  if (active_pair_) {
    if (active_pair_distance && *active_pair_distance > min_distance_to_stop_deployment_) {
      RCLCPP_INFO(ed_->get_logger(), "[%s] Stopping recording of clients '%s' and '%s' (%.3f m apart)",
                  this->getRuleName().c_str(), active_pair_->first.c_str(), active_pair_->second.c_str(), *active_pair_distance);
      this->sendGoal(this->buildStoppingDeploymentRequest());
      active_pair_.reset();
    }
    return;
  }

  // start the recording of the closest pair of clients in proximity
  if (closest_pair && closest_pair_distance <= max_distance_to_start_deployment_ && this->isCommunicationTypeSupported()) {
    RCLCPP_INFO(ed_->get_logger(), "[%s] Starting recording of clients '%s' and '%s' (%.3f m apart)", this->getRuleName().c_str(),
                closest_pair->first.c_str(), closest_pair->second.c_str(), closest_pair_distance);
    this->sendGoal(this->buildStartingDeploymentRequest(closest_pair->first, closest_pair->second));
    active_pair_ = closest_pair;
  }
}

ami::action::DeploymentRequest::Goal PosePointCloudDbRecordingRule::buildStartingDeploymentRequest(
    const std::string& client1, const std::string& client2) const {
  ami::action::DeploymentRequest::Goal deployment;
  deployment.id = kDeploymentRequestId;
  deployment.shutdown = false;

  // Pose Point Cloud DB Recording application: event detector with database recording plugin on the cloud node
  ami::msg::Application application;
  application.header.id = "pose_point_cloud_db_recording";
  application.header.node_id = node_name_cloud_;
  application.type = ami::msg::Application::TYPE_POSE_POINT_CLOUD_DB_RECORDING;
  application.pose_point_cloud_db_recording_app.rules = {"recording"};

  // per client: record its poses and point clouds (topics from its client parameters) and forward them to the cloud
  for (const auto& client : {client1, client2}) {
    std::vector<std::string> topics;
    for (const std::string data_type : {"geometry_msgs__PoseStamped", "sensor_msgs__PointCloud2"}) {
      for (const auto& topic : this->getClientDataTypeTopics(client, data_type)) {
        topics.push_back(topic);
        application.pose_point_cloud_db_recording_app.topics.push_back(buildTopic(topic, data_type, client));
      }
    }
    deployment.connections.push_back(this->buildCloudConnection(client, topics));
  }
  deployment.apps.push_back(application);

  return deployment;
}

ami::action::DeploymentRequest::Goal PosePointCloudDbRecordingRule::buildStoppingDeploymentRequest() const {
  ami::action::DeploymentRequest::Goal deployment;
  deployment.id = kDeploymentRequestId;
  deployment.shutdown = true;

  return deployment;
}

ami::msg::Connection PosePointCloudDbRecordingRule::buildCloudConnection(const std::string& client,
                                                                         const std::vector<std::string>& topics) const {
  ami::msg::Connection connection;
  connection.id = client + "/" + node_name_cloud_;
  if (communication_type_ == "TYPE_MQTT") {
    connection.type = ami::msg::Connection::TYPE_MQTT;
  } else if (communication_type_ == "TYPE_ZENOH") {
    connection.type = ami::msg::Connection::TYPE_ZENOH;
  }
  connection.source_node_id = client;
  connection.target_node_id = node_name_cloud_;
  connection.source_topics = topics;
  connection.target_topics = topics;

  return connection;
}

bool PosePointCloudDbRecordingRule::isCommunicationTypeSupported() const {
  return communication_type_ == "TYPE_MQTT" || communication_type_ == "TYPE_ZENOH";
}

}  // namespace event_detector_operator_plugin

// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <etsi_its_msgs_utils/cam_access.hpp>
#include <event_detector/EventDetector.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <event_detector_operator_plugin/rules/rita_perception_on_demand/RitaPerceptionOnDemandRule.hpp>
PLUGINLIB_EXPORT_CLASS(event_detector_operator_plugin::RitaPerceptionOnDemandRule, event_detector::AnalysisRule)

namespace event_detector_operator_plugin {

std::string RitaPerceptionOnDemandRule::getRuleName() const {
  return "event_detector_operator_plugin::RitaPerceptionOnDemandRule";
}

void RitaPerceptionOnDemandRule::onInitialize() { this->OperatorRule::onInitialize(); }

void RitaPerceptionOnDemandRule::loadRuleParameters() {
  this->loadRuleParameter<int64_t>("target_station_id", target_station_id_, target_station_id_);
  this->loadRuleParameter<std::vector<std::string>>("risu_profile_ids", risu_profile_ids_, risu_profile_ids_);
}

void RitaPerceptionOnDemandRule::evaluate() {
  // fetch list of CAM clients
  const auto cam_clients = buffer_->etsi_its_cam_msgs__CAM.getClients();
  if (cam_clients.empty()) return;

  for (const auto& client : cam_clients) {
    const auto& stamped_cams = buffer_->etsi_its_cam_msgs__CAM.get(1, client, "");
    if (stamped_cams.empty()) continue;

    const auto& cam_msg = stamped_cams.front().msg;
    const uint32_t station_id = etsi_its_cam_msgs::access::getStationID(*cam_msg);
    const geometry_msgs::msg::PointStamped position = etsi_its_cam_msgs::access::getUTMPosition(*cam_msg);

    RCLCPP_DEBUG(ed_->get_logger(), "[%s] CAM from station %u for client '%s' at UTM (%.3f, %.3f, %.3f)",
                 this->getRuleName().c_str(), station_id, client.c_str(), position.point.x, position.point.y, position.point.z);

    if (static_cast<int64_t>(station_id) != target_station_id_) continue;

    if (deployment_requested_) {
      RCLCPP_DEBUG(ed_->get_logger(), "[%s] Deployment already requested for target station %u", this->getRuleName().c_str(),
                   station_id);
      return;
    }

    uint64_t generation_delta_time = etsi_its_cam_msgs::access::getGenerationDeltaTimeValue(*cam_msg);
    uint64_t unix_stamp_from_generation_delta_time = etsi_its_cam_msgs::access::getUnixNanosecondsFromGenerationDeltaTime(
        etsi_its_cam_msgs::access::getGenerationDeltaTime(*cam_msg), ed_->now().nanoseconds());

    RCLCPP_INFO_STREAM(ed_->get_logger(), "[RITACoopPerception] ED - Received CAM from connected vehicle (Generation Delta Time: "
                                              << generation_delta_time
                                              << ", Unix from Generation Delta Time: " << unix_stamp_from_generation_delta_time
                                              << ") - timestamp: " << ed_->now().nanoseconds());

    auto deployment_request = this->buildDeploymentRequest(station_id, position);

    RCLCPP_INFO(ed_->get_logger(), "[%s] Target station %u detected via CAM on client '%s'. Sending deployment request '%s'.",
                this->getRuleName().c_str(), station_id, client.c_str(), deployment_request.id.c_str());

    this->sendGoal(deployment_request);

    RCLCPP_INFO_STREAM(ed_->get_logger(),
                       "[RITACoopPerception] ED - Action Goal is sent - timestamp: " << ed_->now().nanoseconds());

    deployment_requested_ = true;
    return;
  }
}

ami::action::DeploymentRequest::Goal RitaPerceptionOnDemandRule::buildDeploymentRequest(
    uint32_t station_id, const geometry_msgs::msg::PointStamped& position [[maybe_unused]]) const {
  ami::action::DeploymentRequest::Goal deployment;
  deployment.id = "rita-intersection-perception-cam-station-id-" + std::to_string(station_id);
  deployment.shutdown = false;

  // create deployment of RITA perception on-demand application
  ami::msg::Application app;
  app.header.id = "rita-intersection-perception-cam-station-id-" + std::to_string(station_id);
  app.type = ami::msg::Application::TYPE_RITA_PERCEPTION_ON_DEMAND;
  app.rita_perception_on_demand_app.srisu_profile_ids = risu_profile_ids_;
  deployment.apps.push_back(app);

  return deployment;
}

}  // namespace event_detector_operator_plugin

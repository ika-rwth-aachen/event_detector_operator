// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <GeographicLib/UTMUPS.hpp>
#include <etsi_its_msgs_utils/cam_access.hpp>
#include <event_detector/EventDetector.hpp>

#include <event_detector_operator_plugin/eval_log.hpp>
#include <event_detector_operator_plugin/rules/cooperative_perception_planning/CooperativePerceptionPlanningRule.hpp>
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(event_detector_operator_plugin::CooperativePerceptionPlanningRule, event_detector::AnalysisRule)

namespace event_detector_operator_plugin {

namespace {

using eval_log::jsonEscape;

const std::string kRequesterPlaceholder = "{requester}";

}  // namespace

std::string CooperativePerceptionPlanningRule::getRuleName() const {
  return "event_detector_operator_plugin::CooperativePerceptionPlanningRule";
}

void CooperativePerceptionPlanningRule::loadRuleParameters() {
  this->loadCommonLocationParameters();
  this->loadRuleParameter<std::string>("node_name_collective", node_name_collective_, node_name_collective_);
  this->loadRuleParameter<std::string>("cpm_topic_pattern", cpm_topic_pattern_, cpm_topic_pattern_);
  this->loadRuleParameter<std::string>("route_topic_pattern", route_topic_pattern_, route_topic_pattern_);
  this->loadRuleParameter<std::string>("trajectory_topic_pattern", trajectory_topic_pattern_, trajectory_topic_pattern_);
  this->loadRuleParameter<int>("utm_zone", utm_zone_, utm_zone_);
  this->loadRuleParameter<bool>("utm_northp", utm_northp_, utm_northp_);

  // checks of the configuration (errors only show up later as wrong or missing deployments)
  this->warnAboutLocationStationsWithoutTopics("object_list_topics");
  for (const auto& [name, pattern] :
       {std::make_pair("cpm_topic_pattern", cpm_topic_pattern_), std::make_pair("route_topic_pattern", route_topic_pattern_),
        std::make_pair("trajectory_topic_pattern", trajectory_topic_pattern_)}) {
    if (pattern.find(kRequesterPlaceholder) == std::string::npos) {
      RCLCPP_WARN(ed_->get_logger(), "[%s] Parameter '%s' ('%s') does not contain '%s': all requesters share the same topic",
                  this->getRuleName().c_str(), name, pattern.c_str(), kRequesterPlaceholder.c_str());
    }
  }
  if (max_distance_to_start_deployment_ > min_distance_to_stop_deployment_) {
    RCLCPP_WARN(ed_->get_logger(),
                "[%s] 'max_distance_to_start_deployment' (%.1f m) is larger than 'min_distance_to_stop_deployment' (%.1f m): "
                "requesters in between are started and stopped alternately",
                this->getRuleName().c_str(), max_distance_to_start_deployment_, min_distance_to_stop_deployment_);
  }
  if (utm_zone_ < GeographicLib::UTMUPS::MINUTMZONE || utm_zone_ > GeographicLib::UTMUPS::MAXUTMZONE) {
    RCLCPP_ERROR(ed_->get_logger(), "[%s] Invalid UTM zone %d (parameter 'utm_zone')", this->getRuleName().c_str(), utm_zone_);
  }

  RCLCPP_INFO(ed_->get_logger(),
              "[%s] Location '%s' at UTM %d%s (%.3f, %.3f) on edge server '%s', start below %.1f m, stop above %.1f m, "
              "requester data on node '%s'",
              this->getRuleName().c_str(), location_id_.c_str(), utm_zone_, utm_northp_ ? "N" : "S", position_location_x_,
              position_location_y_, node_name_edge_server_.c_str(), max_distance_to_start_deployment_,
              min_distance_to_stop_deployment_, node_name_collective_.empty() ? "<requester>" : node_name_collective_.c_str());
}

void CooperativePerceptionPlanningRule::evaluate() {
  // fetch list of clients with CAMs
  const std::vector<std::string> cam_client_ids = buffer_->etsi_its_cam_msgs__CAM.getClients();
  if (cam_client_ids.empty()) return;

  // client IDs are hashes of the client names; the client name is the requester ID
  std::unordered_map<std::string, std::string> client_names_by_id;
  for (const auto& client : ed_->getConnectedClients()) client_names_by_id[client.id] = client.name;

  // decide per requester (e.g., connected vehicle) whether to start or stop its request, based on the distance between
  // its latest CAM and the location (hysteresis between the start and the stop distance)
  std::vector<Decision> decisions;
  for (const auto& client_id : cam_client_ids) {
    const auto client_name_it = client_names_by_id.find(client_id);
    if (client_name_it == client_names_by_id.end()) continue;
    const std::string& requester = client_name_it->second;

    // stationary sensors at the location (e.g., roadside units) are part of the location, not requesters
    if (isLocationStation(requester)) continue;

    // latest CAM of the requester
    const auto stamped_cams = buffer_->etsi_its_cam_msgs__CAM.get(1, client_id, "");
    if (stamped_cams.empty()) continue;
    const auto& stamped_cam = stamped_cams.back();
    const auto& cam = *stamped_cam.msg;

    // compute distance between requester and location
    double x = 0.0;
    double y = 0.0;
    if (!getUtmPosition(cam, x, y)) continue;
    const double distance = std::hypot(x - position_location_x_, y - position_location_y_);
    RCLCPP_DEBUG(ed_->get_logger(), "[%s] Distance between requester '%s' and location '%s': %.3f m", this->getRuleName().c_str(),
                 requester.c_str(), location_id_.c_str(), distance);

    const bool active = active_requesters_.count(requester) > 0;
    const bool start = !active && distance <= max_distance_to_start_deployment_;
    const bool stop = active && distance > min_distance_to_stop_deployment_;
    if (!start && !stop) continue;
    decisions.push_back(Decision{requester, stop, distance, stamped_cam.stamp,
                                 static_cast<uint32_t>(etsi_its_cam_msgs::access::getStationID(cam)),
                                 static_cast<uint16_t>(etsi_its_cam_msgs::access::getGenerationDeltaTimeValue(cam))});
  }

  // send one deployment request (or shutdown) per decision; sorted for a reproducible order
  std::sort(decisions.begin(), decisions.end(), [](const Decision& a, const Decision& b) { return a.requester < b.requester; });
  for (const auto& decision : decisions) {
    const auto deployment_request = this->buildDeploymentRequest(decision.requester, decision.shutdown);
    if (!deployment_request) continue;

    RCLCPP_INFO(ed_->get_logger(), "[%s] Requester '%s' %s location '%s' (%.1f m): %s request for '%s'",
                this->getRuleName().c_str(), decision.requester.c_str(), decision.shutdown ? "left" : "entered",
                location_id_.c_str(), decision.distance, decision.shutdown ? "withdrawing" : "sending",
                deployment_request->id.c_str());
    // the decision ID links the decision to the goal ID of the action goal (logged with the goal response)
    const std::string decision_id = eval_log::generateUuid();
    this->logDecision(decision, decision_id);

    if (decision.shutdown) {
      active_requesters_.erase(decision.requester);
    } else {
      active_requesters_.insert(decision.requester);
    }
    this->sendGoal(*deployment_request, decision_id);
  }
}

bool CooperativePerceptionPlanningRule::getUtmPosition(const etsi_its_cam_msgs::msg::CAM& cam, double& x, double& y) const {
  const auto& reference_position = cam.cam.cam_parameters.basic_container.reference_position;
  if (reference_position.latitude.value == etsi_its_cam_msgs::msg::Latitude::UNAVAILABLE ||
      reference_position.longitude.value == etsi_its_cam_msgs::msg::Longitude::UNAVAILABLE) {
    RCLCPP_WARN_THROTTLE(ed_->get_logger(), *ed_->get_clock(), 5000, "[%s] CAM of station %u without position",
                         this->getRuleName().c_str(), cam.header.station_id.value);
    return false;
  }

  try {
    int zone = 0;
    bool northp = true;
    const geometry_msgs::msg::PointStamped position = etsi_its_cam_msgs::access::getUTMPosition(cam, zone, northp);
    x = position.point.x;
    y = position.point.y;

    // the standard zone of a position close to a zone border may differ from the zone of the location
    if (zone != utm_zone_ || northp != utm_northp_) {
      int zone_out = 0;
      GeographicLib::UTMUPS::Transfer(zone, northp, position.point.x, position.point.y, utm_zone_, utm_northp_, x, y, zone_out);
    }
  } catch (const std::exception& e) {
    RCLCPP_WARN_THROTTLE(ed_->get_logger(), *ed_->get_clock(), 5000,
                         "[%s] Failed to convert the position of the CAM of station %u to UTM zone %d: %s",
                         this->getRuleName().c_str(), cam.header.station_id.value, utm_zone_, e.what());
    return false;
  }

  return true;
}

std::optional<ami::action::DeploymentRequest::Goal> CooperativePerceptionPlanningRule::buildDeploymentRequest(
    const std::string& requester, bool shutdown) {
  // connection: check communication type
  if (!isCommunicationTypeSupported()) return std::nullopt;

  // CAM topic of the requester: the topic the event detector subscribes to
  const std::vector<std::string> cam_topics = getClientDataTypeTopics(requester, "etsi_its_cam_msgs__CAM");
  if (cam_topics.empty()) {
    RCLCPP_ERROR(ed_->get_logger(), "[%s] No CAM topic configured for client '%s'", this->getRuleName().c_str(),
                 requester.c_str());
    return std::nullopt;
  }
  if (cam_topics.size() > 1) {
    RCLCPP_WARN(ed_->get_logger(), "[%s] %zu CAM topics configured for client '%s', requesting only '%s'",
                this->getRuleName().c_str(), cam_topics.size(), requester.c_str(), cam_topics.front().c_str());
  }

  // topics of the requester, published on the node of the requester (e.g., the collective node of all connected
  // vehicles); the trajectory is published on the edge server
  const std::string requester_node = getRequesterNode(requester);
  const ami::msg::Topic cam_topic = buildTopic(cam_topics.front(), "etsi_its_cam_msgs__CAM", requester_node);
  const ami::msg::Topic cpm_topic =
      buildTopic(formatTopic(cpm_topic_pattern_, requester), "etsi_its_cpm_ts_msgs__CollectivePerceptionMessage", requester_node);
  const ami::msg::Topic route_topic =
      buildTopic(formatTopic(route_topic_pattern_, requester), "route_planning_msgs__Route", requester_node);
  const ami::msg::Topic trajectory_topic = buildTopic(formatTopic(trajectory_topic_pattern_, requester),
                                                      "trajectory_planning_msgs__Trajectory", node_name_edge_server_);

  // create deployment request
  ami::action::DeploymentRequest::Goal deployment;
  deployment.id = getDeploymentRequestId();
  deployment.shutdown = shutdown;

  // connections: one per requester and direction, with the requester in the ID, since the data of all requesters may
  // be published on the same node; CAMs and CPMs reach the edge server independently of the deployment
  deployment.connections.push_back(buildConnection(requester + "/" + node_name_edge_server_, requester_node,
                                                   node_name_edge_server_, {route_topic.topic_name}, {route_topic.topic_name},
                                                   requester));
  deployment.connections.push_back(buildConnection(node_name_edge_server_ + "/" + requester, node_name_edge_server_,
                                                   requester_node, {trajectory_topic.topic_name}, {trajectory_topic.topic_name},
                                                   requester));

  // application: cooperative perception and planning at the location, requested by the requester
  ami::msg::Application app;
  app.header.id = node_name_edge_server_ + "/" + location_id_ + "/cooperative_perception_planning";
  app.header.node_id = node_name_edge_server_;
  app.type = ami::msg::Application::TYPE_COOPERATIVE_PERCEPTION_PLANNING;
  auto& cpp_app = app.cooperative_perception_planning_app;
  cpp_app.location_id = location_id_;
  cpp_app.requester_ids.push_back(requester);
  cpp_app.input_cam_topics.push_back(cam_topic);
  cpp_app.input_cpm_topics.push_back(cpm_topic);
  cpp_app.input_route_topics.push_back(route_topic);
  cpp_app.output_trajectory_topics.push_back(trajectory_topic);

  // application inputs: object lists of the stationary sensors at the location (rule parameter
  // 'object_list_topics.<station>')
  for (const auto& station : location_stations_) {
    for (const auto& topic : getTopicsByClient("object_list_topics", station))
      cpp_app.location_object_list_topics.push_back(buildTopic(topic, "perception_msgs__ObjectList", station));
  }
  deployment.apps.push_back(app);

  return deployment;
}

std::string CooperativePerceptionPlanningRule::getDeploymentRequestId() const {
  return location_id_ + "/cooperative-perception-planning";
}

std::string CooperativePerceptionPlanningRule::getRequesterNode(const std::string& requester) const {
  return node_name_collective_.empty() ? requester : node_name_collective_;
}

std::string CooperativePerceptionPlanningRule::formatTopic(const std::string& pattern, const std::string& requester) {
  std::string topic = pattern;
  for (size_t pos = topic.find(kRequesterPlaceholder); pos != std::string::npos;
       pos = topic.find(kRequesterPlaceholder, pos + requester.size())) {
    topic.replace(pos, kRequesterPlaceholder.size(), requester);
  }
  return topic;
}

void CooperativePerceptionPlanningRule::logDecision(const Decision& decision, const std::string& decision_id) const {
  const int64_t wall_time_ns = eval_log::wallTimeNs();

  std::ostringstream line;
  line << std::fixed << std::setprecision(3) << "[EVAL] {\"event\": \"ed_decision\"" << ", \"node\": \""
       << jsonEscape(ed_->get_fully_qualified_name()) << "\"" << ", \"rule\": \"" << jsonEscape(this->getRuleName()) << "\""
       << ", \"decision_id\": \"" << jsonEscape(decision_id) << "\"" << ", \"deployment_request_id\": \""
       << jsonEscape(getDeploymentRequestId()) << "\"" << ", \"location_id\": \"" << jsonEscape(location_id_) << "\""
       << ", \"edge_node_id\": \"" << jsonEscape(node_name_edge_server_) << "\"" << ", \"requester_id\": \""
       << jsonEscape(decision.requester) << "\"" << ", \"decision\": \"" << (decision.shutdown ? "stop" : "start") << "\""
       << ", \"distance_m\": " << decision.distance << ", \"max_distance_to_start_m\": " << max_distance_to_start_deployment_
       << ", \"min_distance_to_stop_m\": " << min_distance_to_stop_deployment_ << ", \"station_id\": " << decision.station_id
       << ", \"generation_delta_time_ms\": " << decision.generation_delta_time
       << ", \"cam_stamp_ns\": " << decision.cam_stamp.nanoseconds() << ", \"ros_time_ns\": " << ed_->now().nanoseconds()
       << ", \"wall_time_ns\": " << wall_time_ns << "}";
  RCLCPP_INFO(ed_->get_logger(), "%s", line.str().c_str());
}

}  // namespace event_detector_operator_plugin

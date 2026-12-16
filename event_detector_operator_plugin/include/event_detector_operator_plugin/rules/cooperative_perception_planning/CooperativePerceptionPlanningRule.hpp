// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <etsi_its_cam_msgs/msg/cam.hpp>

#include <event_detector_operator_plugin/EdgeDeploymentRule.hpp>
#include <event_detector_operator_plugin/common.hpp>

namespace event_detector_operator_plugin {

/**
 * @brief Requests the Cooperative Perception and Planning application at a location for connected vehicles whose CAMs
 * place them inside a geofence around the location (start below 'max_distance_to_start_deployment', stop above
 * 'min_distance_to_stop_deployment').
 *
 * Every connected vehicle is a client of the event detector with its CAM topic; the client name is the requester ID.
 * Per requester, the deployment request contains the application (CAM, CPM, route, and trajectory topics of the
 * requester; object lists of the sRISUs of the location) and two connections with the requester ID in their ID: the
 * route from the requester's node to the edge server ('<requester>/<edge>') and the trajectory back
 * ('<edge>/<requester>').
 */
class CooperativePerceptionPlanningRule : public EdgeDeploymentRule {
 public:
  /**
   * @brief Returns the name of the rule.
   *
   * @return rule name
   */
  std::string getRuleName() const override;

  /**
   * @brief Loads the location parameters shared by all edge deployment rules (see EdgeDeploymentRule) and the
   * parameters of this rule, and checks the configuration.
   */
  void loadRuleParameters() override;

 protected:
  /**
   * @brief Decision of the rule for one requester in one evaluation.
   */
  struct Decision {
    std::string requester;           ///< requester ID (client name)
    bool shutdown;                   ///< true: stop (requester left the geofence), false: start
    double distance;                 ///< distance between requester and location in meters
    rclcpp::Time cam_stamp;          ///< buffer stamp of the CAM (receive time, the CAM has no header)
    uint32_t station_id;             ///< ETSI station ID of the CAM
    uint16_t generation_delta_time;  ///< generation delta time of the CAM (ms, modulo 65536)
  };

  /**
   * @brief Evaluates the distance between the latest CAM of each requester and the location, logs each decision, and
   * sends the deployment request (or its shutdown) of each requester entering (or leaving) the geofence.
   */
  void evaluate() override;

  /**
   * @brief Computes the position of the CAM's reference position in the configured UTM zone.
   *
   * @param cam CAM
   * @param x easting in meters
   * @param y northing in meters
   * @return true if the position is available and valid
   */
  bool getUtmPosition(const etsi_its_cam_msgs::msg::CAM& cam, double& x, double& y) const;

  /**
   * @brief Builds the deployment request (or its shutdown) for a requester.
   *
   * @param requester requester ID (client name)
   * @param shutdown whether to withdraw the request of the requester
   * @return deployment request, or nothing if the configuration of the requester is incomplete (error is logged)
   */
  std::optional<ami::action::DeploymentRequest::Goal> buildDeploymentRequest(const std::string& requester, bool shutdown);

  /**
   * @brief Returns the ID of the deployment request ('<location_id>/cooperative-perception-planning').
   */
  std::string getDeploymentRequestId() const;

  /**
   * @brief Returns the node publishing the data of a requester ('node_name_collective', or the requester itself if
   * that parameter is empty).
   *
   * @param requester requester ID
   * @return node ID
   */
  std::string getRequesterNode(const std::string& requester) const;

  /**
   * @brief Replaces the placeholder '{requester}' in a topic pattern.
   *
   * @param pattern topic pattern
   * @param requester requester ID
   * @return topic name
   */
  static std::string formatTopic(const std::string& pattern, const std::string& requester);

  /**
   * @brief Logs a decision as structured line (prefix '[EVAL]', followed by one JSON object) for the evaluation.
   *
   * @param decision decision
   * @param decision_id ID of the decision (random UUID); the goal response line of the deployment request carries the
   * same ID and the goal ID
   */
  void logDecision(const Decision& decision, const std::string& decision_id) const;

 protected:
  /**
   * @brief Node publishing the data of all requesters (rule parameter 'node_name_collective'; empty: the requester)
   */
  std::string node_name_collective_ = "collective";

  /**
   * @brief CPM topic of a requester (rule parameter 'cpm_topic_pattern'; '{requester}' is replaced by the requester)
   */
  std::string cpm_topic_pattern_ = "/{requester}/cpm";

  /**
   * @brief Route topic of a requester (rule parameter 'route_topic_pattern')
   */
  std::string route_topic_pattern_ = "/{requester}/route";

  /**
   * @brief Trajectory topic of a requester (rule parameter 'trajectory_topic_pattern')
   */
  std::string trajectory_topic_pattern_ = "/{requester}/trajectory";

  /**
   * @brief UTM zone of the position of the location (rule parameter 'utm_zone')
   */
  int utm_zone_ = 32;

  /**
   * @brief Hemisphere of the position of the location (rule parameter 'utm_northp'; true: north)
   */
  bool utm_northp_ = true;

  /**
   * @brief Requesters with an active deployment request
   */
  std::set<std::string> active_requesters_;
};

}  // namespace event_detector_operator_plugin

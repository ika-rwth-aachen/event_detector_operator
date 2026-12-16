// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <chrono>
#include <set>
#include <string>
#include <vector>

#include <event_detector_operator_plugin/EdgeDeploymentRule.hpp>
#include <event_detector_operator_plugin/common.hpp>
#include <perception_msgs_utils/object_access.hpp>

namespace event_detector_operator_plugin {

/**
 * @brief Requests the Cooperative Trajectory Planning application at a location for connected vehicles whose EgoData
 * places them close to the location.
 *
 * Per requester, the deployment request contains the application (cooperative trajectory planning on the edge server)
 * and the connections forwarding the EgoData and route of the requester and the point clouds of the sRISUs of the
 * location to the edge server and the planned trajectory back to the requester.
 */
class CooperativeTrajectoryPlanningRule : public EdgeDeploymentRule {
 public:
  /**
   * @brief Returns the name of the rule.
   *
   * @return rule name
   */
  std::string getRuleName() const override;

  /**
   * @brief Loads the location parameters shared by all edge deployment rules (see EdgeDeploymentRule).
   */
  void loadRuleParameters() override;

 protected:
  /**
   * @brief Evaluates the distance between each requester and the location and starts or stops the deployments of the
   * requesters (start below 'max_distance_to_start_deployment', stop above 'min_distance_to_stop_deployment').
   */
  void evaluate() override;

  /**
   * @brief Fetches the latest EgoData of each client from the buffer.
   *
   * @param clients client IDs
   * @param stamped_ego_data_by_client latest EgoData by client ID (clients without EgoData are omitted)
   */
  void getEgoData(const std::vector<std::string>& clients, ed::string_map<StampedEgoData>& stamped_ego_data_by_client);

  /**
   * @brief Builds the deployment request of a requester entering the location and marks the requester as active.
   *
   * @param requester requester ID (client name)
   * @param evaluation_start_stamp start time of the evaluation
   * @return deployment request
   */
  ami::action::DeploymentRequest::Goal buildStartingDeploymentRequest(const std::string& requester,
                                                                      const rclcpp::Time& evaluation_start_stamp);

  /**
   * @brief Builds the shutdown request of a requester leaving the location and marks the requester as inactive.
   *
   * @param requester requester ID (client name)
   * @param evaluation_start_stamp start time of the evaluation
   * @return shutdown request
   */
  ami::action::DeploymentRequest::Goal buildStoppingDeploymentRequest(const std::string& requester,
                                                                      const rclcpp::Time& evaluation_start_stamp);

  /**
   * @brief Builds the deployment request (or its shutdown) of a requester: the Cooperative Trajectory Planning application on the edge server and the connections of its inputs and output.
   *
   * @param requester requester ID (client name)
   * @param evaluation_start_stamp start time of the evaluation
   * @param shutdown whether to withdraw the request of the requester
   * @return deployment request (without applications and connections if the configuration is invalid)
   */
  ami::action::DeploymentRequest::Goal buildDeploymentRequest(const std::string& requester,
                                                              const rclcpp::Time& evaluation_start_stamp,
                                                              bool shutdown);

 protected:
  /**
   * @brief Requesters with an active deployment request
   */
  std::set<std::string> active_requesters_;
};

}  // namespace event_detector_operator_plugin

// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <etsi_its_cam_msgs/msg/cam.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>

#include <event_detector_operator_plugin/OperatorRule.hpp>
#include <event_detector_operator_plugin/common.hpp>

namespace event_detector_operator_plugin {

/**
 * @brief Requests the RITA Perception On Demand application once a CAM of the configured station ID is received.
 */
class RitaPerceptionOnDemandRule : public OperatorRule {
 public:
  /**
   * @brief Returns the name of the rule.
   *
   * @return rule name
   */
  std::string getRuleName() const override;

  /**
   * @brief Initializes the rule (creates the action client of the base class).
   */
  void onInitialize() override;

  /**
   * @brief Loads the target station ID and the sRISU profile IDs.
   */
  void loadRuleParameters() override;

 protected:
  /**
   * @brief Checks the latest CAM of each client for the target station ID and sends the deployment request once.
   */
  void evaluate() override;

  /**
   * @brief Build deployment request for the matched station ID.
   *
   * @param station_id matched station ID
   * @param position CAM-reported position (currently unused but kept for future filtering)
   * @return deployment request goal
   */
  ami::action::DeploymentRequest::Goal buildDeploymentRequest(uint32_t station_id,
                                                              const geometry_msgs::msg::PointStamped& position) const;

 private:
  /**
   * @brief Station ID that triggers the deployment (rule parameter 'target_station_id')
   */
  int64_t target_station_id_{0};

  /**
   * @brief sRISU profile IDs passed to the application (rule parameter 'risu_profile_ids')
   */
  std::vector<std::string> risu_profile_ids_{};

  /**
   * @brief Whether the deployment was already requested
   */
  bool deployment_requested_{false};
};

}  // namespace event_detector_operator_plugin

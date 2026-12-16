// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string>
#include <unordered_map>
#include <vector>

#include <perception_msgs/msg/object_list.hpp>

#include <event_detector_operator_plugin/OperatorRule.hpp>
#include <event_detector_operator_plugin/common.hpp>

namespace event_detector_operator_plugin {

/**
 * @brief Triggers the RITA ROS Recording On Demand application once a bus is detected in the object list of the
 * roundabout or the intersection (with a cooldown per location).
 */
class RitaRecordingTriggerRule : public OperatorRule {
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
   * @brief Loads the object list topics of the clients 'roundabout' and 'intersection', the sRISU profile IDs per
   * location, and the cooldown.
   */
  void loadRuleParameters() override;

 protected:
  /**
   * @brief Checks the latest object list of each location for a bus and sends a recording request if the location is
   * not in its cooldown.
   */
  void evaluate() override;

  /**
   * @brief Builds the recording request for a bus detected at a location.
   *
   * @param object_list object list containing the bus (its header stamp is the event time)
   * @param location location ('roundabout' or 'intersection')
   * @param srisu_profile_ids sRISU profile IDs to record
   * @return deployment request
   */
  ami::action::DeploymentRequest::Goal buildDeploymentRequest(const perception_msgs::msg::ObjectList& object_list,
                                                              const std::string& location,
                                                              const std::vector<std::string>& srisu_profile_ids) const;

 private:
  std::string roundabout_topic_{};
  std::string intersection_topic_{};
  double pause_after_trigger_sec_{0.0};
  std::vector<std::string> srisu_profile_ids_roundabout_{};
  std::vector<std::string> srisu_profile_ids_intersection_{};
  std::unordered_map<std::string, rclcpp::Time> last_trigger_time_by_location_{
      {"roundabout", rclcpp::Time(0, 0, RCL_ROS_TIME)},
      {"intersection", rclcpp::Time(0, 0, RCL_ROS_TIME)},
  };
};

}  // namespace event_detector_operator_plugin

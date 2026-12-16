// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <application_manager_interfaces/action/deployment_request.hpp>
#include <event_detector/AnalysisRule.hpp>
#include <event_detector_operator_plugin/common.hpp>

namespace event_detector_operator_plugin {

using GoalHandleDeploymentRequest = rclcpp_action::ClientGoalHandle<ami::action::DeploymentRequest>;

/**
 * @brief Base class of rules which send deployment requests to the Application Manager.
 *
 * The requests are sent as goals of the action 'deployment_action_name' (rule parameter).
 */
class OperatorRule : public ed::AnalysisRule {
 public:
  /**
   * @brief Default name of the deployment request action (private, relative to the event detector node).
   */
  static constexpr const char* kDefaultDeploymentActionName = "~/operator_plugin/deployment_request";

  /**
   * @brief Loads the rule parameter 'deployment_action_name' and creates the action client.
   */
  void onInitialize() override;

 protected:
  /**
   * @brief Triggers publication of deployment request to Application Manager.
   *
   * With a decision ID, the goal response and the result are logged as structured lines for the evaluation ('[EVAL]'
   * events 'ed_goal_response' and 'ed_goal_result'). They link the decision (logged by the rule with the same decision
   * ID) to the ID of the action goal, which the Application Manager logs as 'goal_id'.
   *
   * @param deployment_request deployment request
   * @param decision_id ID of the decision of the rule (empty: no structured lines)
   */
  void sendGoal(const ami::action::DeploymentRequest::Goal& deployment_request, const std::string& decision_id = "");

  /**
   * @brief Callback for goal response
   *
   * @param goal_handle goal handle
   * @param deployment_request_id deployment request id
   * @param decision_id ID of the decision of the rule (empty: no structured line)
   * @param send_wall_time_ns wall time when the goal was sent (ns)
   */
  void goalResponseCallback(const GoalHandleDeploymentRequest::SharedPtr& goal_handle,
                            const std::string& deployment_request_id,
                            const std::string& decision_id,
                            int64_t send_wall_time_ns);

  /**
   * @brief Callback for feedback
   *
   * @param goal_handle goal handle
   * @param feedback feedback
   * @param deployment_request_id deployment request id
   */
  void feedbackCallback(GoalHandleDeploymentRequest::SharedPtr,
                        const std::shared_ptr<const ami::action::DeploymentRequest::Feedback> feedback,
                        const std::string& deployment_request_id);

  /**
   * @brief Callback for result
   *
   * @param result result
   * @param deployment_request_id deployment request id
   * @param decision_id ID of the decision of the rule (empty: no structured line)
   */
  void resultCallback(const GoalHandleDeploymentRequest::WrappedResult& result,
                      const std::string& deployment_request_id,
                      const std::string& decision_id);

  /**
   * @brief Logs the goal response as structured line '[EVAL] {"event": "ed_goal_response", ...}' (if a decision ID
   * is given): accepted or not, the goal ID (UUID, as logged by the Application Manager), the send time.
   */
  void logGoalResponse(const std::string& decision_id,
                       const std::string& deployment_request_id,
                       bool accepted,
                       const std::string& goal_id,
                       int64_t send_wall_time_ns,
                       const std::string& error) const;

  /**
   * @brief Logs the result as structured line '[EVAL] {"event": "ed_goal_result", ...}' (if a decision ID is given).
   */
  void logGoalResult(const std::string& decision_id,
                     const std::string& deployment_request_id,
                     const std::string& goal_id,
                     const std::string& result_code,
                     const std::string& message) const;

  /**
   * @brief Returns the topics of a data type that the event detector subscribes to for a client (from the client
   * parameters of the event detector).
   *
   * @param client client name
   * @param data_type data type (e.g., 'perception_msgs__EgoData')
   * @return topics (empty if the client does not subscribe to the data type)
   */
  std::vector<std::string> getClientDataTypeTopics(const std::string& client, const std::string& data_type) const;

  /**
   * @brief Builds a topic of the Application Manager interfaces.
   *
   * @param topic_name topic name
   * @param type message type (e.g., 'perception_msgs__EgoData')
   * @param source_node_id ID of the node publishing the topic
   * @return topic
   */
  static ami::msg::Topic buildTopic(const std::string& topic_name, const std::string& type, const std::string& source_node_id);

 protected:
  /**
   * @brief Name of the deployment request action of the Application Manager (rule parameter 'deployment_action_name')
   */
  std::string deployment_action_name_ = kDefaultDeploymentActionName;

  /**
   * @brief Action client for deployment request
   */
  rclcpp_action::Client<ami::action::DeploymentRequest>::SharedPtr action_client_;
};

}  // namespace event_detector_operator_plugin

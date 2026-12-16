// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <event_detector/EventDetector.hpp>

#include <event_detector_operator_plugin/OperatorRule.hpp>
#include <event_detector_operator_plugin/eval_log.hpp>

#include <algorithm>
#include <sstream>

namespace event_detector_operator_plugin {

void OperatorRule::onInitialize() {
  // the action client is created before the event detector calls loadRuleParameters(), so its name is loaded here
  this->loadRuleParameter<std::string>("deployment_action_name", deployment_action_name_,
                                       std::string(kDefaultDeploymentActionName));
  if (deployment_action_name_.empty()) {
    RCLCPP_WARN(ed_->get_logger(), "[%s] Parameter 'deployment_action_name' is empty, using '%s'", this->getRuleName().c_str(),
                kDefaultDeploymentActionName);
    deployment_action_name_ = kDefaultDeploymentActionName;
  }
  this->action_client_ = rclcpp_action::create_client<ami::action::DeploymentRequest>(ed_, deployment_action_name_);
  RCLCPP_INFO(ed_->get_logger(), "[%s] Sending deployment requests to action '%s'", this->getRuleName().c_str(),
              deployment_action_name_.c_str());
}

void OperatorRule::sendGoal(const ami::action::DeploymentRequest::Goal& deployment_request, const std::string& decision_id) {
  RCLCPP_INFO(ed_->get_logger(), "Waiting for action server..");
  if (!this->action_client_->wait_for_action_server(std::chrono::seconds(30))) {
    RCLCPP_ERROR(ed_->get_logger(), "Action server not available after waiting for 30 seconds.");
    this->logGoalResponse(decision_id, deployment_request.id, false, "", eval_log::wallTimeNs(),
                          "action server not available after waiting for 30 seconds");
    rclcpp::shutdown();
    return;
  }

  if (!deployment_request.shutdown) {
    RCLCPP_INFO(ed_->get_logger(), "Requesting deployment '%s' ...", deployment_request.id.c_str());
  } else {
    RCLCPP_INFO(ed_->get_logger(), "Requesting shutdown '%s' ...", deployment_request.id.c_str());
  }

  auto send_goal_options = rclcpp_action::Client<ami::action::DeploymentRequest>::SendGoalOptions();
  send_goal_options.goal_response_callback = std::bind(&OperatorRule::goalResponseCallback, this, std::placeholders::_1,
                                                       deployment_request.id, decision_id, eval_log::wallTimeNs());
  send_goal_options.feedback_callback =
      std::bind(&OperatorRule::feedbackCallback, this, std::placeholders::_1, std::placeholders::_2, deployment_request.id);
  send_goal_options.result_callback =
      std::bind(&OperatorRule::resultCallback, this, std::placeholders::_1, deployment_request.id, decision_id);
  this->action_client_->async_send_goal(deployment_request, send_goal_options);
}

void OperatorRule::goalResponseCallback(const GoalHandleDeploymentRequest::SharedPtr& goal_handle,
                                        const std::string& deployment_request_id,
                                        const std::string& decision_id,
                                        int64_t send_wall_time_ns) {
  if (!goal_handle) {
    RCLCPP_ERROR(ed_->get_logger(), "Deployment '%s' rejected by server.", deployment_request_id.c_str());
    this->logGoalResponse(decision_id, deployment_request_id, false, "", send_wall_time_ns, "rejected by server");
  } else {
    RCLCPP_INFO(ed_->get_logger(), "Deployment '%s' accepted by server.", deployment_request_id.c_str());
    this->logGoalResponse(decision_id, deployment_request_id, true, eval_log::uuidToString(goal_handle->get_goal_id()),
                          send_wall_time_ns, "");
  }
}

void OperatorRule::feedbackCallback(GoalHandleDeploymentRequest::SharedPtr,
                                    const std::shared_ptr<const ami::action::DeploymentRequest::Feedback> feedback,
                                    const std::string& deployment_request_id) {
  RCLCPP_INFO(ed_->get_logger(), "[Feedback] Deployment '%s' status: %s", deployment_request_id.c_str(),
              feedback->message.c_str());
}

void OperatorRule::resultCallback(const GoalHandleDeploymentRequest::WrappedResult& result,
                                  const std::string& deployment_request_id,
                                  const std::string& decision_id) {
  std::string code = "unknown";
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      code = "succeeded";
      break;
    case rclcpp_action::ResultCode::ABORTED:
      code = "aborted";
      break;
    case rclcpp_action::ResultCode::CANCELED:
      code = "canceled";
      break;
    default:
      break;
  }
  this->logGoalResult(decision_id, deployment_request_id, eval_log::uuidToString(result.goal_id), code,
                      result.result ? result.result->message : "");

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_ERROR(ed_->get_logger(), "Deployment request aborted");
      return;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_ERROR(ed_->get_logger(), "Deployment request canceled");
      return;
    default:
      RCLCPP_ERROR(ed_->get_logger(), "Deployment request finished with unknown result code");
      return;
  }
  RCLCPP_INFO(ed_->get_logger(), "[Result] Deployment request successful: %s", result.result->message.c_str());
}

void OperatorRule::logGoalResponse(const std::string& decision_id,
                                   const std::string& deployment_request_id,
                                   bool accepted,
                                   const std::string& goal_id,
                                   int64_t send_wall_time_ns,
                                   const std::string& error) const {
  if (decision_id.empty()) return;
  std::ostringstream line;
  line << "[EVAL] {\"event\": \"ed_goal_response\"" << ", \"node\": \"" << eval_log::jsonEscape(ed_->get_fully_qualified_name())
       << "\"" << ", \"rule\": \"" << eval_log::jsonEscape(this->getRuleName()) << "\"" << ", \"decision_id\": \""
       << eval_log::jsonEscape(decision_id) << "\"" << ", \"deployment_request_id\": \""
       << eval_log::jsonEscape(deployment_request_id) << "\"" << ", \"accepted\": " << (accepted ? "true" : "false")
       << ", \"goal_id\": " << (goal_id.empty() ? "null" : "\"" + goal_id + "\"");
  if (!error.empty()) line << ", \"error\": \"" << eval_log::jsonEscape(error) << "\"";
  line << ", \"send_wall_time_ns\": " << send_wall_time_ns << ", \"wall_time_ns\": " << eval_log::wallTimeNs() << "}";
  RCLCPP_INFO(ed_->get_logger(), "%s", line.str().c_str());
}

void OperatorRule::logGoalResult(const std::string& decision_id,
                                 const std::string& deployment_request_id,
                                 const std::string& goal_id,
                                 const std::string& result_code,
                                 const std::string& message) const {
  if (decision_id.empty()) return;
  std::ostringstream line;
  line << "[EVAL] {\"event\": \"ed_goal_result\"" << ", \"node\": \"" << eval_log::jsonEscape(ed_->get_fully_qualified_name())
       << "\"" << ", \"rule\": \"" << eval_log::jsonEscape(this->getRuleName()) << "\"" << ", \"decision_id\": \""
       << eval_log::jsonEscape(decision_id) << "\"" << ", \"deployment_request_id\": \""
       << eval_log::jsonEscape(deployment_request_id) << "\"" << ", \"goal_id\": \"" << goal_id << "\"" << ", \"result\": \""
       << result_code << "\"" << ", \"message\": \"" << eval_log::jsonEscape(message) << "\""
       << ", \"wall_time_ns\": " << eval_log::wallTimeNs() << "}";
  RCLCPP_INFO(ed_->get_logger(), "%s", line.str().c_str());
}

std::vector<std::string> OperatorRule::getClientDataTypeTopics(const std::string& client, const std::string& data_type) const {
  std::vector<std::string> data_types;
  ed_->get_parameter_or("client_params." + client + ".data_types", data_types, std::vector<std::string>{});
  if (std::find(data_types.begin(), data_types.end(), data_type) == data_types.end()) return {};
  std::vector<std::string> topics;
  ed_->get_parameter_or("client_params." + client + ".data_type_params." + data_type + ".topics", topics,
                        std::vector<std::string>{});
  return topics;
}

ami::msg::Topic OperatorRule::buildTopic(const std::string& topic_name,
                                         const std::string& type,
                                         const std::string& source_node_id) {
  ami::msg::Topic topic;
  topic.topic_name = topic_name;
  topic.type = type;
  topic.source_node_id = source_node_id;
  return topic;
}

}  // namespace event_detector_operator_plugin

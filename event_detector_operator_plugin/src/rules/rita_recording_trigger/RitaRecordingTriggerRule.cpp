// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <event_detector/EventDetector.hpp>
#include <perception_msgs/msg/object_classification.hpp>
#include <perception_msgs_utils/object_access.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <event_detector_operator_plugin/rules/rita_recording_trigger/RitaRecordingTriggerRule.hpp>
PLUGINLIB_EXPORT_CLASS(event_detector_operator_plugin::RitaRecordingTriggerRule, event_detector::AnalysisRule)

namespace event_detector_operator_plugin {

std::string RitaRecordingTriggerRule::getRuleName() const { return "event_detector_operator_plugin::RitaRecordingTriggerRule"; }

void RitaRecordingTriggerRule::onInitialize() { this->OperatorRule::onInitialize(); }

void RitaRecordingTriggerRule::loadRuleParameters() {
  std::vector<std::string> roundabout_topics;
  ed_->get_parameter_or("client_params.roundabout.data_type_params.perception_msgs__ObjectList.topics", roundabout_topics,
                        std::vector<std::string>{});
  if (!roundabout_topics.empty()) {
    roundabout_topic_ = roundabout_topics.front();
  }

  std::vector<std::string> intersection_topics;
  ed_->get_parameter_or("client_params.intersection.data_type_params.perception_msgs__ObjectList.topics", intersection_topics,
                        std::vector<std::string>{});
  if (!intersection_topics.empty()) {
    intersection_topic_ = intersection_topics.front();
  }

  this->loadRuleParameter<std::vector<std::string>>("srisu_profile_ids_roundabout", srisu_profile_ids_roundabout_,
                                                    srisu_profile_ids_roundabout_);
  this->loadRuleParameter<std::vector<std::string>>("srisu_profile_ids_intersection", srisu_profile_ids_intersection_,
                                                    srisu_profile_ids_intersection_);
  this->loadRuleParameter<double>("pause_after_trigger_sec", pause_after_trigger_sec_, pause_after_trigger_sec_);
}

void RitaRecordingTriggerRule::evaluate() {
  // Resolve the configured monitoring targets and their location-specific recording profiles.
  struct LocationConfig {
    std::string location;
    std::string topic;
    const std::vector<std::string>* srisu_profile_ids;
  };

  const std::vector<LocationConfig> locations = {
      {"roundabout", roundabout_topic_, &srisu_profile_ids_roundabout_},
      {"intersection", intersection_topic_, &srisu_profile_ids_intersection_},
  };

  // Evaluate each monitored location independently so their cooldowns do not interfere.
  for (const auto& location_config : locations) {
    if (location_config.topic.empty()) {
      RCLCPP_DEBUG(ed_->get_logger(), "[%s] No ObjectList topic configured for location '%s'.", this->getRuleName().c_str(),
                   location_config.location.c_str());
      continue;
    }

    const auto last_trigger_it = last_trigger_time_by_location_.find(location_config.location);
    if (last_trigger_it == last_trigger_time_by_location_.end()) {
      continue;
    }

    const auto& stamped_object_lists = buffer_->perception_msgs__ObjectList.get(1, "", "", location_config.topic);
    if (stamped_object_lists.empty()) continue;

    // Inspect the newest buffered ObjectList for a BUS classification.
    const auto& object_list = *stamped_object_lists.front().msg;
    for (const auto& object : object_list.objects) {
      const auto classification = perception_msgs::object_access::getClassWithHighestProbability(object);
      if (classification.type != perception_msgs::msg::ObjectClassification::BUS) continue;

      const rclcpp::Time now = ed_->get_clock()->now();

      // Suppress repeated triggers for the configured pause window after a previous trigger.
      if (pause_after_trigger_sec_ > 0.0 && last_trigger_it->second.nanoseconds() > 0) {
        const double elapsed_since_last_trigger = (now - last_trigger_it->second).seconds();
        if (elapsed_since_last_trigger < pause_after_trigger_sec_) {
          const double remaining_pause = pause_after_trigger_sec_ - elapsed_since_last_trigger;
          RCLCPP_INFO_THROTTLE(ed_->get_logger(), *ed_->get_clock(), 1000,
                               "[%s] BUS detected for location '%s' on topic '%s' with probability %.3f, but recording "
                               "trigger is still in cooldown: elapsed %.3fs / required %.3fs, %.3fs remaining.",
                               this->getRuleName().c_str(), location_config.location.c_str(), location_config.topic.c_str(),
                               classification.probability, elapsed_since_last_trigger, pause_after_trigger_sec_, remaining_pause);
          break;
        }
      }

      // Skip incomplete configurations instead of sending a malformed recording request.
      if (location_config.srisu_profile_ids->empty()) {
        RCLCPP_DEBUG(ed_->get_logger(), "[%s] No sRISU profile IDs configured for location '%s', skipping trigger.",
                     this->getRuleName().c_str(), location_config.location.c_str());
        break;
      }

      // Build and send the recording trigger for the matched location, then start its cooldown.
      auto deployment_request =
          this->buildDeploymentRequest(object_list, location_config.location, *location_config.srisu_profile_ids);

      RCLCPP_INFO(ed_->get_logger(),
                  "[%s] BUS detected for location '%s' on topic '%s' with probability %.3f. Sending RITA ROS "
                  "Recording Deployment Request '%s'.",
                  this->getRuleName().c_str(), location_config.location.c_str(), location_config.topic.c_str(),
                  classification.probability, deployment_request.id.c_str());

      this->sendGoal(deployment_request);
      last_trigger_time_by_location_[location_config.location] = ed_->get_clock()->now();
      break;
    }
  }
}

ami::action::DeploymentRequest::Goal RitaRecordingTriggerRule::buildDeploymentRequest(
    const perception_msgs::msg::ObjectList& object_list,
    const std::string& location,
    const std::vector<std::string>& srisu_profile_ids) const {
  ami::action::DeploymentRequest::Goal deployment;
  deployment.id = "rita-" + location + "-bus-trigger";
  deployment.shutdown = false;

  ami::msg::Application app;
  app.header.id = deployment.id;
  app.type = ami::msg::Application::TYPE_RITA_ROS_RECORDING_ON_DEMAND;
  app.rita_ros_recording_on_demand_app.srisu_profile_ids = srisu_profile_ids;
  app.rita_ros_recording_on_demand_app.event_time_stamp_sec = object_list.header.stamp.sec;
  app.rita_ros_recording_on_demand_app.event_time_stamp_nanosec = object_list.header.stamp.nanosec;
  app.rita_ros_recording_on_demand_app.event_type = ami::msg::RitaROSrecordingOnDemandApp::EVENT_TYPE_OBJECT_DETECTED;
  app.rita_ros_recording_on_demand_app.recording_event_message = "BUS detected by RitaRecordingTriggerRule at " + location;
  deployment.apps.push_back(app);

  return deployment;
}

}  // namespace event_detector_operator_plugin

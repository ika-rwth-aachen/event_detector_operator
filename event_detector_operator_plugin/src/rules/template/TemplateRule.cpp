// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <string>
#include <vector>

#include <event_detector/EventDetector.hpp>

#include <event_detector_operator_plugin/rules/template/TemplateRule.hpp>
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(event_detector_operator_plugin::TemplateRule, event_detector::AnalysisRule)

namespace event_detector_operator_plugin {

std::string TemplateRule::getRuleName() const {
  /**
   * This function is supposed to return the name of the rule.
   * For uniqueness, the suggested name is event_detector_operator_plugin::<ClassName>.
   */
  return "event_detector_operator_plugin::TemplateRule";
}

void TemplateRule::onInitialize() {
  /**
   * This function is called when the rule is initialized.
   * Use it to initialize member variables or perform other kinds of rule initialization.
   * Start by initializing the base class.
   */

  // initialize base class
  this->OperatorRule::onInitialize();
}

void TemplateRule::loadRuleParameters() {
  /**
   * This function declares and loads rule-specific parameters.
   * Here, we declare the parameters x, y, and radius, and load them to member variables.
   */

  this->loadRuleParameter<double>("x", x_, x_);
  this->loadRuleParameter<double>("y", y_, y_);
  this->loadRuleParameter<double>("radius", radius_, radius_);

  /**
   * At the end, we should make sure to also load generic parameters of the base class.
   */

  // load generic parameters
  this->OperatorRule::loadRuleParameters();
}

void TemplateRule::evaluate() {
  /**
   * This function's purpose is to evaluate whether currently buffered data is
   * considered relevant and should be stored. This template rule will check if
   * a client that is sharing point clouds is near a specific xy-location. If
   * such a client is found, a deployment request will be sent to the
   * Application Manger.
   */

  // fetch list of clients with point clouds in the buffer
  std::vector<std::string> lidar_clients = buffer_->sensor_msgs__PointCloud2.getClients();
  if (lidar_clients.empty()) return;

  // fetch latest pose from the first identified client
  std::vector<ed::Stamped<geometry_msgs::msg::PoseStamped>> stamped_pose =
      buffer_->geometry_msgs__PoseStamped.get(1, lidar_clients[0], "");
  if (stamped_pose.empty()) return;
  /**
   * Check out the different getter functions that are provided by the buffer.
   * Whether the buffers' stamps refer to the time of arrival or the ROS header stamps is
   * determined by ROS parameter 'buffer.use_msg_stamp':
   *    false -> time of arrival
   *    true  -> ROS message stamp if present else time of arrival
   */

  // compute current distance of client to origin of observed area
  double dx = stamped_pose[0].msg->pose.position.x - x_;
  double dy = stamped_pose[0].msg->pose.position.y - y_;
  double r = std::sqrt(std::pow(dx, 2) + std::pow(dy, 2));

  // in this case, we want to trigger a new deployment if the client position
  // lies within a specified radius (the observed area)
  if (r <= radius_) {
    // the buffer uses client IDs (hashes of the client names); here, the client name is used as its node ID
    std::string client_name;
    for (const auto& client : ed_->getConnectedClients()) {
      if (client.id == lidar_clients[0]) client_name = client.name;
    }

    // create deployment request; a request with the same ID and 'shutdown = true' removes it again
    ami::action::DeploymentRequest::Goal deployment;
    deployment.id = "template";
    deployment.shutdown = false;

    /**
     * Fill the deployment request with the applications to deploy and the connections that forward topics between
     * nodes, see application_manager_interfaces/action/DeploymentRequest.action. Node IDs are the values of the
     * Kubernetes node label configured in the Application Manager. The following placeholders record the point clouds
     * of the client in a database on the node 'cloud'. Replace them with the applications and connections of your rule.
     */
    const std::vector<std::string> point_cloud_topics = this->getClientDataTypeTopics(client_name, "sensor_msgs__PointCloud2");

    // placeholder application: Pose Point Cloud DB Recording on the node 'cloud'
    ami::msg::Application application;
    application.header.id = "template_recording";
    application.header.node_id = "cloud";
    application.type = ami::msg::Application::TYPE_POSE_POINT_CLOUD_DB_RECORDING;
    application.pose_point_cloud_db_recording_app.rules = {"recording"};
    for (const auto& topic : point_cloud_topics) {
      application.pose_point_cloud_db_recording_app.topics.push_back(buildTopic(topic, "sensor_msgs__PointCloud2", client_name));
    }
    deployment.apps.push_back(application);

    // placeholder connection: forward the point clouds of the client to the node 'cloud'
    ami::msg::Connection connection;
    connection.id = client_name + "/cloud";
    connection.type = ami::msg::Connection::TYPE_MQTT;
    connection.source_node_id = client_name;
    connection.target_node_id = "cloud";
    connection.source_topics = point_cloud_topics;
    connection.target_topics = point_cloud_topics;
    deployment.connections.push_back(connection);

    // log info
    RCLCPP_INFO(ed_->get_logger(), "[%s] Starting deployment: Client '%s' is %.3fm from observed area origin",
                this->getRuleName().c_str(), client_name.c_str(), r);

    // trigger deployment by sending the request to the Application Manager; note that this template sends the request
    // on every evaluation cycle while the client is inside the observed area (see the other rules for how to track
    // active requests and to shut them down again)
    this->sendGoal(deployment);
  }
}

}  // namespace event_detector_operator_plugin

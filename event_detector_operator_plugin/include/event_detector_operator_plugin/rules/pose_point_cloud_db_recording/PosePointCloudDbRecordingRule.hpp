// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <event_detector_operator_plugin/OperatorRule.hpp>
#include <event_detector_operator_plugin/common.hpp>

namespace event_detector_operator_plugin {

/**
 * @brief Requests the recording of the poses and point clouds of two clients in a database while they are close to
 * each other.
 *
 * Candidates are all clients with point cloud topics (sensor_msgs__PointCloud2) in their client parameters and a
 * buffered pose (geometry_msgs__PoseStamped). The client name is used as the node ID of the client. If no recording is
 * active, the closest pair of candidates within 'max_distance_to_start_deployment' is recorded: the deployment request
 * contains the Pose Point Cloud DB Recording application on the cloud node and one connection per client forwarding its
 * poses and point clouds to the cloud node. The request is shut down once the distance between the two clients exceeds
 * 'min_distance_to_stop_deployment'. Only one pair is recorded at a time.
 */
class PosePointCloudDbRecordingRule : public OperatorRule {
 public:
  /**
   * @brief Returns the name of the rule.
   *
   * @return rule name
   */
  std::string getRuleName() const override;

  /**
   * @brief Loads the communication type, the cloud node, and the distance thresholds.
   */
  void loadRuleParameters() override;

 protected:
  /**
   * @brief Evaluates the distance between each pair of candidate clients and starts the recording of the closest pair
   * (below 'max_distance_to_start_deployment') or stops the active recording (above 'min_distance_to_stop_deployment').
   */
  void evaluate() override;

  /**
   * @brief Builds the deployment request that starts the recording of a pair of clients.
   *
   * @param client1 name of the first client (node ID)
   * @param client2 name of the second client (node ID)
   * @return deployment request
   */
  ami::action::DeploymentRequest::Goal buildStartingDeploymentRequest(const std::string& client1,
                                                                      const std::string& client2) const;

  /**
   * @brief Builds the shutdown request that stops the active recording.
   *
   * @return shutdown request
   */
  ami::action::DeploymentRequest::Goal buildStoppingDeploymentRequest() const;

  /**
   * @brief Builds the connection forwarding topics of a client to the cloud node.
   *
   * The connection has no requester IDs, so the Application Manager deploys a dedicated connection that is removed
   * together with the deployment request.
   *
   * @param client name of the client (node ID)
   * @param topics topics to forward (same topic names on the cloud node)
   * @return connection
   */
  ami::msg::Connection buildCloudConnection(const std::string& client, const std::vector<std::string>& topics) const;

  /**
   * @brief Returns whether the configured communication type is supported.
   *
   * @return true if the communication type is supported
   */
  bool isCommunicationTypeSupported() const;

 protected:
  /**
   * @brief ID of the deployment request
   */
  static constexpr const char* kDeploymentRequestId = "pose-point-cloud-recording";

  /**
   * @brief Communication type of the generated connections (rule parameter 'communication_type')
   */
  std::string communication_type_ = "TYPE_MQTT";

  /**
   * @brief Node ID of the node that runs the recording and receives the connections (rule parameter 'node_name_cloud')
   */
  std::string node_name_cloud_ = "cloud";

  /**
   * @brief Maximum distance between two clients to start a recording (rule parameter)
   */
  double max_distance_to_start_deployment_ = 50.0;

  /**
   * @brief Minimum distance between two clients to stop a recording (rule parameter)
   */
  double min_distance_to_stop_deployment_ = 100.0;

  /**
   * @brief Names of the two clients whose recording is active (sorted)
   */
  std::optional<std::pair<std::string, std::string>> active_pair_;
};

}  // namespace event_detector_operator_plugin

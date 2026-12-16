// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string>
#include <vector>

#include <event_detector_operator_plugin/OperatorRule.hpp>
#include <event_detector_operator_plugin/common.hpp>

namespace event_detector_operator_plugin {

/**
 * @brief Base class of rules which request deployments on the edge server for a location (e.g., an intersection) on
 * behalf of requesters (e.g., approaching vehicles). The connections to and from the edge server are brokered by it.
 *
 * The location is described by its ID, its position (reference for the distance to the requesters), and the
 * stationary roadside ITS station units (sRISUs) at the location. The sRISUs are part of the location, not requesters.
 *
 * Topics of the sRISUs are configured per station by rule parameters '<TOPICS_PARAMETER>.<STATION_NAME>', e.g.,
 * 'pointcloud_topics.<STATION_NAME>'. They are looked up on demand by station name, so no separate list of stations
 * publishing these topics is needed.
 */
class EdgeDeploymentRule : public OperatorRule {
 protected:
  /**
   * @brief Loads the rule parameters shared by all edge deployment rules (see loadCommonLocationParameters()) and
   * warns about sRISUs of the location without point cloud topics.
   */
  void loadLocationParameters();

  /**
   * @brief Loads the rule parameters shared by all edge deployment rules: communication type, distances, location,
   * edge server.
   */
  void loadCommonLocationParameters();

  /**
   * @brief Logs a warning for each sRISU of the location without topics in the rule parameter
   * '<parameter_name>.<STATION_NAME>'.
   *
   * @param parameter_name name of the rule parameter holding the topics per station (e.g., 'pointcloud_topics')
   */
  void warnAboutLocationStationsWithoutTopics(const std::string& parameter_name);

  /**
   * @brief Returns the EgoData topics of a client (from the client parameters of the event detector).
   *
   * @param client client name
   * @return EgoData topics
   */
  std::vector<std::string> getEgoDataTopics(const std::string& client) const;

  /**
   * @brief Returns the topics configured for a client by the rule parameter '<parameter_name>.<CLIENT_NAME>'.
   *
   * @param parameter_name name of the rule parameter holding the topics per client (e.g., 'pointcloud_topics')
   * @param client client name
   * @return topics (empty if none are configured)
   */
  std::vector<std::string> getTopicsByClient(const std::string& parameter_name, const std::string& client);

  /**
   * @brief Returns the point cloud topics of a client (rule parameter 'pointcloud_topics.<CLIENT_NAME>').
   *
   * @param client client name
   * @return point cloud topics (empty if none are configured)
   */
  std::vector<std::string> getPointcloudTopics(const std::string& client);

  /**
   * @brief Checks whether a client is a stationary roadside ITS station (sRISU) of the location.
   *
   * @param client client name
   * @return true if the client is an sRISU of the location
   */
  bool isLocationStation(const std::string& client) const;

  /**
   * @brief Checks whether the configured communication type is supported (logs an error otherwise).
   *
   * @return true if the communication type is supported
   */
  bool isCommunicationTypeSupported() const;

  /**
   * @brief Builds a connection of the configured communication type, brokered by the edge server. The connection ID
   * is '<source_node_id>/<target_node_id>' and the topics keep their names on the target node.
   *
   * @param source_node_id ID of the node publishing the topics
   * @param target_node_id ID of the node receiving the topics
   * @param topics topics to be forwarded
   * @param requester ID of the requester of the connection
   * @return connection
   */
  ami::msg::Connection buildConnection(const std::string& source_node_id,
                                       const std::string& target_node_id,
                                       const std::vector<std::string>& topics,
                                       const std::string& requester) const;

  /**
   * @brief Builds a connection of the configured communication type with an explicit ID, brokered by the edge server.
   *
   * Use an explicit ID if several connections between the same nodes are needed, e.g., one per requester when the
   * data of all requesters is published on one node ('vehicle1/edge', 'vehicle2/edge' from the node 'collective').
   *
   * @param id connection ID
   * @param source_node_id ID of the node publishing the topics
   * @param target_node_id ID of the node receiving the topics
   * @param source_topics topics to be forwarded from the source node
   * @param target_topics topics on the target node (mapped to source_topics by index)
   * @param requester ID of the requester of the connection
   * @return connection
   */
  ami::msg::Connection buildConnection(const std::string& id,
                                       const std::string& source_node_id,
                                       const std::string& target_node_id,
                                       const std::vector<std::string>& source_topics,
                                       const std::vector<std::string>& target_topics,
                                       const std::string& requester) const;

 protected:
  std::string communication_type_ = "TYPE_MQTT";

  double max_distance_to_start_deployment_ = 50.0;

  double min_distance_to_stop_deployment_ = 100.0;

  std::string location_id_ = "intersection";

  double position_location_x_ = 0.0;

  double position_location_y_ = 0.0;

  std::vector<std::string> location_stations_ = {"station00"};

  std::string node_name_edge_server_ = "edge";
};

}  // namespace event_detector_operator_plugin

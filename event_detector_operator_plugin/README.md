# event_detector_operator_plugin

Action plugin for the ROS 2 [event detector framework](https://github.com/ika-rwth-aachen/event_detector) that detects events on buffered data and sends deployment requests to the [Application Manager](https://github.com/ika-rwth-aachen/application_manager), which deploys, reconfigures, or shuts down applications in a Kubernetes cluster.

See the [repository README](../README.md) for an overview, quick start, and installation instructions.

## Launch Files

### [`event_detector_operator_plugin.launch.py`](launch/event_detector_operator_plugin.launch.py)

Wraps the core `event_detector.launch.py` and loads this plugin.

| Argument | Default | Description |
| --- | --- | --- |
| `name` | `event_detector_operator_plugin` | node name |
| `namespace` | `""` | node namespace |
| `startup_state` | `None` | initial lifecycle state (1: unconfigured, 2: inactive, 3: active) |
| `params` | `<share>/event_detector_operator_plugin/config/params.yml` | path to parameter file |
| `log_level` | `info` | ROS logging level (debug, info, warn, error, fatal) |

Example parameter files for all rules are provided in [`config/`](config/).

| Parameter File | Analysis Rule |
| --- | --- |
| [`params.yml`](config/params.yml) (default), [`pose_point_cloud_db_recording.params.yml`](config/pose_point_cloud_db_recording.params.yml) | `PosePointCloudDbRecordingRule` |
| [`collective_perception.params.yml`](config/collective_perception.params.yml) | `CollectivePerceptionRule` |
| [`cooperative_perception_planning_intersection.params.yml`](config/cooperative_perception_planning_intersection.params.yml), [`cooperative_perception_planning_roundabout.params.yml`](config/cooperative_perception_planning_roundabout.params.yml) | `CooperativePerceptionPlanningRule` |
| [`cooperative_trajectory_planning.params.yml`](config/cooperative_trajectory_planning.params.yml) | `CooperativeTrajectoryPlanningRule` |
| [`rita_perception_on_demand.params.yml`](config/rita_perception_on_demand.params.yml) | `RitaPerceptionOnDemandRule` |
| [`rita_recording_trigger.params.yml`](config/rita_recording_trigger.params.yml) | `RitaRecordingTriggerRule` |

## Deployment Requests

All rules in this plugin derive from [`OperatorRule`](include/event_detector_operator_plugin/OperatorRule.hpp). Upon an event, a rule sends a goal of the action [`application_manager_interfaces/action/DeploymentRequest`](https://github.com/ika-rwth-aachen/application_manager_interfaces) to the Application Manager. A deployment request has an ID and contains the requested applications (`apps`) and the connections forwarding their input and output topics between nodes of the cluster (`connections`). With `shutdown: true`, the request of the requesters listed in the applications and connections is withdrawn. The rules formulate the current demand only: the Application Manager keeps track of all requesters and decides whether services are deployed, reconfigured, or shut down.

The action name is configured per rule via `deployment_action_name` (see [*Base parameters*](#base-parameters-operatorrule)). The rule waits up to 30 s for the action server of the Application Manager before sending a goal. If the action server is not available by then, the event detector shuts down. Goal responses, feedback, and results of the Application Manager are logged.

All rule parameters below are relative to the core event detector parameter [`rule_params.<RULE_NAME>.parameters`](https://github.com/ika-rwth-aachen/event_detector?tab=readme-ov-file#parameters). Core event detector topics and parameters are [documented here](https://github.com/ika-rwth-aachen/event_detector?tab=readme-ov-file#parameters).

## Analysis Rules

- [`CollectivePerceptionRule`](#collectiveperceptionrule)
- [`CooperativePerceptionPlanningRule`](#cooperativeperceptionplanningrule)
- [`CooperativeTrajectoryPlanningRule`](#cooperativetrajectoryplanningrule)
- [`PosePointCloudDbRecordingRule`](#posepointclouddbrecordingrule)
- [`RitaPerceptionOnDemandRule`](#ritaperceptionondemandrule)
- [`RitaRecordingTriggerRule`](#ritarecordingtriggerrule)

### CollectivePerceptionRule

Requests a collective perception application for connected vehicles approaching a location (e.g., an intersection) equipped with stationary roadside ITS station units (sRISUs). On every evaluation cycle, the rule computes the 2D distance between the latest [`perception_msgs/msg/EgoData`](https://github.com/ika-rwth-aachen/perception_interfaces) position of each client and the position of the location. It requests the application for a client once the distance drops below `max_distance_to_start_deployment` and withdraws the request once the distance exceeds `min_distance_to_stop_deployment`. The application, object detection on the point clouds and object fusion of the object lists and ego data into one global object list, runs on the edge server of the location.

The vehicle is the *requester* of the deployment. The sRISUs are part of the *location*: the object lists detected in their point clouds are input to the deployed object fusion as long as at least one vehicle requests the deployment. Ego positions are expected in the frame of the location position; they are not transformed in the current implementation.

#### Subscribed Topics

Per vehicle, the event detector must buffer `perception_msgs__EgoData` (configure it under `client_params.<CLIENT_NAME>.data_type_params.perception_msgs__EgoData.topics`). The client name is the requester ID.

#### Deployment Request

| Element | ID | Description |
| --- | --- | --- |
| request | `<location_id>/collective-perception` | `shutdown: true` once the vehicle leaves the location |
| application | `<node_name_edge_server>/<location_id>/collective_perception` | `TYPE_COLLECTIVE_PERCEPTION` on the edge server: EgoData and point clouds of the vehicle, point clouds of the sRISUs of the location |
| connection | `<vehicle>/<node_name_edge_server>` | EgoData and, if configured, point clouds of the vehicle to the edge server |
| connection | `<station>/<node_name_edge_server>` | point clouds of each sRISU of the location to the edge server, requested by the vehicle |

#### Parameters

The location and its edge server are configured via the `EdgeDeploymentRule` [base parameters](#base-parameters-edgedeploymentrule).

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `pointcloud_topics.<CLIENT_NAME>` | `string[]` | `[]` | point cloud topics published per client (vehicles and sRISUs of the location); omit clients without point clouds instead of setting an empty list (`[]`), which aborts the startup |

A warning is logged at startup for each sRISU of the location without point cloud topics.

### CooperativePerceptionPlanningRule

Requests the application *Cooperative Perception and Planning* for connected vehicles whose [`etsi_its_cam_msgs/msg/CAM`](https://github.com/ika-rwth-aachen/etsi_its_messages)s place them inside a geofence around a location (e.g., an intersection) equipped with sRISUs. On every evaluation cycle, the rule converts the reference position (WGS84) of the latest CAM of each client to UTM in the zone `utm_zone` and computes the distance to the position of the location. It requests the application for a vehicle once the distance drops below `max_distance_to_start_deployment` and withdraws the request once the distance exceeds `min_distance_to_stop_deployment` (hysteresis in between). The application, object fusion of the sRISU object lists with the CAMs and Collective Perception Messages (CPMs) of the requesting vehicles and cooperative trajectory planning for them, runs on the edge server of the location.

The vehicle is the *requester* of the deployment. The sRISUs are part of the *location*: their object lists are fused as long as at least one vehicle requests the deployment. One event detector with this rule runs per location (e.g., on the edge server of the location); all of them can send their requests to one Application Manager (parameter `deployment_action_name`).

#### Subscribed Topics

Per vehicle, the event detector must buffer `etsi_its_cam_msgs__CAM` (configure it under `client_params.<VEHICLE>.data_type_params.etsi_its_cam_msgs__CAM.topics`). The client name is the requester ID, and the first CAM topic of a vehicle is the CAM input of the application. Since CAMs have no ROS header, they are buffered with their receive time.

#### Deployment Request

| Element | ID | Description |
| --- | --- | --- |
| request | `<location_id>/cooperative-perception-planning` | `shutdown: true` once the vehicle leaves the geofence |
| application | `<node_name_edge_server>/<location_id>/cooperative_perception_planning` | `TYPE_COOPERATIVE_PERCEPTION_PLANNING` on the edge server: CAM, CPM, route, and trajectory topics of the vehicle, object lists of the sRISUs of the location (`object_list_topics.<STATION_NAME>`) |
| connection | `<vehicle>/<node_name_edge_server>` | route of the vehicle from `node_name_collective` to the edge server |
| connection | `<node_name_edge_server>/<vehicle>` | planned trajectory of the vehicle from the edge server to `node_name_collective` |

Example of a deployment request (vehicle `vehicle12` enters the geofence of the location `intersection` with the edge server `srisu4`):

```yaml
id: intersection/cooperative-perception-planning
shutdown: false
apps:
  - header: {id: srisu4/intersection/cooperative_perception_planning, node_id: srisu4}
    type: 6  # TYPE_COOPERATIVE_PERCEPTION_PLANNING
    cooperative_perception_planning_app:
      location_id: intersection
      requester_ids: [vehicle12]
      input_cam_topics: [{topic_name: /vehicle12/cam, type: etsi_its_cam_msgs__CAM, source_node_id: collective}]
      input_cpm_topics: [{topic_name: /vehicle12/cpm, type: etsi_its_cpm_ts_msgs__CollectivePerceptionMessage, source_node_id: collective}]
      input_route_topics: [{topic_name: /vehicle12/route, type: route_planning_msgs__Route, source_node_id: collective}]
      output_trajectory_topics: [{topic_name: /vehicle12/trajectory, type: trajectory_planning_msgs__Trajectory, source_node_id: srisu4}]
      location_object_list_topics:
        - {topic_name: /srisu1/perception/point_cloud_object_detection/object_list, type: perception_msgs__ObjectList, source_node_id: srisu1}
        # ... srisu2, srisu3, srisu4
connections:
  - {id: vehicle12/srisu4, type: 1, broker_node_id: srisu4, requester_ids: [vehicle12], source_node_id: collective,
     target_node_id: srisu4, source_topics: [/vehicle12/route], target_topics: [/vehicle12/route]}
  - {id: srisu4/vehicle12, type: 1, broker_node_id: srisu4, requester_ids: [vehicle12], source_node_id: srisu4,
     target_node_id: collective, source_topics: [/vehicle12/trajectory], target_topics: [/vehicle12/trajectory]}
```

#### Parameters

The location and its edge server are configured via the `EdgeDeploymentRule` [base parameters](#base-parameters-edgedeploymentrule); `position_location_x` and `position_location_y` are the UTM easting and northing of the location.

| Parameter | Type | Default | Description | Options |
| --- | --- | --- | --- | --- |
| `utm_zone` | `int` | `32` | UTM zone of `position_location_x/y`; CAM positions are converted to this zone | `1` ... `60` |
| `utm_northp` | `bool` | `true` | hemisphere of `position_location_x/y` (`true`: north) |  |
| `node_name_collective` | `string` | `collective` | node publishing the data of the vehicles (source of the routes, target of the trajectories); if empty, each vehicle's own node (the client name) |  |
| `cpm_topic_pattern` | `string` | `/{requester}/cpm` | CPM topic of a vehicle; `{requester}` is replaced by the client name |  |
| `route_topic_pattern` | `string` | `/{requester}/route` | route topic of a vehicle |  |
| `trajectory_topic_pattern` | `string` | `/{requester}/trajectory` | trajectory topic of a vehicle |  |
| `object_list_topics.<STATION_NAME>` | `string[]` | `[]` | object list topics published per sRISU of the location; omit stations without object lists instead of setting an empty list (`[]`), which aborts the startup |  |

#### Structured Log Lines

For evaluation purposes, each decision is logged as JSON object with the prefix `[EVAL]`. The following events of a decision share the same `decision_id`:

- `ed_decision`: the rule decided to `start` or `stop` a request, including the distance of the vehicle and the CAM the decision is based on;
- `ed_goal_response`: the Application Manager accepted or rejected the deployment request, or its action server was not available;
- `ed_goal_result`: the Application Manager finished processing the deployment request.

```text
[EVAL] {"event": "ed_decision", "decision_id": "9d509b01-...", "location_id": "intersection", "requester_id": "vehicle12", "decision": "start", "distance_m": 64.912, ...}
```

### CooperativeTrajectoryPlanningRule

Requests a cooperative trajectory planning application for connected vehicles approaching a location (e.g., an intersection) equipped with sRISUs. On every evaluation cycle, the rule computes the 2D distance between the latest [`perception_msgs/msg/EgoData`](https://github.com/ika-rwth-aachen/perception_interfaces) position of each client and the position of the location. It requests the application for a client once the distance drops below `max_distance_to_start_deployment` and withdraws the request once the distance exceeds `min_distance_to_stop_deployment`. The application plans trajectories for the requesting vehicles on the edge server of the location, based on their ego data, their routes, and the object lists perceived from the point clouds recorded by the sRISUs.

The vehicle is the *requester* of the deployment. The sRISUs are part of the *location*: their point clouds are processed as long as at least one vehicle requests the deployment. Ego positions are expected in the frame of the location position; they are not transformed.

#### Subscribed Topics

Per vehicle, the event detector must buffer `perception_msgs__EgoData` (configure it under `client_params.<CLIENT_NAME>.data_type_params.perception_msgs__EgoData.topics`). The client name is the requester ID, and the first EgoData topic of a vehicle is the EgoData input of the application.

#### Deployment Request

| Element | ID | Description |
| --- | --- | --- |
| request | `<location_id>/cooperative-trajectory-planning` | `shutdown: true` once the vehicle leaves the location |
| application | `<node_name_edge_server>/<location_id>/cooperative_trajectory_planning` | `TYPE_COOPERATIVE_TRAJECTORY_PLANNING` on the edge server: EgoData (input), route `/<vehicle>/route` (input), and trajectory `/<vehicle>/trajectory` (output) of the vehicle, point clouds of the sRISUs of the location |
| connection | `<vehicle>/<node_name_edge_server>` | EgoData and route of the vehicle to the edge server |
| connection | `<node_name_edge_server>/<vehicle>` | planned trajectory from the edge server to the vehicle |
| connection | `<station>/<node_name_edge_server>` | point clouds of each sRISU of the location to the edge server |

#### Parameters

The location and its edge server are configured via the `EdgeDeploymentRule` [base parameters](#base-parameters-edgedeploymentrule).

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `pointcloud_topics.<STATION_NAME>` | `string[]` | `[]` | point cloud topics published per sRISU of the location; omit stations without point clouds instead of setting an empty list (`[]`), which aborts the startup |

### PosePointCloudDbRecordingRule

Requests the recording of the poses and point clouds of two clients (e.g., vehicles) into a database while they are close to each other. This is the use case of the [RobotKube paper](https://ieeexplore.ieee.org/document/10422370). On every evaluation cycle, the rule computes the 2D distance between the latest [`geometry_msgs/msg/PoseStamped`](https://docs.ros2.org/latest/api/geometry_msgs/msg/PoseStamped.html) of each pair of clients providing point clouds. If no recording is active yet, it requests the recording of the closest pair once their distance drops below `max_distance_to_start_deployment`. It shuts the request down once the distance between the two clients exceeds `min_distance_to_stop_deployment`. The recording is performed by an event detector with the [database recording plugin](https://github.com/ika-rwth-aachen/event_detector_db_recording), deployed on the node `node_name_cloud`.

#### Subscribed Topics

Per client, the event detector must buffer `sensor_msgs__PointCloud2` and `geometry_msgs__PoseStamped` (configure them under `client_params.<CLIENT_NAME>.data_type_params`). Clients without point cloud topics are ignored. The client name is used as the node ID of the client, so it must match the node label value that the Application Manager uses for that node (e.g., `vehicle_00`, see [`pose_point_cloud_db_recording.params.yml`](config/pose_point_cloud_db_recording.params.yml)).

#### Deployment Request

| Element | ID | Description |
| --- | --- | --- |
| request | `pose-point-cloud-recording` | `shutdown: true` once the clients move apart |
| application | `pose_point_cloud_db_recording` | `TYPE_POSE_POINT_CLOUD_DB_RECORDING` on the node `node_name_cloud`: pose and point cloud topics of both clients (`source_node_id`: client name) |
| connection | `<client>/<node_name_cloud>` | pose and point cloud topics of each client to the node `node_name_cloud` (same topic names, no `requester_ids`) |

#### Parameters

| Parameter | Type | Default | Description | Options |
| --- | --- | --- | --- | --- |
| `communication_type` | `string` | `TYPE_MQTT` | communication type of the generated connections | `TYPE_MQTT`, `TYPE_ZENOH` |
| `node_name_cloud` | `string` | `cloud` | ID of the node to which the poses and point clouds of both clients are transmitted and on which they are recorded |  |
| `max_distance_to_start_deployment` | `double` | `50.0` | maximum distance (m) between two clients to start a recording |  |
| `min_distance_to_stop_deployment` | `double` | `100.0` | minimum distance (m) between two clients to stop a recording |  |

#### Limitations

- Only one pair of clients is recorded at a time: all recordings would share the request ID `pose-point-cloud-recording`, and the Application Manager names the recording release after its node.

### RitaPerceptionOnDemandRule

Requests a perception application on sRISUs once a connected vehicle with a specific station ID is present. On every evaluation cycle, the rule inspects the latest [`etsi_its_cam_msgs/msg/CAM`](https://github.com/ika-rwth-aachen/etsi_its_messages) of each client. Once the station ID of a CAM matches `target_station_id`, it requests the application *Perception On Demand*, i.e., the lidar drivers and the 3D object detection, on the sRISUs `risu_profile_ids`. The request is sent once per lifetime of the rule and is not withdrawn.

#### Subscribed Topics

The event detector must buffer `etsi_its_cam_msgs__CAM` (configure it under `client_params.<CLIENT_NAME>.data_type_params.etsi_its_cam_msgs__CAM.topics`), e.g., the CAMs received by a roadside unit.

#### Deployment Request

| Element | ID | Description |
| --- | --- | --- |
| request | `rita-intersection-perception-cam-station-id-<station_id>` | sent once |
| application | `rita-intersection-perception-cam-station-id-<station_id>` | `TYPE_RITA_PERCEPTION_ON_DEMAND` on the sRISUs `risu_profile_ids` |

#### Parameters

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `target_station_id` | `int` | `0` | ETSI station ID that triggers the deployment |
| `risu_profile_ids` | `string[]` | `[]` | sRISU profile IDs passed to the application |

### RitaRecordingTriggerRule

Triggers the recording of training data on the sRISUs of a location once an object of a specific type (here: `BUS`) is detected there. On every evaluation cycle, the rule inspects the latest [`perception_msgs/msg/ObjectList`](https://github.com/ika-rwth-aachen/perception_interfaces) of the clients `roundabout` and `intersection`, e.g., the fused object lists of the two locations. If the most probable class of an object is `BUS`, it requests the application *ROS Recording On Demand* with the header stamp of the object list as event time. The Application Manager derives the recording time window around the event and starts the recording on the [`event_detector_bag_recording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording) nodes of the requested sRISUs. After a trigger, further triggers for the same location are suppressed for `pause_after_trigger_sec`. Requests are not withdrawn.

#### Subscribed Topics

The event detector must buffer `perception_msgs__ObjectList` for the clients `roundabout` and `intersection` (configure them under `client_params.<roundabout|intersection>.data_type_params.perception_msgs__ObjectList.topics`). The first topic of each client is evaluated; locations without topics are skipped.

#### Deployment Request

| Element | ID | Description |
| --- | --- | --- |
| request | `rita-<location>-bus-trigger` | one request per detected bus (and cooldown) |
| application | `rita-<location>-bus-trigger` | `TYPE_RITA_ROS_RECORDING_ON_DEMAND`: sRISU profile IDs of the location, event time (header stamp of the object list), event type `EVENT_TYPE_OBJECT_DETECTED` |

#### Parameters

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `pause_after_trigger_sec` | `double` | `0.0` | cooldown (s) per location after a trigger (`0` = no cooldown) |
| `srisu_profile_ids_roundabout` | `string[]` | `[]` | node IDs of the sRISUs to record on when a bus is detected at the roundabout; no trigger if empty |
| `srisu_profile_ids_intersection` | `string[]` | `[]` | node IDs of the sRISUs to record on when a bus is detected at the intersection; no trigger if empty |

### Base parameters (`OperatorRule`)

All rules of this plugin derive from `OperatorRule`, which creates the action client for the Application Manager on initialization.

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `deployment_action_name` | `string` | `~/operator_plugin/deployment_request` | name of the deployment request action of the Application Manager; use an absolute name (e.g., `/analysis/deployment_request`) if several event detectors send requests to one Application Manager |

### Base parameters (`EdgeDeploymentRule`)

`CollectivePerceptionRule`, `CooperativePerceptionPlanningRule`, and `CooperativeTrajectoryPlanningRule` derive from `EdgeDeploymentRule`, which describes a location by its ID, its position (reference for the distance to the requesters), and its sRISUs, and the edge server that runs the requested application and brokers its connections.

| Parameter | Type | Default | Description | Options |
| --- | --- | --- | --- | --- |
| `communication_type` | `string` | `TYPE_MQTT` | communication type of the generated connections | `TYPE_MQTT`, `TYPE_ZENOH` |
| `max_distance_to_start_deployment` | `double` | `50.0` | maximum distance (m) between a requester and the location to start a deployment |  |
| `min_distance_to_stop_deployment` | `double` | `100.0` | minimum distance (m) between a requester and the location to stop an active deployment; should be larger than or equal to `max_distance_to_start_deployment` |  |
| `location_id` | `string` | `intersection` | ID of the location |  |
| `position_location_x` | `double` | `0.0` | x-coordinate of the position of the location (reference for the distance) |  |
| `position_location_y` | `double` | `0.0` | y-coordinate of the position of the location (reference for the distance) |  |
| `location_stations` | `string[]` | `[station00]` | client names of the sRISUs at the location |  |
| `node_name_edge_server` | `string` | `edge` | node name of the edge server (runs the application and brokers the connections) |  |

## Custom Analysis Rules

The [`TemplateRule`](include/event_detector_operator_plugin/rules/template/TemplateRule.hpp) is a starting point for implementing a custom rule. It derives from `OperatorRule`, so it only needs to override `evaluate()`, build a `DeploymentRequest` goal, and call `OperatorRule::sendGoal(...)`. `TemplateRule` is not registered in [`plugins.xml`](plugins.xml) and therefore cannot be loaded as is.

On every evaluation cycle, the `TemplateRule` looks for the first client that provides `sensor_msgs/msg/PointCloud2` data and checks whether its latest `geometry_msgs/msg/PoseStamped` lies within a circular area. If so, it sends a deployment request with the ID `template` on every evaluation cycle. The request contains placeholders to be replaced by the applications and connections of the custom rule: a Pose Point Cloud DB Recording application on the node `cloud` and a connection forwarding the point clouds of the client to it.

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `x` | `double` | `0.0` | x-coordinate (m) of the origin of the observed area |
| `y` | `double` | `0.0` | y-coordinate (m) of the origin of the observed area |
| `radius` | `double` | `50.0` | radius (m) of the observed area |

To request a new type of application, extend the `application_manager_interfaces` and the Application Manager, see [*How to add support for a new application*](https://github.com/ika-rwth-aachen/application_manager#how-to-add-support-for-a-new-application).

# Event Detector Action Plugin | *Operator*

<p align="center">
  <a href="https://www.ros.org"><img src="https://img.shields.io/badge/ROS 2-jazzy-22314e"/></a>
  <a href="https://github.com/ika-rwth-aachen/event_detector_operator/releases/latest"><img src="https://img.shields.io/github/v/release/ika-rwth-aachen/event_detector_operator"/></a>
  <a href="https://github.com/ika-rwth-aachen/event_detector_operator/blob/main/LICENSE"><img src="https://img.shields.io/github/license/ika-rwth-aachen/event_detector_operator"/></a>
  <br>
  <a href="https://github.com/ika-rwth-aachen/event_detector_operator/actions/workflows/docker-ros.yml"><img src="https://github.com/ika-rwth-aachen/event_detector_operator/actions/workflows/docker-ros.yml/badge.svg"/></a>
  <a href="https://github.com/ika-rwth-aachen/event_detector_operator/actions/workflows/helm-oci.yml"><img src="https://github.com/ika-rwth-aachen/event_detector_operator/actions/workflows/helm-oci.yml/badge.svg"/></a>
  <a href="https://ika-rwth-aachen.github.io/event_detector_operator/"><img src="https://github.com/ika-rwth-aachen/event_detector_operator/actions/workflows/docs.yml/badge.svg"/></a>
  <a href="https://github.com/ika-rwth-aachen/event_detector_operator/actions/workflows/consistency.yml"><img src="https://github.com/ika-rwth-aachen/event_detector_operator/actions/workflows/consistency.yml/badge.svg"/></a>
</p>

<p align="center">
<b><i><a href="#quick-start">Quick Start</a></i></b> | <b><i><a href="#analysis-rules">Analysis Rules</a></i></b> | <b><i><a href="#installation">Installation</a></i></b> | <b><i><a href="#documentation">Documentation</a></i></b> | <b><i><a href="#research-articles">Research Articles</a></i></b> | <b><i><a href="#acknowledgements">Acknowledgements</a></i></b>
</p>

`event_detector_operator` is an action plugin for the ROS 2 [event detector framework](https://github.com/ika-rwth-aachen/event_detector) that detects events on live data and requests the deployment, reconfiguration, or shutdown of applications in a Kubernetes cluster from the [Application Manager](https://github.com/ika-rwth-aachen/application_manager). With this action plugin, you can automatically ...
- ***buffer*** ROS messages of arbitrary message type;
- ***detect*** events, i.e., a current demand for an application, by analyzing the buffer contents with existing or custom [analysis rules](#analysis-rules);
- ***trigger*** the deployment of the demanded application in a Kubernetes cluster and its shutdown once it is no longer demanded.

In order to give an example, with this action plugin you can automatically ...
- buffer the poses of connected vehicles (e.g., Cooperative Awareness Messages, CAMs);
- detect that a vehicle approaches a location equipped with roadside infrastructure (e.g., an intersection);
- trigger the deployment of a cooperative application (e.g., collective perception) on the edge server of that location, and its shutdown once no vehicle requests it anymore.

The example illustrates that the event detector framework is highly modular and customizable.
- You can process data of arbitrary ROS message type, including custom type definitions.
- You can use any of the existing *analysis rules* to detect an event or define your own logic to detect events by implementing a single C++ function in a custom *analysis rule*.

This plugin *requests* applications - their actual deployment is performed by the [Application Manager](https://github.com/ika-rwth-aachen/application_manager), which consumes the [`DeploymentRequest`](https://github.com/ika-rwth-aachen/application_manager_interfaces/tree/main/application_manager_interfaces) action goals sent by the plugin. A deployment request describes the current demand of a requester, e.g., a connected vehicle, without any knowledge of the state of the cluster. The Application Manager composes the requested application from containerized services, keeps track of all requesters, and decides whether services are deployed, reconfigured, or shut down. Together, the event detector with operator plugin and the Application Manager form an *operator application* as introduced in *RobotKube*, see [*Research Articles*](#research-articles).

> [!IMPORTANT]  
> This repository is open-sourced and maintained by the [**Institute for Automotive Engineering (ika) at RWTH Aachen University**](https://www.ika.rwth-aachen.de/).  
> **Advanced C-ITS Use Cases** are one of many research topics within our [*Vehicle Intelligence & Automated Driving*](https://www.ika.rwth-aachen.de/en/competences/fields-of-research/vehicle-intelligence-automated-driving.html) domain.  
> If you would like to learn more about how we can support your advanced driver assistance and automated driving efforts, feel free to reach out to us!  
> :email: ***opensource@ika.rwth-aachen.de***


## Quick Start

> [!TIP]
> Check out the [use cases of RobotKube](https://github.com/ika-rwth-aachen/robotkube#use-cases) to see the event detector with operator plugin and the Application Manager orchestrate applications in a local Kubernetes cluster!  
> The [examples repository](https://github.com/ika-rwth-aachen/event_detector_examples) shows the event detector with its other action plugins in action.


## Analysis Rules

The concrete detection of an event and the concrete deployment request are implemented in analysis rules. Existing analysis rules of the operator plugin are listed here. The action plugin is easily extensible with new developer-defined analysis rules, see [*How to implement a custom analysis rule*](#how-to-implement-a-custom-analysis-rule).

| Analysis Rule | Purpose |
| --- | --- |
| [`CollectivePerceptionRule`](./event_detector_operator_plugin/README.md#collectiveperceptionrule) | request a collective perception application on the edge server of a location (e.g., an intersection) while connected vehicles are close to it |
| [`CooperativePerceptionPlanningRule`](./event_detector_operator_plugin/README.md#cooperativeperceptionplanningrule) | request a cooperative perception and planning application on the edge server of a location while the CAMs of connected vehicles place them inside a geofence around it |
| [`CooperativeTrajectoryPlanningRule`](./event_detector_operator_plugin/README.md#cooperativetrajectoryplanningrule) | request a cooperative trajectory planning application on the edge server of a location while connected vehicles are close to it |
| [`PosePointCloudDbRecordingRule`](./event_detector_operator_plugin/README.md#posepointclouddbrecordingrule) | request the database recording of the poses and point clouds of two vehicles while they are close to each other |
| [`RitaPerceptionOnDemandRule`](./event_detector_operator_plugin/README.md#ritaperceptionondemandrule) | request a perception application on roadside units once a CAM of a specific station is received |
| [`RitaRecordingTriggerRule`](./event_detector_operator_plugin/README.md#ritarecordingtriggerrule) | request a ROS 2 bag recording on the roadside units of a location once an object of a specific type (here: a bus) is detected there |


## Installation

You can integrate the event detector with operator plugin into your existing ROS 2 workspace by cloning the repository, installing all dependencies using [*rosdep*](http://wiki.ros.org/rosdep) and [*vcstool*](https://github.com/dirk-thomas/vcstool), and then building from source.

```bash
# ROS workspace$
git clone https://github.com/ika-rwth-aachen/event_detector_operator.git src/event_detector_operator
rosdep install -r --ignore-src --from-paths src/event_detector_operator
vcs import src < src/event_detector_operator/.repos
colcon build --packages-up-to event_detector_operator_plugin --cmake-args -DCMAKE_BUILD_TYPE=Release
```

The event detector with operator plugin can then be launched.
```bash
# ROS workspace$
source install/setup.bash
ros2 launch event_detector_operator_plugin event_detector_operator_plugin.launch.py startup_state:=3
```

The deployment requests are only processed if an [Application Manager](https://github.com/ika-rwth-aachen/application_manager) is running, see [*Deployment Requests*](./event_detector_operator_plugin/README.md#deployment-requests).

<!--
### docker-ros

The event detector with operator plugin is also available as a Docker image, containerized through [*docker-ros*](https://github.com/ika-rwth-aachen/docker-ros).

```bash
# event_detector_operator$
docker run --rm \
  -v $(pwd)/event_detector_operator_plugin/config/params.yml:/docker-ros/ws/install/event_detector_operator_plugin/share/event_detector_operator_plugin/config/params.yml \
    ghcr.io/ika-rwth-aachen/event_detector_operator:latest
```
-->

## Documentation

### Code Documentation

Browsable Doxygen code documentation is available [here](https://ika-rwth-aachen.github.io/event_detector_operator).

### Topics, Services, Actions, Parameters

Analysis rules are separately documented, see [*Analysis Rules*](#analysis-rules).

<details><summary><i>Click to show</i></summary>

#### Subscribed Topics

Subscriptions for buffering data are specified via the core parameter [`client_params.<CLIENT_NAME>.data_type_params.<DATA_TYPE>.topics`](https://github.com/ika-rwth-aachen/event_detector?tab=readme-ov-file#parameters). Each analysis rule then evaluates the buffered data of specific data types (see [*Analysis Rules*](#analysis-rules)).

#### Published Topics

None.

#### Actions

All analysis rules send goals of the action [`application_manager_interfaces/action/DeploymentRequest`](https://github.com/ika-rwth-aachen/application_manager_interfaces) to the Application Manager. The name of the action is configured per rule via the parameter `deployment_action_name` (default: `~/operator_plugin/deployment_request`), see [*Deployment Requests*](event_detector_operator_plugin/README.md#deployment-requests).

#### Parameters

Parameters of the core event detector are [documented here](https://github.com/ika-rwth-aachen/event_detector?tab=readme-ov-file#parameters). Each analysis rule additionally defines its own parameters under `rule_params.<RULE_NAME>.parameters`, documented per rule in the [*plugin README*](event_detector_operator_plugin/README.md#analysis-rules). The parameter `deployment_action_name` is shared by all rules deriving from `OperatorRule`, the parameters describing a location and its edge server are shared by all rules deriving from `EdgeDeploymentRule`, see [*Base parameters*](event_detector_operator_plugin/README.md#base-parameters-operatorrule).

</details>

### Supported data types

<details><summary><i>Click to show</i></summary>

The operator plugin supports all ROS message types supported by the core event detector, see [*Supported data types*](https://github.com/ika-rwth-aachen/event_detector?tab=readme-ov-file#supported-data-types). Each analysis rule evaluates specific data types, e.g., [`etsi_its_cam_msgs/msg/CAM`](https://github.com/ika-rwth-aachen/etsi_its_messages) or [`perception_msgs/msg/EgoData`](https://github.com/ika-rwth-aachen/perception_interfaces), see [*Analysis Rules*](#analysis-rules). Which applications can be requested is determined by the [`application_manager_interfaces`](https://github.com/ika-rwth-aachen/application_manager) and the applications implemented in the Application Manager.

</details>

### How to implement a custom analysis rule

<details><summary><i>Click to show</i></summary>

In general, follow the [generic instructions](https://github.com/ika-rwth-aachen/event_detector?tab=readme-ov-file#how-to-implement-a-custom-analysis-rule) for implementing a custom analysis rule in the event detector framework. The [`event_detector_operator_plugin::TemplateRule`](./event_detector_operator_plugin/README.md#custom-analysis-rules) is a good point to get started with an analysis rule for the operator plugin.

Rules in this plugin should derive from [`event_detector_operator_plugin::OperatorRule`](event_detector_operator_plugin/include/event_detector_operator_plugin/OperatorRule.hpp) instead of directly deriving from [`event_detector::AnalysisRule`](https://github.com/ika-rwth-aachen/event_detector/blob/main/event_detector/include/event_detector/AnalysisRule.hpp). The abstract `OperatorRule` sets up the action client for the Application Manager (configured via the [*base parameters*](event_detector_operator_plugin/README.md#base-parameters-operatorrule)) and exposes `sendGoal(...)`, so a custom rule only has to implement the detection logic in `evaluate()`, build the `DeploymentRequest` goal describing the current demand, and call `sendGoal(...)`. Rules that request applications at a location on behalf of approaching requesters can derive from [`event_detector_operator_plugin::EdgeDeploymentRule`](event_detector_operator_plugin/include/event_detector_operator_plugin/EdgeDeploymentRule.hpp), which additionally provides the parameters of the location and helpers to build topics and connections. See `CooperativePerceptionPlanningRule` for a reference implementation.

Requesting a new type of application additionally requires extending the `application_manager_interfaces` and the Application Manager, see [*How to add support for a new application*](https://github.com/ika-rwth-aachen/application_manager#how-to-add-support-for-a-new-application).

</details>


## Research Articles

If you are interested in the role of event detection in modern automated driving systems and Cooperative Intelligent Transport Systems (C-ITS), please check out our associated research article on the topic and consider citing it if you are using the event detector for your own research.

> **Event Detection in C-ITS: Classification, Use Cases, and Reference Implementation**  
> *([ResearchGate](https://www.researchgate.net/publication/388993060_Event_Detection_in_C-ITS_Classification_Use_Cases_and_Reference_Implementation))*  
>
> [Lennart Reiher](https://github.com/lreiher), [Bastian Lampe](https://github.com/bastilam), [Lukas Zanger](https://github.com/lukaszanger), [Timo Woopen](https://www.ika.rwth-aachen.de/de/institut/team/fahrzeugintelligenz-automatisiertes-fahren/woopen.html), [Lutz Eckstein](https://www.ika.rwth-aachen.de/en/institute/team/univ-prof-dr-ing-lutz-eckstein.html)  
> [Institute for Automotive Engineering (ika), RWTH Aachen University](https://www.ika.rwth-aachen.de/en/)


The operator plugin is part of the demand-driven orchestration approach for C-ITS described in the following research articles.

> **RobotKube: Orchestrating Large-Scale Cooperative Multi-Robot Systems with Kubernetes and ROS**  
> *([IEEE Xplore](https://ieeexplore.ieee.org/document/10422370), [GitHub](https://github.com/ika-rwth-aachen/robotkube))*  
>
> Bastian Lampe, Lennart Reiher, Lukas Zanger, Timo Woopen, Raphael van Kempen, Lutz Eckstein  
> 2023 IEEE 26th International Conference on Intelligent Transportation Systems (ITSC)

> **Application Management in C-ITS: Orchestrating Demand-Driven Deployments and Reconfigurations**  
> *([IEEE Xplore](https://ieeexplore.ieee.org/document/11423445), [GitHub](https://github.com/ika-rwth-aachen/application_manager))*  
>
> Lukas Zanger, Bastian Lampe, Lennart Reiher, Lutz Eckstein  
> 2025 IEEE 28th International Conference on Intelligent Transportation Systems (ITSC)

> **Cloud-Native Operation of Roadside Infrastructure Enabling Demand-Driven Cooperative Perception via V2X**  
> *([arXiv](https://arxiv.org/abs/2605.21145))*  
>
> Lukas Zanger, Fabian Thomsen, Guido Linden, Jean-Pierre Busch, Lennart Reiher, Lutz Eckstein  
> 2026 IEEE 29th International Conference on Intelligent Transportation Systems (ITSC)


## Acknowledgements

Development and maintenance of this repository are supported by the following projects. We acknowledge the funding of the respective institutions.

| Project | Funding Institution | Grant Number |
| --- | --- | --- |
| [autotech.agil](https://www.autotechagil.de/) | 🇩🇪 Federal Ministry for Research, Technology and Space (BMFTR) | 01IS22088A |
| [iEXODDUS](https://iexoddus-project.eu/) | 🇪🇺 European Union | 101146091 |

<p>
  <img src="https://www.drought.uni-freiburg.de/stressres/images/bmftr-logo/image" height=70>
  <img src="https://ec.europa.eu/regional_policy/images/information-sources/logo-download-center/eu_funded_en.jpg" height=70>
</p>

<sup><sub>Funded by the European Union. Views and opinions expressed are however those of the author(s) only and do not necessarily reflect those of the European Union or the European Climate, Infrastructure and Environment Executive Agency (CINEA). Neither the European Union nor CINEA can be held responsible for them.</sub></sup>

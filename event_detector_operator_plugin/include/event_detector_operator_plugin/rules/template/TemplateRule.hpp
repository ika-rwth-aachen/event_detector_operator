// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <chrono>
#include <set>
#include <utility>
#include <vector>

#include <event_detector_operator_plugin/OperatorRule.hpp>
#include <event_detector_operator_plugin/common.hpp>

namespace event_detector_operator_plugin {

/**
 * @brief Template rule to showcase how to implement an operator rule
 *
 * This template rule will check if a client that is sharing point clouds is
 * is near a specific xy-location. If such a client is found, a deployment
 * is triggered.
 */
class TemplateRule : public OperatorRule {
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
   * @brief Loads the observed area (x, y, radius).
   */
  void loadRuleParameters() override;

 protected:
  /**
   * @brief Sends a deployment request if the first client with point clouds is located within the observed area.
   */
  void evaluate() override;

 protected:
  /**
   * @brief x-origin of observed area (rule parameter)
   */
  double x_ = 0.0;

  /**
   * @brief y-origin of observed area (rule parameter)
   */
  double y_ = 0.0;

  /**
   * @brief radius of observed area (rule parameter)
   */
  double radius_ = 50.0;
};

}  // namespace event_detector_operator_plugin

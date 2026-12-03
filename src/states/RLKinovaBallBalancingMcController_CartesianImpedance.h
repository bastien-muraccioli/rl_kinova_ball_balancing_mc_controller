#pragma once

#include <mc_control/fsm/State.h>

/** Tracks FK(q_rl), the policy target pose of the Cartesian frame, with a CartesianImpedanceTask (zero velocity target,
 * as the joint PD). The null space of the Cartesian task is damped by the compliant posture task (as in WrenchTaskNS).
 */
struct RLKinovaBallBalancingMcController_CartesianImpedance : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration &) override {}

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;
};

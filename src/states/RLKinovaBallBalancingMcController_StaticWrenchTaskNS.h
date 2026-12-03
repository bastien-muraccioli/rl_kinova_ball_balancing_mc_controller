#pragma once

#include <mc_control/fsm/State.h>

/** Applies the kinematic projection J^{+T} tau_d of the RL joint PD torque with a StaticWrenchTask.
 *  The null space of the Cartesian task is damped by the compliant posture task (as in WrenchTaskNS). */
struct RLKinovaBallBalancingMcController_StaticWrenchTaskNS : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration &) override {}

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;
};

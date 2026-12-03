#include "RLKinovaBallBalancingMcController_OSC.h"

#include "../RLKinovaBallBalancingMcController.h"

void RLKinovaBallBalancingMcController_OSC::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<RLKinovaBallBalancingMcController &>(ctl_);
  ctl.utilsClass.start_rl_state(ctl, "RL_State");
  ctl.compliantPostureTask->target(ctl.posture_init_default);
  ctl.compliantPostureTask->damping(5.0);
  ctl.compliantPostureTask->stiffness(0.0);
  ctl.solver().addTask(ctl.compliantPostureTask);
  ctl.operationalSpaceTask->reset();
  ctl.solver().addTask(ctl.operationalSpaceTask);
}

bool RLKinovaBallBalancingMcController_OSC::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<RLKinovaBallBalancingMcController &>(ctl_);
  ctl.utilsClass.run_rl_state(ctl);
  ctl.wrenchTaskUpdate();
  ctl.operationalSpaceTask->setPosTarget(ctl.rlPoseTarget);
  return false;
}

void RLKinovaBallBalancingMcController_OSC::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<RLKinovaBallBalancingMcController &>(ctl_);
  ctl.utilsClass.teardown_rl_state(ctl);
  ctl.solver().removeTask(ctl.compliantPostureTask);
  ctl.solver().removeTask(ctl.operationalSpaceTask);
}

EXPORT_SINGLE_STATE("RLKinovaBallBalancingMcController_OSC", RLKinovaBallBalancingMcController_OSC)

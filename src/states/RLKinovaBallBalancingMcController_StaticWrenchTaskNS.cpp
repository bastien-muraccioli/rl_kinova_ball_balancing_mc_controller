#include "RLKinovaBallBalancingMcController_StaticWrenchTaskNS.h"

#include "../RLKinovaBallBalancingMcController.h"

void RLKinovaBallBalancingMcController_StaticWrenchTaskNS::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<RLKinovaBallBalancingMcController &>(ctl_);
  ctl.utilsClass.start_rl_state(ctl, "RL_State");
  ctl.compliantPostureTask->target(ctl.posture_init_default);
  ctl.compliantPostureTask->damping(5.0);
  ctl.compliantPostureTask->stiffness(0.0);
  ctl.solver().addTask(ctl.compliantPostureTask);
  ctl.staticWrenchTask->reset();
  ctl.solver().addTask(ctl.staticWrenchTask);
}

bool RLKinovaBallBalancingMcController_StaticWrenchTaskNS::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<RLKinovaBallBalancingMcController &>(ctl_);
  ctl.utilsClass.run_rl_state(ctl);
  ctl.wrenchTaskUpdate();
  ctl.staticWrenchTask->targetTorque(ctl.tau_d_dof);
  return false;
}

void RLKinovaBallBalancingMcController_StaticWrenchTaskNS::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<RLKinovaBallBalancingMcController &>(ctl_);
  ctl.utilsClass.teardown_rl_state(ctl);
  ctl.solver().removeTask(ctl.compliantPostureTask);
  ctl.solver().removeTask(ctl.staticWrenchTask);
}

EXPORT_SINGLE_STATE("RLKinovaBallBalancingMcController_StaticWrenchTaskNS",
                    RLKinovaBallBalancingMcController_StaticWrenchTaskNS)

#include "RLKinovaBallBalancingMcController_CartesianImpedance.h"

#include "../RLKinovaBallBalancingMcController.h"

void RLKinovaBallBalancingMcController_CartesianImpedance::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<RLKinovaBallBalancingMcController &>(ctl_);
  ctl.utilsClass.start_rl_state(ctl, "RL_State");
  ctl.compliantPostureTask->target(ctl.posture_init_default);
  ctl.compliantPostureTask->damping(5.0);
  ctl.compliantPostureTask->stiffness(0.0);
  ctl.solver().addTask(ctl.compliantPostureTask);
  ctl.cartesianImpedanceTask->reset();
  ctl.solver().addTask(ctl.cartesianImpedanceTask);
}

bool RLKinovaBallBalancingMcController_CartesianImpedance::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<RLKinovaBallBalancingMcController &>(ctl_);
  ctl.utilsClass.run_rl_state(ctl);
  ctl.wrenchTaskUpdate();
  ctl.cartesianImpedanceTask->setPosTarget(ctl.rlPoseTarget);
  return false;
}

void RLKinovaBallBalancingMcController_CartesianImpedance::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<RLKinovaBallBalancingMcController &>(ctl_);
  ctl.utilsClass.teardown_rl_state(ctl);
  ctl.solver().removeTask(ctl.compliantPostureTask);
  ctl.solver().removeTask(ctl.cartesianImpedanceTask);
}

EXPORT_SINGLE_STATE("RLKinovaBallBalancingMcController_CartesianImpedance",
                    RLKinovaBallBalancingMcController_CartesianImpedance)

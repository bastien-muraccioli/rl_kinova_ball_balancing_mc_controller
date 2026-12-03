#include "RLKinovaBallBalancingMcController_WrenchTask.h"

#include "../RLKinovaBallBalancingMcController.h"

void RLKinovaBallBalancingMcController_WrenchTask::configure(const mc_rtc::Configuration & config) {}

void RLKinovaBallBalancingMcController_WrenchTask::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<RLKinovaBallBalancingMcController &>(ctl_);
  ctl.utilsClass.start_rl_state(ctl, "RL_State");
  ctl.solver().addTask(ctl.torqueJointTask);
  // Same torque as the RL state (tau = tau_d satisfies both tasks): the two only differ when a constraint is active,
  // the higher-weight WrenchTask then keeps the task-space part Jbar^T tau_d
  ctl.solver().addTask(ctl.wrenchTask);
}

bool RLKinovaBallBalancingMcController_WrenchTask::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<RLKinovaBallBalancingMcController &>(ctl_);
  ctl.utilsClass.run_rl_state(ctl);
  ctl.torqueJointTask->setPosTarget(ctl.q_rl);
  ctl.wrenchTaskUpdate();
  ctl.wrenchTask->targetTorque(ctl.tau_d_dof);
  return false;
}

void RLKinovaBallBalancingMcController_WrenchTask::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<RLKinovaBallBalancingMcController &>(ctl_);
  ctl.utilsClass.teardown_rl_state(ctl);
  ctl.solver().removeTask(ctl.torqueJointTask);
  ctl.solver().removeTask(ctl.wrenchTask);
}

EXPORT_SINGLE_STATE("RLKinovaBallBalancingMcController_WrenchTask", RLKinovaBallBalancingMcController_WrenchTask)

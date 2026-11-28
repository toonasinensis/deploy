#pragma once

#include "leju-rl-controller/controllers/controller_base.h"
#include "leju-rl-controller/rl/stable_sm_policy.h"
#include "lejusdk-utils/robot_version.hpp"

namespace leju {

// First integration is simulation-only: mode 3 bypasses parallel transmission
// in leju-mujoco-sim. It is deliberately not a hardware command mode.
class StableSMController final : public ControllerBase {
 public:
  StableSMController(const RobotVersion&, const std::string& name) { name_ = name; }
  bool setConfigPath(const std::string& path) override { config_path_ = path; return true; }
  bool initialize() override;
  void reset() override;
  bool startMotion() override;

 protected:
  bool updateImpl(double time, const RobotState& state, const ImuData& imu,
                  RobotCmd& cmd) override;
  bool loadPolicy(const std::string&) override { return true; }
  void computeObservation() override {}
  void computeActions() override {}
  void updateRobotCmd(RobotCmd&) override {}

 private:
  StableSMPolicy policy_;
  std::string config_path_;
  std::vector<double> target_;
  size_t motor_count_ = 0;
  bool engaged_ = false;
  size_t ticks_ = 0;
};

void ForceLinkStableSMController();
}  // namespace leju

#include "leju-rl-controller/controllers/stable_sm_controller.h"

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

#include "leju-rl-controller/controllers/controller_registry.h"
#include "leju-rl-controller/rl_log.h"

namespace leju {

bool StableSMController::initialize() {
  try {
    // The source-compatible joint-space executor is supported only by MuJoCo.
    const char* sim = std::getenv("LEJU_STABLE_SM_SIM_ONLY");
    if (!sim || std::string(sim) != "1") {
      throw std::runtime_error("StableSMController currently requires LEJU_STABLE_SM_SIM_ONLY=1");
    }
    const auto config = YAML::LoadFile(config_path_);
    loop_dt_ = config["loop_dt"].as<double>();
    policy_.load(std::filesystem::path(config_path_).parent_path() /
                 config["bundle"].as<std::string>());
    decimation_ = std::lround(policy_.period() / loop_dt_);
    if (decimation_ < 1 || std::abs(decimation_ * loop_dt_ - policy_.period()) > 1e-8) {
      throw std::runtime_error("StableSM: policy period must be divisible by loop_dt");
    }
    const auto names = GlobalRobot::getInstance().getMotorNames();
    motor_count_ = names.size();
    joint_names_ = policy_.jointNames();
    policy_joint_ids_.clear();
    for (const auto& name : joint_names_) {
      const auto it = std::find(names.begin(), names.end(), name);
      if (it == names.end()) throw std::runtime_error("StableSM: SDK joint missing: " + name);
      policy_joint_ids_.push_back(std::distance(names.begin(), it));
    }
    default_joint_pos_ = Eigen::Map<const array_t>(policy_.defaultPosition().data(), joint_names_.size());
    start_stand_joint_pos_ = default_joint_pos_;
    joint_direction_ = array_t::Ones(joint_names_.size());
    reset();
    state_ = ControllerState::kPaused;
    return true;
  } catch (const std::exception& error) {
    RL_LOG_FAILURE("StableSM initialize: %s", error.what());
    return false;
  }
}

void StableSMController::reset() {
  ControllerBase::reset();
  policy_.reset();
  target_ = policy_.defaultPosition();
  engaged_ = false;
  ticks_ = 0;
}

bool StableSMController::startMotion() {
  policy_.reset();
  ticks_ = 0;
  engaged_ = true;
  return true;
}

bool StableSMController::updateImpl(double time, const RobotState& state,
                                   const ImuData& imu, RobotCmd& cmd) {
  try {
    if (state.q.size() != motor_count_ || state.v.size() != motor_count_) return false;
    StableSMPolicy::Sensor sensor;
    for (int id : policy_joint_ids_) {
      sensor.q.push_back(state.q[id]);
      sensor.dq.push_back(state.v[id]);
    }
    std::copy_n(imu.quat.begin(), 4, sensor.quat.begin());
    std::copy_n(imu.gyro.begin(), 3, sensor.gyro.begin());
    if (engaged_ && ticks_++ % decimation_ == 0) {
      policy_.step(sensor);
      target_ = policy_.target();
    }
    const auto tau = policy_.torque(sensor, target_);
    cmd.resize(motor_count_);
    for (size_t j = 0; j < motor_count_; ++j) {
      cmd.q[j] = state.q[j];
      cmd.v[j] = cmd.tau[j] = cmd.kp[j] = cmd.kd[j] = 0;
      cmd.modes[j] = 3;  // simulation direct joint torque, no transmission
    }
    for (size_t j = 0; j < policy_joint_ids_.size(); ++j) {
      cmd.tau[policy_joint_ids_[j]] = tau[j];
    }
    cmd.timestamp = time;
    return true;
  } catch (const std::exception& error) {
    RL_LOG_FAILURE("StableSM update: %s", error.what());
    return false;
  }
}

REGISTER_CONTROLLER("StableSMController", StableSMController, stable_sm);
void ForceLinkStableSMController() {}
}  // namespace leju

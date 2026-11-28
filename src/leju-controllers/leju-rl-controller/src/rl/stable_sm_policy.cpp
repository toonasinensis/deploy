#include "leju-rl-controller/rl/stable_sm_policy.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <regex>
#include <stdexcept>

#include <nlohmann/json.hpp>

#include "leju-rl-controller/inference/onnxruntime_model.h"

namespace leju {
namespace {
using json = nlohmann::json;

Eigen::Matrix3d rotation(const std::array<double, 4>& q) {
  Eigen::Quaterniond quat(q[0], q[1], q[2], q[3]);
  if (!quat.coeffs().allFinite() || quat.norm() < 1e-8) {
    throw std::runtime_error("StableSM: invalid base quaternion");
  }
  return quat.normalized().toRotationMatrix();
}

json readJson(const std::filesystem::path& path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("StableSM: cannot open " + path.string());
  return json::parse(input);
}
}  // namespace

void StableSMPolicy::load(const std::filesystem::path& bundle) {
  const auto meta = readJson(bundle / "actor.json");
  names_ = meta.at("joint_names").get<std::vector<std::string>>();
  const auto vector = [&](const char* name) {
    auto value = meta.at(name).get<std::vector<double>>();
    if (value.size() != names_.size() ||
        !std::all_of(value.begin(), value.end(), [](double x) { return std::isfinite(x); })) {
      throw std::runtime_error(std::string("StableSM: invalid ") + name);
    }
    return value;
  };
  home_ = vector("default_joint_position_rad");
  home_velocity_ = vector("default_joint_velocity_rad_s");
  offset_ = vector("action_offset_rad");
  scale_ = vector("action_scale");
  kp_ = vector("training_kp");
  kd_ = vector("training_kd");
  effort_ = vector("training_effort_limit_nm");
  speed_ = vector("training_velocity_limit_rad_s");
  history_frames_ = meta.at("history_frames");
  frame_width_ = meta.at("history_frame_width");
  goal_frames_ = meta.at("goal_frames");
  goal_stride_ = meta.at("goal_stride_policy_steps");
  period_ = meta.at("control_period_s");
  const int joints = names_.size();
  const int input_width = history_frames_ * frame_width_ + goal_frames_ * (2 * joints + 6);
  if (history_frames_ <= 0 || goal_frames_ <= 0 || goal_stride_ <= 0 ||
      frame_width_ != 6 + 3 * joints || period_ <= 0 ||
      meta.at("input").at("shape") != json::array({1, input_width}) ||
      meta.at("output").at("shape") != json::array({1, joints}) ||
      !meta.at("action_clip").is_null()) {
    throw std::runtime_error("StableSM: unsupported actor interface");
  }

  const auto ref = readJson(bundle / "reference/reference.json");
  if (ref.at("joint_names").get<std::vector<std::string>>() != names_ ||
      std::abs(ref.at("fps").get<double>() * period_ - 1.0) > 1e-6) {
    throw std::runtime_error("StableSM: reference order or sampling frequency mismatch");
  }
  const size_t frames = ref.at("joint_pos").size();
  if (frames == 0 || frames != ref.at("joint_vel").size() ||
      frames != ref.at("root_quat_w").size()) {
    throw std::runtime_error("StableSM: inconsistent reference lengths");
  }
  reference_.clear();
  for (size_t k = 0; k < frames; ++k) {
    ReferenceFrame frame;
    frame.content = ref.at("joint_pos").at(k).get<std::vector<float>>();
    const auto velocity = ref.at("joint_vel").at(k).get<std::vector<float>>();
    if (frame.content.size() != joints || velocity.size() != joints) {
      throw std::runtime_error("StableSM: reference joint width mismatch");
    }
    frame.content.insert(frame.content.end(), velocity.begin(), velocity.end());
    frame.rotation = rotation(ref.at("root_quat_w").at(k).get<std::array<double, 4>>());
    reference_.push_back(std::move(frame));
  }
  model_ = std::make_unique<ONNXRuntimeModel>();
  if (!model_->load((bundle / "actor.onnx").string())) {
    throw std::runtime_error("StableSM: ONNX load failed");
  }
  history_.resize(history_frames_ * frame_width_);
  observation_.resize(input_width);
  action_.resize(joints);
  reset();
}

void StableSMPolicy::reset(size_t reference_frame) {
  if (reference_frame >= reference_.size()) {
    throw std::runtime_error("StableSM: reference frame out of range");
  }
  frame_ = reference_frame;
  history_ready_ = false;
  std::fill(action_.begin(), action_.end(), 0.0f);
}

const std::vector<float>& StableSMPolicy::step(const Sensor& sensor) {
  const size_t n = names_.size();
  if (sensor.q.size() != n || sensor.dq.size() != n) {
    throw std::runtime_error("StableSM: sensor joint width mismatch");
  }
  const auto base = rotation(sensor.quat);
  const Eigen::Vector3d gravity = -base.row(2).transpose();
  std::vector<float> current;
  current.reserve(frame_width_);
  for (int i = 0; i < 3; ++i) current.push_back(gravity[i]);
  for (double x : sensor.gyro) current.push_back(x);
  for (size_t j = 0; j < n; ++j) current.push_back(sensor.q[j] - home_[j]);
  for (size_t j = 0; j < n; ++j) current.push_back(sensor.dq[j] - home_velocity_[j]);
  current.insert(current.end(), action_.begin(), action_.end());
  if (!history_ready_) {
    for (int h = 0; h < history_frames_; ++h) {
      std::copy(current.begin(), current.end(), history_.begin() + h * frame_width_);
    }
    history_ready_ = true;
  } else {
    std::move(history_.begin() + frame_width_, history_.end(), history_.begin());
    std::copy(current.begin(), current.end(), history_.end() - frame_width_);
  }
  std::copy(history_.begin(), history_.end(), observation_.begin());
  size_t content = history_.size();
  size_t orientation = content + goal_frames_ * 2 * n;
  for (int g = 0; g < goal_frames_; ++g) {
    const auto& ref = reference_[std::min(frame_ + g * goal_stride_, reference_.size() - 1)];
    std::copy(ref.content.begin(), ref.content.end(), observation_.begin() + content);
    content += ref.content.size();
    const Eigen::Matrix3d relative = base.transpose() * ref.rotation;
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 2; ++col) observation_[orientation++] = relative(row, col);
    }
  }
  if (!std::all_of(observation_.begin(), observation_.end(), [](float x) { return std::isfinite(x); })) {
    throw std::runtime_error("StableSM: non-finite observation");
  }
  action_ = model_->forward(observation_);
  if (action_.size() != n ||
      !std::all_of(action_.begin(), action_.end(), [](float x) { return std::isfinite(x); })) {
    throw std::runtime_error("StableSM: invalid ONNX action");
  }
  frame_ = std::min(frame_ + 1, reference_.size() - 1);
  return action_;
}

std::vector<double> StableSMPolicy::target() const {
  std::vector<double> result(names_.size());
  for (size_t j = 0; j < names_.size(); ++j) result[j] = offset_[j] + scale_[j] * action_[j];
  return result;
}

void StableSMPolicy::loadTorqueSpeedCurves(const std::filesystem::path& path) {
  const auto config = readJson(path);
  torque_speed_curves_.assign(names_.size(), {});
  for (const auto& entry : config.at("curves_by_joint_regex").items()) {
    const auto points = entry.value().get<std::vector<std::array<double, 2>>>();
    if (points.size() < 2 || points.front()[0] != 0.0) {
      throw std::runtime_error("StableSM: torque-speed curve must start at zero and have >=2 points");
    }
    for (size_t i = 0; i < points.size(); ++i) {
      if (!std::isfinite(points[i][0]) || !std::isfinite(points[i][1]) ||
          points[i][0] < 0 || points[i][1] < 0 ||
          (i && points[i][0] <= points[i-1][0])) {
        throw std::runtime_error("StableSM: invalid torque-speed points");
      }
    }
    const std::regex pattern(entry.key());
    for (size_t j = 0; j < names_.size(); ++j) {
      if (std::regex_match(names_[j], pattern)) {
        if (!torque_speed_curves_[j].empty()) throw std::runtime_error("StableSM: overlapping torque-speed patterns");
        torque_speed_curves_[j] = points;
      }
    }
  }
}

void StableSMPolicy::enableTorqueSpeedCurves(bool enabled) {
  if (enabled && torque_speed_curves_.size() != names_.size()) {
    throw std::runtime_error("StableSM: load torque-speed curves before enabling");
  }
  torque_speed_enabled_ = enabled;
}

std::vector<double> StableSMPolicy::torque(const Sensor& sensor,
                                         const std::vector<double>& target) const {
  if (sensor.q.size() != names_.size() || sensor.dq.size() != names_.size() ||
      target.size() != names_.size()) throw std::runtime_error("StableSM: torque input width mismatch");
  std::vector<double> result(names_.size());
  for (size_t j = 0; j < names_.size(); ++j) {
    double tau = std::clamp(kp_[j] * (target[j] - sensor.q[j]) - kd_[j] * sensor.dq[j],
                            -effort_[j], effort_[j]);
    if (torque_speed_enabled_ && !torque_speed_curves_[j].empty()) {
      const auto& curve = torque_speed_curves_[j];
      const double velocity = std::abs(sensor.dq[j]);
      double driving = curve.back()[1];
      for (size_t i = 1; i < curve.size(); ++i) {
        if (velocity < curve[i][0]) {
          const double blend = (velocity - curve[i-1][0]) / (curve[i][0] - curve[i-1][0]);
          driving = curve[i-1][1] + blend * (curve[i][1] - curve[i-1][1]);
          break;
        }
      }
      driving = std::min(effort_[j], driving);
      // Restrict driving torque; preserve the full nominal braking limit.
      const double lower = sensor.dq[j] <= 0 ? -driving : -effort_[j];
      const double upper = sensor.dq[j] >= 0 ? driving : effort_[j];
      tau = std::clamp(tau, lower, upper);
    }
    if ((sensor.dq[j] > speed_[j] && tau > 0) ||
        (sensor.dq[j] < -speed_[j] && tau < 0)) tau = 0;
    if (!std::isfinite(tau)) throw std::runtime_error("StableSM: non-finite torque");
    result[j] = tau;
  }
  return result;
}

}  // namespace leju

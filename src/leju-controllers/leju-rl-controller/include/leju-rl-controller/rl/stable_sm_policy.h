#pragma once

#include <array>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "leju-rl-controller/inference/inference_model.h"

namespace leju {

// Actor-only StableSM interface. No SDK transport, phase switch, or training DR.
// Joint vectors are in actor.json joint_names order, in rad and rad/s.
class StableSMPolicy {
 public:
  struct Sensor {
    std::vector<double> q, dq;
    std::array<double, 4> quat;  // world-from-base, wxyz
    std::array<double, 3> gyro;  // base frame, rad/s
  };

  void load(const std::filesystem::path& bundle);
  void reset(size_t reference_frame = 0);
  void loadTorqueSpeedCurves(const std::filesystem::path& path);
  void enableTorqueSpeedCurves(bool enabled);
  const std::vector<float>& step(const Sensor& sensor);
  std::vector<double> target() const;
  std::vector<double> torque(const Sensor& sensor,
                             const std::vector<double>& target) const;

  const std::vector<std::string>& jointNames() const { return names_; }
  const std::vector<double>& defaultPosition() const { return home_; }
  const std::vector<float>& observation() const { return observation_; }
  const std::vector<float>& actions() const { return action_; }
  double period() const { return period_; }
  size_t referenceFrame() const { return frame_; }

 private:
  struct ReferenceFrame {
    std::vector<float> content;
    Eigen::Matrix3d rotation;
  };
  std::vector<std::string> names_;
  std::vector<double> home_, home_velocity_, offset_, scale_, kp_, kd_, effort_, speed_;
  std::vector<ReferenceFrame> reference_;
  std::unique_ptr<InferenceModel> model_;
  std::vector<float> history_, observation_, action_;
  size_t frame_ = 0;
  int history_frames_ = 0, frame_width_ = 0, goal_frames_ = 0, goal_stride_ = 0;
  double period_ = 0.0;
  bool history_ready_ = false;
  bool torque_speed_enabled_ = false;
  std::vector<std::vector<std::array<double, 2>>> torque_speed_curves_;
};

}  // namespace leju

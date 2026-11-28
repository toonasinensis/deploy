// JSON-lines simulator transport. This binary has no SDK/DDS/hardware linkage.
#include <iostream>
#include <nlohmann/json.hpp>
#include "leju-rl-controller/rl/stable_sm_policy.h"

int main(int argc, char** argv) {
  using json = nlohmann::json;
  try {
    if (argc != 2) throw std::runtime_error("usage: stable_sm_offline BUNDLE");
    leju::StableSMPolicy policy;
    auto* output = std::cout.rdbuf(std::cerr.rdbuf());
    try { policy.load(argv[1]); }
    catch (...) { std::cout.rdbuf(output); throw; }
    std::cout.rdbuf(output);
    for (std::string line; std::getline(std::cin, line);) {
      const auto input = json::parse(line);
      leju::StableSMPolicy::Sensor sensor{
          input.at("q").get<std::vector<double>>(), input.at("dq").get<std::vector<double>>(),
          input.at("quat").get<std::array<double, 4>>(), input.at("gyro").get<std::array<double, 3>>()};
      const auto op = input.value("op", std::string("infer"));
      if (input.value("reset", false)) policy.reset(input.value("frame", size_t(0)));
      json result;
      if (op == "infer") {
        result["frame"] = policy.referenceFrame();
        result["actions"] = policy.step(sensor);
        result["obs"] = policy.observation();
        result["target"] = policy.target();
      } else if (op == "torque") {
        result["torque"] = policy.torque(sensor, input.at("target").get<std::vector<double>>());
      } else {
        throw std::runtime_error("StableSM: unsupported operation " + op);
      }
      std::cout << result.dump() << std::endl;
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
}

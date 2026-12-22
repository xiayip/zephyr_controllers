// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <memory>
#include <string>
namespace rclcpp_lifecycle { class LifecycleNode; }
namespace zephyr::mpc::preset {
struct PresetModel;
class PresetServer {
 public:
  PresetServer(std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
               std::shared_ptr<const PresetModel> scene, const std::string& joint_topic);
  ~PresetServer();
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <mpc_controller/control/ObservedCollision.h>
#include <mpc_controller/preset/PresetReference.h>
#include <ocs2_self_collision/PinocchioGeometryInterface.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

namespace zephyr::mpc::preset::test {
// Same independent joints as the Z2 fixed-arm task. Only the test creates an
// observed model; production receives the one constructed by CtrlComponent.
inline PresetScenePtr sceneFromUrdf(std::string xml, const std::string& srdf) {
  // The vehicle launch expands package paths before constructing MPC.
  const std::string prefix = "package://";
  for (auto pos = xml.find(prefix); pos != std::string::npos; pos = xml.find(prefix, pos)) {
    const auto start = pos + prefix.size();
    const auto slash = xml.find('/', start);
    if (slash == std::string::npos) throw std::runtime_error("Invalid resource");
    xml.replace(pos, slash - pos,
                ament_index_cpp::get_package_share_directory(xml.substr(start, slash - start)));
  }
  const std::vector<std::string> controlled{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
  // Deliberately reversed relative to the default configuration.
  const std::vector<std::string> observed{"omni_picker_finger_joint", "cargo_hatch_joint"};
  std::vector<std::string> fixed{"fl_wheel",          "fr_wheel",
                                 "rl_wheel",          "rr_wheel",
                                 "fl_steering_joint", "fr_steering_joint",
                                 "rl_steering_joint", "rr_steering_joint",
                                 "cargo_cover_joint", "omni_picker_finger_joint",
                                 "cargo_hatch_joint"};
  for (const auto& r : readMimicRelations(xml)) fixed.push_back(r.joint);
  auto arm = makeMimicGeometry(xml, false, fixed);
  auto model = std::make_shared<ObservedCollisionModel>(arm, xml, false, fixed, observed);
  using Pairs = std::vector<std::pair<std::string, std::string>>;
  ocs2::PinocchioGeometryInterface geometry(model->pin, Pairs{{"omni_picker_connector", "cargo_hatch_link"}});
  auto& gm = geometry.getGeometryModel();
  accelerateConvexCollisionMeshes(gm);
  const auto pairs = gm.collisionPairs;
  const auto refs = gm.geometryObjects.front().geometry.use_count();
  auto scene = makeScene(model, geometry, controlled, observed, xml, srdf);
  if (gm.collisionPairs != pairs || gm.geometryObjects.front().geometry.use_count() <= refs ||
      model.use_count() < 2)
    throw std::runtime_error("Preset must share immutable meshes and leave monitor pairs intact");
  return scene;
}
}  // namespace zephyr::mpc::preset::test

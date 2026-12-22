// SPDX-License-Identifier: Apache-2.0
#include "preset_geometry.hpp"
#include <mpc_controller/control/ObservedCollision.h>
#include <coal/shape/convex.h>
#include <ocs2_self_collision/PinocchioGeometryInterface.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/collision/collision.hpp>
#include <pinocchio/collision/distance.hpp>
#include <coal/BVH/BVH_model.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tinyxml2.h>
#include <algorithm>
#include <array>
#include <filesystem>
#include <limits>
#include <set>
#include <stdexcept>

namespace zephyr::mpc::preset {
namespace {
using Box = Eigen::AlignedBox3d;
using Pair = std::pair<std::string, std::string>;
constexpr auto hatch = "cargo_hatch_link";
constexpr auto frame = "cargo_frame_link";
constexpr auto finger = "omni_picker_finger_joint";
constexpr auto hinge = "cargo_hatch_joint";
constexpr auto tcp_name = "omni_picker_tcp";
constexpr double full_travel = 2.356194490192345;

void require(bool condition, const std::string& why) {
  if (!condition) throw std::runtime_error(why);
}

std::string attribute(const tinyxml2::XMLElement* e, const char* key) {
  const char* value = e ? e->Attribute(key) : nullptr;
  require(value && *value, std::string("Missing geometry attribute: ") + key);
  return value;
}

// Match the MPC planning URDF. Visual meshes and hardware tags never enter
// the collision loader. Use exactly the live collision scales and origins.
std::string resolveMeshes(const std::string& xml) {
  tinyxml2::XMLDocument doc;
  require(doc.Parse(xml.c_str()) == tinyxml2::XML_SUCCESS, "Invalid preset URDF");
  auto* robot = doc.FirstChildElement("robot");
  require(robot, "Missing URDF robot");
  while (auto* control = robot->FirstChildElement("ros2_control")) robot->DeleteChild(control);
  for (auto* link = robot->FirstChildElement("link"); link; link = link->NextSiblingElement("link")) {
    while (auto* visual = link->FirstChildElement("visual")) link->DeleteChild(visual);
    for (auto* c = link->FirstChildElement("collision"); c; c = c->NextSiblingElement("collision")) {
      auto* g = c->FirstChildElement("geometry");
      auto* mesh = g ? g->FirstChildElement("mesh") : nullptr;
      if (!mesh) continue;
      auto file = attribute(mesh, "filename");
      if (file.rfind("package://", 0) == 0) {
        const auto slash = file.find('/', 10);
        require(slash != std::string::npos, "Invalid package resource: " + file);
        file = ament_index_cpp::get_package_share_directory(file.substr(10, slash - 10)) + file.substr(slash);
      } else if (file.rfind("file://", 0) == 0)
        file.erase(0, 7);
      require(std::filesystem::path(file).is_absolute() && std::filesystem::is_regular_file(file),
              "Missing collision mesh: " + file);
      mesh->SetAttribute("filename", file.c_str());
    }
  }
  // The launch file strips xacro comments and the XML declaration.
  // Compare the same normalized robot element in the live RSP description.
  auto strip = [](auto&& self, tinyxml2::XMLElement* elem) -> void {
    for (auto* child = elem->FirstChild(); child;) {
      auto* next = child->NextSibling();
      if (child->ToComment())
        elem->DeleteChild(child);
      else if (child->ToElement())
        self(self, child->ToElement());
      child = next;
    }
  };
  strip(strip, robot);
  tinyxml2::XMLPrinter printer;
  robot->Accept(&printer);
  return printer.CStr();
}

std::set<Pair> exclusions(const std::string& srdf, const std::string& robot) {
  tinyxml2::XMLDocument doc;
  require(doc.Parse(srdf.c_str()) == tinyxml2::XML_SUCCESS, "Invalid preset SRDF");
  auto* root = doc.FirstChildElement("robot");
  require(attribute(root, "name") == robot, "Preset URDF/SRDF mismatch");
  bool group = false;
  std::set<Pair> disabled;
  for (auto* e = root->FirstChildElement(); e; e = e->NextSiblingElement()) {
    const std::string tag = e->Name();
    if (tag == "group" && attribute(e, "name") == "zephyr_arm_tcp") {
      auto* chain = e->FirstChildElement("chain");
      group = attribute(chain, "base_link") == "base_link" && attribute(chain, "tip_link") == tcp_name;
    } else if (tag == "disable_collisions") {
      disabled.emplace(std::minmax(attribute(e, "link1"), attribute(e, "link2")));
    } else if (tag == "enable_collisions" || tag == "disable_default_collisions" || tag == "xacro:include") {
      throw std::runtime_error("Unsupported or unexpanded preset collision rules");
    }
  }
  require(group && !disabled.empty(), "Missing Z2 chain or collision rules");
  return disabled;
}

struct Body {
  std::string name;
  bool arm, cargo;
  Eigen::Vector3d center, half;
  // Retain original mesh vertices for the independent swept-volume guard.
  std::shared_ptr<const std::vector<coal::Vec3s>> vertices;
};
std::shared_ptr<const std::vector<coal::Vec3s>> verticesOf(const pinocchio::GeometryObject& o) {
  if (auto* mesh = dynamic_cast<const coal::BVHModelBase*>(o.geometry.get())) {
    require(mesh->vertices && mesh->num_vertices && mesh->num_tris &&
                mesh->vertices->size() >= mesh->num_vertices,
            "Missing mesh: " + o.name);
    return mesh->vertices;
  }
  // MPC only converts validated closed convex meshes. The unique vertices
  // have the same extrema as the original triangles in every direction.
  if (auto* hull = dynamic_cast<const coal::ConvexBase*>(o.geometry.get())) {
    require(hull->points && hull->num_points && hull->points->size() >= hull->num_points,
            "Missing hull: " + o.name);
    return hull->points;
  }
  throw std::runtime_error("Missing Z2 triangle mesh: " + o.name);
}
}  // namespace

struct PresetModel {
  std::shared_ptr<const ObservedCollisionModel> owner;
  const ocs2::PinocchioInterface& pin;
  pinocchio::GeometryModel geometry;
  Eigen::MatrixXd expansion;
  std::array<int, 8> expanded{};
  pinocchio::FrameIndex base_id, tcp_id, hatch_id;
  std::vector<Body> bodies;
  std::vector<bool> cargo_pair;
  bool cover = false;
  std::string description;

  PresetModel(std::shared_ptr<const ObservedCollisionModel> observed,
              const ocs2::PinocchioGeometryInterface& source, const std::vector<std::string>& joints,
              const std::vector<std::string>& observed_names, const std::string& xml, const std::string& srdf)
      : owner(std::move(observed)),
        pin(owner->pin),
        geometry(source.getGeometryModel()),
        description(resolveMeshes(xml)) {
    const auto& m = pin.getModel();
    const auto& tree = *pin.getUrdfModelPtr();
    auto disabled = exclusions(srdf, tree.getName());
    require(joints.size() == 6 && observed_names.size() == 2 && m.nq == m.nv &&
                owner->state_map.cols() == 6 && owner->observed_map.cols() == 2,
            "Expected fixed six-axis MPC and two observed joints");
    expansion.resize(m.nq, 8);
    for (size_t i = 0; i < 8; ++i) {
      const std::string name = i < 6 ? "joint" + std::to_string(i + 1) : (i == 6 ? hinge : finger);
      const auto& names = i < 6 ? joints : observed_names;
      const auto it = std::find(names.begin(), names.end(), name);
      require(
          it != names.end() && m.existJointName(name) && tree.getJoint(name)->type == urdf::Joint::REVOLUTE,
          "Missing joint: " + name);
      expanded[i] = m.joints[m.getJointId(name)].idx_q();
      expansion.col(i) = (i < 6 ? owner->state_map : owner->observed_map).col(it - names.begin());
      require(expansion(expanded[i], i) == 1., "Invalid input map: " + name);
    }
    for (const auto* name : {"omni_picker_hand_narrow1_joint", "omni_picker_hand_wide1_joint",
                             "omni_picker_hand_narrow_loop_joint", "omni_picker_hand_wide_loop_joint"}) {
      require(m.existJointName(name) && expansion(m.joints[m.getJointId(name)].idx_q(), 7) != 0.,
              std::string("Missing picker coupling: ") + name);
    }
    const auto bodyFrame = [&](const std::string& name) {
      require(m.existFrame(name, pinocchio::BODY), "Missing Z2 link: " + name);
      return m.getFrameId(name, pinocchio::BODY);
    };
    base_id = bodyFrame("base_footprint");
    tcp_id = bodyFrame(tcp_name);
    hatch_id = bodyFrame(hatch);
    bodyFrame("cargo_cover_link");
    const auto& limits = tree.getJoint(hinge)->limits;
    require(tree.getJoint(hinge)->child_link_name == hatch && limits && limits->lower == 0. &&
                std::abs(limits->upper - full_travel) < 1e-6,
            "Invalid hatch travel");

    // Only change the local pair table. Never change the MPC monitor mask.
    geometry.removeAllCollisionPairs();
    std::set<std::string> required{"base_link",
                                   "link1",
                                   "link2",
                                   "link3",
                                   "link4",
                                   "link5",
                                   "zephyr_arm_flange_link",
                                   "camera_bottom_screw",
                                   "camera_left_color_frame",
                                   "camera_right_color_frame",
                                   "camera_rear_screw_L",
                                   "camera_rear_screw_R",
                                   "omni_picker_connector",
                                   "omni_picker_hand_narrow1_Link",
                                   "omni_picker_hand_narrow2_Link",
                                   "omni_picker_hand_narrow3_Link",
                                   "omni_picker_hand_narrow_loop_Link",
                                   "omni_picker_hand_wide1_Link",
                                   "omni_picker_hand_wide2_Link",
                                   "omni_picker_hand_wide3_Link",
                                   "omni_picker_hand_wide_loop_Link",
                                   frame,
                                   hatch};
    for (const auto& o : geometry.geometryObjects) {
      const auto& name = m.frames.at(o.parentFrame).name;
      auto link = tree.getLink(name);
      require(bool(link), "Unexpected collision body: " + name);
      while (link && link->name != "base_link") link = link->getParent();
      const bool arm = bool(link);
      const bool cargo = name == frame || name == hatch;
      if (name == "cargo_cover_link") cover = true;
      // An unrelated extra collision shape cannot replace a missing arm link.
      if (arm || cargo) required.erase(name);
      // Coal may lazily update local bounds. Do that only on a private copy.
      std::unique_ptr<coal::CollisionGeometry> local(o.geometry->clone());
      local->computeLocalAABB();
      const auto& bounds = local->aabb_local;
      const Eigen::Vector3d half = .5 * (bounds.max_ - bounds.min_);
      require(half.allFinite() && half.minCoeff() > 0., "Invalid collision bounds: " + name);
      bodies.push_back(
          {name, arm, cargo, .5 * (bounds.max_ + bounds.min_), half, arm || cargo ? verticesOf(o) : nullptr});
    }
    if (!required.empty()) throw std::runtime_error("Missing Z2 collision link: " + *required.begin());

    for (size_t i = 0; i < bodies.size(); ++i)
      for (size_t j = 0; j < i; ++j) {
        const Body& a = bodies[i];
        const Body& b = bodies[j];
        const auto moving = [](const Body& link) { return link.arm && link.name != "base_link"; };
        if (a.name == b.name || (!moving(a) && !moving(b))) continue;
        const bool cargo = a.cargo || b.cargo;
        if (!cargo && disabled.count(std::minmax(a.name, b.name))) continue;
        geometry.addCollisionPair(pinocchio::CollisionPair(j, i));
        cargo_pair.push_back(cargo);
      }
    require(geometry.collisionPairs.size() == cargo_pair.size() &&
                std::count(cargo_pair.begin(), cargo_pair.end(), true) >= 40,
            "Incomplete Z2 collision mask");
  }
};

PresetScenePtr makeSceneForModel(std::shared_ptr<const ObservedCollisionModel> observed,
                                  const ocs2::PinocchioGeometryInterface& geometry,
                                  const std::vector<std::string>& joints,
                                  const std::vector<std::string>& observed_names, const std::string& urdf) {
  require(bool(observed), "Missing MPC observation model");
  if (observed->pin.getUrdfModelPtr()->getName() != "z2" ||
      std::find(observed_names.begin(), observed_names.end(), hinge) == observed_names.end())
    return {};
  return makeScene(std::move(observed), geometry, joints, observed_names, urdf, presetSemantics("z2_bringup"));
}

PresetScenePtr makeScene(std::shared_ptr<const ObservedCollisionModel> observed,
                         const ocs2::PinocchioGeometryInterface& geometry,
                         const std::vector<std::string>& joints,
                         const std::vector<std::string>& observed_names, const std::string& urdf,
                         const std::string& srdf) {
  require(bool(observed), "Missing MPC observation model");
  return std::make_shared<PresetModel>(std::move(observed), geometry, joints, observed_names, urdf, srdf);
}
bool matchesDescription(const PresetScenePtr& scene, const std::string& description) {
  return scene && scene->description == resolveMeshes(description);
}

struct PresetState::Data {
  PresetScenePtr scene;
  pinocchio::Data fk;
  pinocchio::GeometryData gd;
  Eigen::VectorXd independent, q;
  std::vector<Box> boxes;

  explicit Data(PresetScenePtr model)
      : scene(std::move(model)),
        fk(scene->pin.getModel()),
        gd(scene->geometry),
        independent(Eigen::VectorXd::Constant(8, NAN)),
        q(scene->pin.getModel().nq),
        boxes(scene->bodies.size()) {}

  bool valid(size_t j, double value, double tolerance) const {
    const auto& m = scene->pin.getModel();
    const auto idx = scene->expanded[j];
    return presetInBounds(value, m.lowerPositionLimit[idx], m.upperPositionLimit[idx], tolerance);
  }

  void update(const std::vector<double>& arm) {
    if (arm.size() != 6) throw std::invalid_argument("Expected six arm positions");
    for (size_t j = 0; j < 6; ++j) independent[j] = arm[j];
    q.noalias() = scene->expansion * independent;
    q += scene->owner->offset;
    if (!q.allFinite()) throw std::runtime_error("Invalid or missing Z2 joint feedback");
    pinocchio::forwardKinematics(scene->pin.getModel(), fk, q);
  }

  Eigen::Isometry3d pose(pinocchio::FrameIndex i) {
    const auto& p = pinocchio::updateFramePlacement(scene->pin.getModel(), fk, i);
    return Eigen::Isometry3d(p.toHomogeneousMatrix());
  }

  void place() {
    pinocchio::updateGeometryPlacements(scene->pin.getModel(), fk, scene->geometry, gd);
    for (size_t i = 0; i < boxes.size(); ++i) {
      const auto& t = gd.oMg[i];
      const auto& part = scene->bodies[i];
      const Eigen::Vector3d c = t.act(part.center);
      const Eigen::Vector3d h = t.rotation().cwiseAbs() * part.half;
      if (!c.allFinite() || !h.allFinite()) throw std::runtime_error("Invalid body transform");
      boxes[i] = Box(c - h, c + h);
    }
  }

  // Tight vertex bounds for the stationary arm and the entire rotating panel.
  Box exactBox(size_t i) const {
    Box box;
    for (const auto& vertex : *scene->bodies[i].vertices) {
      const Eigen::Vector3d p = gd.oMg[i].act(vertex);
      if (!p.allFinite()) throw std::runtime_error("Invalid sweep vertex");
      box.extend(p);
    }
    return box;
  }
};

PresetState::PresetState(PresetScenePtr scene) : d_(std::make_unique<Data>(std::move(scene))) {}
PresetState::~PresetState() = default;

void PresetState::observe(double h, double f) {
  require(d_->valid(6, h, 0.) && d_->valid(7, f, 0.), "Invalid hatch or picker position");
  d_->independent[6] = h;
  d_->independent[7] = f;
}

bool PresetState::armInBounds(const std::vector<double>& arm, double tolerance) const {
  if (arm.size() != 6) return false;
  for (size_t j = 0; j < 6; ++j)
    if (!d_->valid(j, arm[j], tolerance)) return false;
  return true;
}

Eigen::Isometry3d PresetState::tcp(const std::vector<double>& arm) {
  d_->update(arm);
  return d_->pose(d_->scene->base_id).inverse() * d_->pose(d_->scene->tcp_id);
}

double PresetState::clearance(const std::vector<double>& arm, double tolerance, double margin) {
  if (!armInBounds(arm, tolerance)) return 0.;
  d_->update(arm);
  d_->place();
  const auto& scene = *d_->scene;
  double closest = margin + .030;
  for (size_t i = 0; i < scene.cargo_pair.size(); ++i) {
    const auto& pair = scene.geometry.collisionPairs[i];
    const bool cargo = scene.cargo_pair[i];
    const double lower2 = d_->boxes[pair.first].squaredExteriorDistance(d_->boxes[pair.second]);
    if (lower2 > (cargo ? closest * closest : 0.)) continue;
    if (pinocchio::computeCollision(scene.geometry, d_->gd, i)) return 0.;
    if (!cargo) continue;
    const auto distance = pinocchio::computeDistance(scene.geometry, d_->gd, i).min_distance;
    if (!std::isfinite(distance) || distance == std::numeric_limits<double>::max())
      throw std::runtime_error("Invalid Coal cargo distance");
    closest = std::min(closest, distance);
  }
  return closest;
}

void PresetState::checkHatchSweep(const std::vector<double>& arm) {
  const auto& scene = *d_->scene;
  require(!scene.cover && armInBounds(arm, .01), "Invalid arm pose or top cover present");
  // Use a private snapshot. Never write the swept angle into the measured state.
  Data sweep(d_->scene);
  sweep.independent = d_->independent;
  sweep.update(arm);
  sweep.place();
  std::vector<std::pair<size_t, Box>> parts;
  std::vector<size_t> panels;
  Box panel;
  for (size_t i = 0; i < scene.bodies.size(); ++i) {
    if (scene.bodies[i].arm) parts.emplace_back(i, sweep.exactBox(i));
    if (scene.bodies[i].name == hatch) {
      panels.push_back(i);
      panel.extend(sweep.exactBox(i));
    }
  }
  const Eigen::Vector3d center = sweep.pose(scene.hatch_id).translation();
  const double radius = (panel.min() - center).cwiseAbs().cwiseMax((panel.max() - center).cwiseAbs()).norm();
  constexpr double step = full_travel / 135.;
  const double minimum = .010 + radius * step * .5;
  for (int k = 135; k >= 0; --k) {
    sweep.independent[6] = k * step;
    sweep.update(arm);
    sweep.place();
    Box at_angle;
    for (size_t i : panels) at_angle.extend(sweep.exactBox(i));
    for (const auto& [id, part] : parts) {
      if (!(at_angle.squaredExteriorDistance(part) > minimum * minimum))
        throw std::runtime_error("Insufficient hatch sweep clearance at " + std::to_string(k * step) +
                                 " rad: " + scene.bodies[id].name);
    }
  }
}
}  // namespace zephyr::mpc::preset

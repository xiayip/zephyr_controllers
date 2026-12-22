// SPDX-License-Identifier: Apache-2.0
#include "preset_geometry.hpp"
#include "preset_fixture.hpp"
#include "preset_path.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <boost/process.hpp>
#include <gtest/gtest.h>
#include <tinyxml2.h>

namespace {
using namespace zephyr::mpc::preset;
using zephyr::mpc::preset::test::sceneFromUrdf;
namespace bp = boost::process;

TEST(PresetGeometry, InvalidDescriptionStopsBeforePreflight) {
  EXPECT_THROW(generate({}, Generate::Request{}, {}), std::runtime_error);
  EXPECT_THROW(checkHatch({}, Hatch::Request{}, {}), std::runtime_error);
}

// No ROS entities or controller actions. Use the installed vehicle assembly
// when running in a Z2 workspace. Generic arm-only builds need no Z2 model.
TEST(PresetGeometry, Z2CargoAndHatchUseLiveCoupledGeometry) {
  std::string description;
  try {
    description = ament_index_cpp::get_package_share_directory("z2_description") + "/urdf/z2.urdf.xacro";
    (void)ament_index_cpp::get_package_share_directory("z2_bringup");
  } catch (const ament_index_cpp::PackageNotFoundError&) {
    GTEST_SKIP() << "Requires Z2 description and bringup data";
  }
  bp::ipstream xml;
  bp::child proc(ament_index_cpp::get_package_prefix("xacro") + "/bin/xacro", description,
                 "use_mock_hardware:=true", "cargo_cover_installed:=false", bp::std_out > xml);
  const std::string urdf(std::istreambuf_iterator<char>(xml), {});
  proc.wait();
  ASSERT_EQ(proc.exit_code(), 0);
  auto srdf = presetSemantics("z2_bringup");
  auto scene = sceneFromUrdf(urdf, srdf);
  PresetState robot(scene);
  const Arm sleep{0., 0., .05, 0., 0., 0.};
  EXPECT_THROW(robot.tcp(sleep), std::runtime_error);
  EXPECT_THROW(robot.observe(NAN, 0.), std::runtime_error);
  EXPECT_THROW(robot.observe(0., 1.01), std::runtime_error);
  robot.observe(2.017163038, 2. / 255.);
  EXPECT_NO_THROW(robot.checkHatchSweep(sleep));
  EXPECT_GE(robot.clearance(sleep, .01, .02), .02);
  auto outside = sleep;
  outside[0] = 20.;
  EXPECT_DOUBLE_EQ(robot.clearance(outside, .01, .02), 0.);
  // The recorded incident is tied to the v0.6 assembly with a 213 mm mount.
  const Arm held{-.4954907894, 1.521371961, .7033512, -.26845488, -.05484131, .64812636};
  const auto tcp = robot.tcp(held);
  tinyxml2::XMLDocument description_xml;
  ASSERT_EQ(description_xml.Parse(urdf.c_str()), tinyxml2::XML_SUCCESS);
  bool recorded_mount = false;
  for (auto* joint = description_xml.RootElement()->FirstChildElement("joint"); joint;
       joint = joint->NextSiblingElement("joint")) {
    if (joint->Attribute("name", "ranger_to_zephyr_arm_joint")) {
      const auto* origin = joint->FirstChildElement("origin");
      recorded_mount = origin && origin->Attribute("xyz", "0.235 0 0.213");
    }
  }
  if (!recorded_mount) GTEST_SKIP() << "Recorded clearance requires the 213 mm arm mount";
  EXPECT_NEAR(tcp.translation().z(), .541844628, 1e-6);
  EXPECT_NEAR(tcp.translation().x(), .078497635, 1e-6);
  EXPECT_NEAR(tcp.translation().y(), .311578165, 1e-6);
  EXPECT_NEAR(robot.clearance(held, .01, .02), .012250915, 2e-6);
  EXPECT_THROW(robot.checkHatchSweep(held), std::runtime_error);
  const Arm pick{-1.57066221, .342849873, .328885126, -.872488178, .0000123009, .0000414484};
  const auto check = [&](const Arm& q) { return robot.clearance(q, .01, .02); };
  const PresetLimits limits{
      {.48, .36, .36, .60, .60, .60}, {2.88, 2.4, 2.4, 4.8, 4.8, 4.8}, {28.8, 24, 24, 48, 48, 48}};
  auto path = planPreset(held, pick, limits, .02, check);
  ASSERT_EQ(path.via.size(), 6u);
  EXPECT_GE(check(path.via), .02);
  EXPECT_NEAR(check(pick), .0222131, 2e-6);
  // A second scratch state cannot change the first state's observation.
  PresetState other(scene);
  other.observe(2.017163038, 1.);
  EXPECT_GT(other.clearance(pick, .01, .02), check(pick) + .0005);
  other.observe(0., 0.);
  EXPECT_EQ(other.clearance(held, .01, .02), 0.);
  EXPECT_NEAR(check(held), .012250915, 2e-6);

  EXPECT_TRUE(matchesDescription(scene, urdf));
  Generate::Request req;
  req.positions = pick;
  req.max_velocity = limits.velocity;
  req.max_acceleration = limits.acceleration;
  req.max_jerk = limits.jerk;
  req.joint_limit_tolerance = .01;
  req.cargo_clearance = .02;
  Measurement measurement{1000000000, held, 2.017163038, 2. / 255.};
  auto read = [&] {
    measurement.stamp_ns += 40000000;
    return measurement;
  };
  auto result = generate(scene, req, read);
  ASSERT_TRUE(result.success);
  EXPECT_EQ(result.via, path.via);
  ASSERT_EQ(result.time_from_start.size(), path.points.size());
  EXPECT_NEAR(result.minimum_clearance, .012250915, 2e-6);
  EXPECT_EQ(result.whole_body_references.front().posture.position, held);
  EXPECT_EQ(result.whole_body_references.back().posture.position, pick);
  EXPECT_EQ(result.waypoints.front().header.frame_id, "base_footprint");
  EXPECT_THROW(generate(scene, req,
                        [&] {
                          measurement.hatch -= .02;
                          return read();
                        }),
               std::runtime_error);
  measurement.hatch = 2.017163038;
  EXPECT_THROW(generate(scene, req,
                        [&] {
                          measurement.picker += .02;
                          return read();
                        }),
               std::runtime_error);
  measurement.picker = 2. / 255.;
  req.cargo_clearance = .009;
  EXPECT_THROW(generate(scene, req, read), std::runtime_error);
  req.cargo_clearance = .02;
  measurement.hatch = 0.;
  EXPECT_THROW(generate(scene, req, read), std::runtime_error);
  measurement.hatch = 2.017163038;
  req.require_settled_start = true;
  measurement.arm = sleep;
  unsigned int updates = 0;
  // Move once after the first four distinct settling samples. A guard
  // that kept the old trajectory would return the original first knot.
  const auto rebuilt = generate(scene, req, [&] {
    if (++updates == 5) measurement.arm[0] += .012;
    return read();
  });
  ASSERT_TRUE(rebuilt.success);
  EXPECT_EQ(rebuilt.whole_body_references.front().posture.position, measurement.arm);
  measurement.arm = held;
  Hatch::Request guard;
  EXPECT_THROW(checkHatch(scene, guard, read), std::runtime_error);
  measurement.arm = sleep;
  auto verified = checkHatch(scene, guard, read);
  ASSERT_TRUE(verified.success);
  guard.anchor = verified.anchor;
  measurement.hatch = 1.;
  EXPECT_TRUE(checkHatch(scene, guard, read).success);
  measurement.arm[0] += .02;
  EXPECT_THROW(checkHatch(scene, guard, read), std::runtime_error);

  // A misplaced camera part must not be masked by an extra collision
  // shape on another arm link. The total cargo pair count stays at 40.
  auto* root = description_xml.RootElement();
  tinyxml2::XMLElement* parent = nullptr;
  tinyxml2::XMLElement* link = nullptr;
  for (auto* e = root->FirstChildElement(); e; e = e->NextSiblingElement()) {
    if (auto* child = e->FirstChildElement("child"); child && child->Attribute("link", "camera_rear_screw_R"))
      parent = e->FirstChildElement("parent");
    if (e->Attribute("name", "link2") && e->FirstChildElement("collision")) link = e;
  }
  ASSERT_NE(parent, nullptr);
  ASSERT_NE(link, nullptr);
  parent->SetAttribute("link", "ranger_base_link");
  link->InsertEndChild(link->FirstChildElement("collision")->DeepClone(&description_xml));
  tinyxml2::XMLPrinter invalid;
  description_xml.Print(&invalid);
  EXPECT_FALSE(matchesDescription(scene, invalid.CStr()));
  EXPECT_THROW(sceneFromUrdf(invalid.CStr(), srdf), std::runtime_error);
}
}  // namespace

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
  EXPECT_THROW(HatchGuard(nullptr), std::runtime_error);
}

// No ROS entities or controller actions. Use the installed vehicle assembly
// when running in a Z2 workspace. Generic arm-only builds need no Z2 model.
class Z2Preset : public ::testing::Test {
 protected:
  std::string urdf, srdf;
  PresetScenePtr scene;

  void SetUp() override {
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
    urdf.assign(std::istreambuf_iterator<char>(xml), {});
    proc.wait();
    ASSERT_EQ(proc.exit_code(), 0);
    srdf = presetSemantics("z2_bringup");
    scene = sceneFromUrdf(urdf, srdf);
  }

  bool recordedMount() const {
    tinyxml2::XMLDocument xml;
    if (xml.Parse(urdf.c_str()) != tinyxml2::XML_SUCCESS) return false;
    for (auto* j = xml.RootElement()->FirstChildElement("joint"); j; j = j->NextSiblingElement("joint")) {
      if (j->Attribute("name", "ranger_to_zephyr_arm_joint")) {
        auto* origin = j->FirstChildElement("origin");
        return origin && origin->Attribute("xyz", "0.235 0 0.213");
      }
    }
    return false;
  }
};

TEST_F(Z2Preset, CargoAndHatchUseLiveCoupledGeometry) {
  PresetState robot(scene);
  const Arm sleep{0., 0., .05, 0., 0., 0.};
  EXPECT_THROW(robot.tcp(sleep), std::runtime_error);
  EXPECT_THROW(robot.observe(NAN, 0.), std::runtime_error);
  EXPECT_THROW(robot.observe(0., 1.01), std::runtime_error);
  robot.observe(2.017163038, 2. / 255.);
  EXPECT_NO_THROW(robot.checkHatchSweep({0, sleep, 2.017163038, 2. / 255.}));
  EXPECT_GE(robot.clearance(sleep, .01, .02), .02);
  auto outside = sleep;
  outside[0] = 20.;
  EXPECT_DOUBLE_EQ(robot.clearance(outside, .01, .02), 0.);
  // The recorded incident is tied to the v0.6 assembly with a 213 mm mount.
  const Arm held{-.4954907894, 1.521371961, .7033512, -.26845488, -.05484131, .64812636};
  const auto tcp = robot.tcp(held);
  tinyxml2::XMLDocument description_xml;
  ASSERT_EQ(description_xml.Parse(urdf.c_str()), tinyxml2::XML_SUCCESS);
  if (!recordedMount()) GTEST_SKIP() << "Recorded clearance requires the 213 mm arm mount";
  EXPECT_NEAR(tcp.translation().z(), .541844628, 1e-6);
  EXPECT_NEAR(tcp.translation().x(), .078497635, 1e-6);
  EXPECT_NEAR(tcp.translation().y(), .311578165, 1e-6);
  EXPECT_NEAR(robot.clearance(held, .01, .02), .012250915, 2e-6);
  EXPECT_THROW(robot.checkHatchSweep({0, held, 2.017163038, 2. / 255.}), std::runtime_error);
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

  HatchGuard guard(scene);
  measurement.arm = held;
  EXPECT_THROW(guard.check(Hatch::Request{}, read), std::runtime_error);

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

TEST_F(Z2Preset, HatchAllowsUnloadingWithSufficientClearance) {
  if (!recordedMount()) GTEST_SKIP();
  // Recorded Pick return. The TCP crosses the dispatch tolerance at the second pose.
  Measurement m{1000000000, {-.00268447, .00843689, .04908888, -.00498544, -.00651942, .00498544}, 2., 1.};
  auto read = [&] {
    m.stamp_ns += 40000000;
    return m;
  };
  HatchGuard guard(scene);
  Hatch::Request watch;
  watch.anchor = guard.check(Hatch::Request{}, read).anchor;
  ASSERT_EQ(watch.anchor.size(), 7u);
  m.arm = {-.00268447, .01035437, .04717141, -.00728641, -.00651942, .00536893};
  m.hatch = 1.99;
  EXPECT_TRUE(guard.check(watch, read).success);
  const Arm relaxed{-.0023, .02799, .03912, -.05139, -.01112, .0092};
  const auto start = m.arm;
  for (int i = 1; i <= 100; ++i) {
    m.arm = interpolateArm(start, relaxed, i / 100.);
    m.hatch = 1.99 * (1. - i / 100.);
    m.picker = 1. - i / 100.;
    auto result = guard.check(watch, read);
    ASSERT_TRUE(result.success);
    EXPECT_EQ(result.anchor, watch.anchor);
  }
  // A sudden jump cannot borrow the clearance of the last resting pose.
  m.arm[0] += .4;
  EXPECT_THROW(guard.check(watch, read), std::runtime_error);
  m.arm = relaxed;
  EXPECT_THROW(guard.check(watch, read), std::runtime_error);
}

TEST_F(Z2Preset, HatchChecksIntermediateAnglesAndCoupledToolMeshes) {
  if (!recordedMount()) GTEST_SKIP();
  PresetState robot(scene);
  // Offline geometry fixtures, never motion targets. Both door endpoints clear
  // the flange, but the panel intersects it partway through the stroke.
  Measurement m{1, {-.43592443, 1.87751329, .84627682, -.11233054, -.31207165, .93340241}, 2., 0.};
  EXPECT_THROW(robot.checkHatchSweep(m), std::runtime_error);
  // A finger is within 5 mm of the panel during the sweep.
  m.arm = {-.69694126, 1.415792, .9481084, -.73051155, .26933411, .71519796};
  EXPECT_THROW(robot.checkHatchSweep(m), std::runtime_error);
  // A camera screw falls inside the angular interpolation allowance.
  m.arm = {-.14793368, 1.96996139, .61502713, .08685889, -.38856873, .67005909};
  EXPECT_THROW(robot.checkHatchSweep(m), std::runtime_error);
  // Overlapping boxes alone cannot establish a violation.
  m.arm = {-.29601787, 2.07309251, .34014321, -.35961101, .09835654, .24743672};
  m.picker = 1.;
  EXPECT_NO_THROW(robot.checkHatchSweep(m));
}

TEST_F(Z2Preset, WatchStopsAsFingerApproachesSweepWithArmStationary) {
  if (!recordedMount()) GTEST_SKIP();
  Measurement m{1000000000, {-.69694126, 1.350792, .9481084, -.73051155, .26933411, .71519796}, 2., 0.};
  auto read = [&] {
    m.stamp_ns += 40000000;
    return m;
  };
  HatchGuard guard(scene);
  Hatch::Request watch;
  watch.anchor = guard.check(Hatch::Request{}, read).anchor;
  // At rest the gap is 27 mm. Move the coupled finger towards the panel.
  for (int i = 1; i <= 100; ++i) {
    m.picker = i * .005;
    m.hatch -= .01;
    try {
      ASSERT_TRUE(guard.check(watch, read).success);
    } catch (const std::runtime_error& e) {
      EXPECT_GT(m.picker, .1);
      EXPECT_NE(std::string(e.what()).find("omni_picker_hand_narrow3_Link"), std::string::npos);
      EXPECT_NE(std::string(e.what()).find("gap_m="), std::string::npos);
      EXPECT_NE(std::string(e.what()).find("required_m="), std::string::npos);
      EXPECT_THROW(guard.check(watch, read), std::runtime_error);
      return;
    }
  }
  FAIL() << "Guard missed a closing finger";
}

TEST_F(Z2Preset, HatchWatchRequiresMatchingPreflightAndValidFeedback) {
  Measurement m{1000000000, {0., 0., .05, 0., 0., 0.}, 2., 0.};
  auto read = [&] {
    m.stamp_ns += 40000000;
    return m;
  };
  HatchGuard guard(scene);
  Hatch::Request watch;
  watch.anchor = {0., 0., .05, 0., 0., 0., 0.};
  EXPECT_THROW(guard.check(watch, read), std::runtime_error);
  watch.anchor = guard.check(Hatch::Request{}, read).anchor;
  auto same = [&] { return m; };
  EXPECT_TRUE(guard.check(watch, same).success);
  m.arm[1] += .001;
  EXPECT_THROW(guard.check(watch, same), std::runtime_error);
  watch.anchor = guard.check(Hatch::Request{}, read).anchor;
  watch.anchor.back() = 1.;
  EXPECT_THROW(guard.check(watch, read), std::runtime_error);
  watch.anchor = guard.check(Hatch::Request{}, read).anchor;
  m.stamp_ns -= 50000000;
  EXPECT_THROW(guard.check(watch, read), std::runtime_error);
  watch.anchor = guard.check(Hatch::Request{}, read).anchor;
  m.stamp_ns += kPresetFeedbackNs - 40000000;
  EXPECT_THROW(guard.check(watch, read), std::runtime_error);
  watch.anchor = guard.check(Hatch::Request{}, read).anchor;
  m.picker = 1.01;
  EXPECT_THROW(guard.check(watch, read), std::runtime_error);
  m.picker = 0.;
  watch.anchor = guard.check(Hatch::Request{}, read).anchor;
  m.hatch = -.01;
  EXPECT_THROW(guard.check(watch, read), std::runtime_error);
  m.hatch = 2.;
  watch.anchor = guard.check(Hatch::Request{}, read).anchor;
  m.arm[3] = NAN;
  EXPECT_THROW(guard.check(watch, read), std::runtime_error);
}
TEST_F(Z2Preset, HatchOverlapRequiresACommittedClearSuffixAndFreshMeasuredProgress) {
  if (!recordedMount()) GTEST_SKIP();
  using zephyr::mpc::TimedMotion;
  const Arm sleep{0., 0., .05, 0., 0., 0.};
  const Arm blocked{-.43592443, 1.87751329, .84627682, -.11233054, -.31207165, .93340241};
  auto goal = std::make_shared<TimedMotion::Goal>();
  goal->mode = TimedMotion::Goal::TIMED_PATH;
  goal->posture_weight = 100.;
  for (const auto& q : {sleep, sleep, blocked, sleep, sleep}) {
    auto& body = goal->whole_body_references.emplace_back();
    body.posture.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    body.posture.position = q;
    goal->time_from_start.push_back(.02 * goal->time_from_start.size());
  }
  TimedMotion active{goal, "return", 0.};
  auto motion = [&] { return active; };
  HatchGuard guard(scene);
  Measurement m{1000000000, sleep, 2., 0.};
  auto read = [&] { return m; };
  EXPECT_FALSE(guard.begin("other", read, motion).ready);
  EXPECT_FALSE(guard.begin("return", read, motion).ready);
  m.stamp_ns += 20000000;
  active.elapsed = .02;
  EXPECT_FALSE(guard.begin("return", read, motion).ready);  // A future obstruction.
  active.elapsed = .065;
  EXPECT_FALSE(guard.begin("return", read, motion).ready);  // Repeated frame.
  m.stamp_ns += 20000000;
  m.arm[0] = .1;
  EXPECT_FALSE(guard.begin("return", read, motion).ready);  // Arm trailing the suffix.
  m.arm = sleep;
  m.stamp_ns += 20000000;
  EXPECT_FALSE(guard.begin("return", read, motion).ready);  // Moving too fast.
  m.stamp_ns += 20000000;
  int calls = 0;
  auto canceled = [&] { return ++calls == 1 ? active : TimedMotion{}; };
  EXPECT_FALSE(guard.begin("return", read, canceled).ready);
  m.stamp_ns += 20000000;
  auto result = guard.begin("return", read, motion);
  ASSERT_TRUE(result.success && result.ready);
  Hatch::Request watch;
  watch.anchor = result.anchor;
  m.stamp_ns += 20000000;
  m.hatch -= .02;
  EXPECT_TRUE(guard.check(watch, read).success);
  m.stamp_ns += 20000000;
  m.arm = blocked;
  EXPECT_THROW(guard.check(watch, read), HatchClearanceError);
  EXPECT_THROW(guard.check(watch, read), std::runtime_error);
}

TEST_F(Z2Preset, HatchOverlapRejectsInvalidPosturesAndStaleCandidates) {
  using zephyr::mpc::TimedMotion;
  Measurement m{1000000000, {0., 0., .05, 0., 0., 0.}, 2., .5};
  auto read = [&] { return m; };
  auto g = std::make_shared<TimedMotion::Goal>();
  g->mode = TimedMotion::Goal::TIMED_PATH;
  g->posture_weight = 100.;
  g->time_from_start = {0., .02};
  g->whole_body_references.resize(2);
  TimedMotion active{g, "a", 0.};
  auto motion = [&] { return active; };
  HatchGuard guard(scene);
  EXPECT_THROW(guard.begin("a", read, motion), std::runtime_error);
  for (auto& body : g->whole_body_references) {
    body.posture.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    body.posture.position = m.arm;
  }
  EXPECT_FALSE(guard.begin("a", read, motion).ready);
  m.stamp_ns += kPresetFeedbackNs;
  EXPECT_FALSE(guard.begin("a", read, motion).ready);
  m.stamp_ns += 20000000;
  m.picker += .05;
  EXPECT_FALSE(guard.begin("a", read, motion).ready);
  active.id = "b";
  EXPECT_FALSE(guard.begin("b", read, motion).ready);
  m.stamp_ns -= 20000000;
  EXPECT_THROW(guard.begin("b", read, motion), std::runtime_error);
}
}  // namespace

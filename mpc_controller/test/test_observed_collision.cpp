// SPDX-License-Identifier: Apache-2.0
#include <mpc_controller/control/ObservedCollision.h>
#include "../src/control/ClearanceCost.h"
#include <ocs2_core/soft_constraint/StateSoftConstraint.h>
#include <ocs2_core/penalties/penalties/ThresholdRelaxedBarrierPenalty.h>
#include <gtest/gtest.h>
#include <coal/BVH/BVH_model.h>
#include <coal/BV/OBBRSS.h>
#include <limits>

using namespace ocs2;
using namespace zephyr::mpc;
namespace {
sensor_msgs::msg::JointState packet(double stamp, std::vector<std::string> names, std::vector<double> positions) {
    sensor_msgs::msg::JointState m;
    m.header.stamp.sec = static_cast<int>(stamp);
    m.header.stamp.nanosec = static_cast<unsigned>((stamp - m.header.stamp.sec) * 1e9);
    m.name = std::move(names); m.position = std::move(positions); return m;
}

TEST(CollisionJointFeedback, PartialMessagesCannotRefreshMissingJointsOrPausedClocks) {
    CollisionJointFeedback feedback({"door", "jaw"}, .25);
    EXPECT_FALSE(feedback.fresh(feedback.latest(), 10., 1000000));
    feedback.receive(packet(10., {"door"}, {.2}), 10., 1000000);
    EXPECT_FALSE(feedback.latch(feedback.latest(), 10., 1000000));
    feedback.receive(packet(10., {"jaw"}, {.3}), 10., 1000000);
    ASSERT_TRUE(feedback.latch(feedback.latest(), 10., 1000000));
    const auto frozen = feedback.solverSample();
    feedback.receive(packet(10.2, {"door"}, {.4}), 10.2, 1200000);
    EXPECT_DOUBLE_EQ(feedback.solverSample()->positions[0], .2);
    ASSERT_TRUE(feedback.latch(feedback.latest(), 10.2, 1200000));
    EXPECT_DOUBLE_EQ(frozen->positions[0], .2);
    EXPECT_DOUBLE_EQ(feedback.solverSample()->positions[0], .4);
    EXPECT_FALSE(feedback.latch(feedback.latest(), 10.26, 1260000)); // jaw is old
    feedback.receive(packet(10., {"jaw"}, {.3}), 10.2, 1240000);
    EXPECT_FALSE(feedback.latch(feedback.latest(), 10.2, 1500000)); // ROS clock stopped
    feedback.receive(packet(10.3, {"door", "jaw"}, {.5, .6}), 10.3, 1300000);
    ASSERT_TRUE(feedback.latch(feedback.latest(), 10.3, 1300000));
    feedback.receive(packet(10., {"door", "jaw"}, {0., 0.}), 10.31, 1310000);
    EXPECT_DOUBLE_EQ(feedback.latest()->positions[0], .5); // reordered packet ignored
    EXPECT_FALSE(feedback.latch(feedback.latest(), 10.56, 1560000));
}

TEST(CollisionJointFeedback, RejectsInvalidPositionsDuplicatesAndFutureTimeThenRecovers) {
    CollisionJointFeedback feedback({"door"}, .25);
    for (const auto& message : {
            packet(10., {"door"}, {std::numeric_limits<double>::quiet_NaN()}),
            packet(10., {"door"}, {}), packet(10., {"door", "door"}, {0., 1.}),
            packet(11., {"door"}, {0.})}) {
        feedback.receive(message, 10., 1000000);
        EXPECT_FALSE(feedback.latch(feedback.latest(), 10., 1000000));
    }
    feedback.receive(packet(10., {"door"}, {.2}), 10., 1000000);
    EXPECT_TRUE(feedback.latch(feedback.latest(), 10., 1000000));
    feedback.receive(packet(10.1, {"door"}, {std::numeric_limits<double>::infinity()}), 10.1, 1100000);
    EXPECT_FALSE(feedback.latch(feedback.latest(), 10.1, 1100000));
}

const std::string robot = R"(
<robot name="observed">
 <link name="base"/>
 <link name="tool"><collision><geometry><sphere radius=".04"/></geometry></collision></link>
 <joint name="arm" type="prismatic"><parent link="base"/><child link="tool"/>
  <origin xyz="1 0 0"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
 <link name="door"><collision><origin xyz=".8 0 0"/><geometry><box size="1.6 .04 .04"/></geometry></collision></link>
 <joint name="hinge" type="revolute"><parent link="base"/><child link="door"/>
  <axis xyz="0 0 1"/><limit lower="0" upper="2" effort="1" velocity="1"/></joint>
 <link name="jaw"/><joint name="closure" type="prismatic"><parent link="tool"/><child link="jaw"/>
  <axis xyz="1 0 0"/><limit lower="0" upper="1" effort="1" velocity="1"/></joint>
 <link name="finger"/><joint name="follower" type="prismatic"><parent link="tool"/><child link="finger"/>
  <axis xyz="1 0 0"/><limit lower="-2" upper="1" effort="1" velocity="1"/>
  <mimic joint="closure" multiplier="-2" offset=".1"/></joint>
</robot>)";

class ObservedGeometry : public testing::Test {
protected:
    const std::vector<std::string> fixed{"hinge", "closure", "follower"};
    PinocchioInterface controlled = makeMimicGeometry(robot, false, fixed);
    ObservedCollisionModel model{controlled, robot, false, fixed, {"hinge", "closure"}};
    PinocchioGeometryInterface geometry{model.pin, std::vector<std::pair<std::string, std::string>>{{"tool", "door"}}};
    std::shared_ptr<CollisionJointFeedback> feedback = std::make_shared<CollisionJointFeedback>(
        std::vector<std::string>{"hinge", "closure"}, .25);
    mobile_manipulator::ManipulatorModelInfo info{
        mobile_manipulator::ManipulatorModelType::DefaultManipulator, 1, 1, 1, "base", "tool", "", {"arm"}};
    ObservedCollisionPreComputation pre{controlled, info, model, feedback};
    ObservedCollisionConstraint constraint{geometry, .01, model.state_map};
    vector_t x = vector_t::Constant(1, .2);
    int tick = 10;
    void update(double hinge, double jaw = .03) {
        ++tick;
        feedback->receive(packet(tick, {"hinge", "closure"}, {hinge, jaw}), tick, tick * 1000000);
        ASSERT_TRUE(feedback->latch(feedback->latest(), tick, tick * 1000000));
        pre.request(Request::SoftConstraint + Request::Approximation, 0., x, vector_t::Zero(1));
    }
};

TEST_F(ObservedGeometry, OnlyMeasuredJointsAndUrdfMimicsExpandTheCollisionModel) {
    ASSERT_EQ(controlled.getModel().nq, 1);
    ASSERT_EQ(model.pin.getModel().nq, 4);
    const auto q = model.configuration(x, (vector_t(2) << .7, .03).finished());
    const auto index = [&](const std::string& name) { return model.pin.getModel().joints[model.pin.getModel().getJointId(name)].idx_q(); };
    EXPECT_DOUBLE_EQ(q[index("arm")], .2);
    EXPECT_DOUBLE_EQ(q[index("hinge")], .7);
    EXPECT_NEAR(q[index("follower")], .04, 1e-12);
    EXPECT_THROW(ObservedCollisionModel(controlled, robot, false, fixed, {"arm"}), std::invalid_argument);
    EXPECT_THROW(ObservedCollisionModel(controlled, robot, false, fixed, {"follower"}), std::invalid_argument);
    EXPECT_THROW(ObservedCollisionModel(controlled, robot, false, fixed, {"missing"}), std::invalid_argument);
}

TEST_F(ObservedGeometry, DoorMotionChangesDistanceAndInvalidatesClearanceAtConstantArmState) {
    auto exact = std::make_unique<StateSoftConstraint>(std::make_unique<ObservedCollisionConstraint>(constraint),
        std::make_unique<ThresholdRelaxedBarrierPenalty>(ThresholdRelaxedBarrierPenalty::Config{.01, .001, .07}));
    ClearanceCost cached(std::move(exact), geometry, .08);
    update(0.);
    EXPECT_NEAR(constraint.getValue(0., x, pre)[0], .13, 1e-6);
    EXPECT_DOUBLE_EQ(cached.getValue(0., x, TargetTrajectories{}, pre), 0.);
    update(.1);
    EXPECT_LT(constraint.getValue(0., x, pre)[0], .04);
    EXPECT_GT(cached.getValue(0., x, TargetTrajectories{}, pre), 0.);
    EXPECT_GT(cached.getQuadraticApproximation(0., x, TargetTrajectories{}, pre).dfdx.norm(), 0.);
    update(.2);
    EXPECT_LT(constraint.getValue(0., x, pre)[0], 0.);
    update(1.5);
    EXPECT_DOUBLE_EQ(cached.getValue(0., x, TargetTrajectories{}, pre), 0.);
}

TEST_F(ObservedGeometry, ControlledGradientMatchesFiniteDifferencesAndClonesUseNewSnapshots) {
    update(.1);
    const auto linear = constraint.getLinearApproximation(0., x, pre);
    std::unique_ptr<ObservedCollisionPreComputation> clone(pre.clone());
    const double eps = 1e-6;
    auto shifted = x; shifted[0] += eps;
    clone->request(Request::SoftConstraint, 0., shifted, vector_t::Zero(1));
    const auto high = constraint.getValue(0., shifted, *clone)[0];
    shifted[0] -= 2 * eps;
    clone->request(Request::SoftConstraint, 0., shifted, vector_t::Zero(1));
    const auto low = constraint.getValue(0., shifted, *clone)[0];
    EXPECT_NEAR(linear.dfdx(0, 0), (high - low) / (2 * eps), 1e-5);
    update(1.5);
    clone->request(Request::SoftConstraint, 0., x, vector_t::Zero(1));
    EXPECT_GT(constraint.getValue(0., x, *clone)[0], .5);
}

TEST_F(ObservedGeometry, ProximityBoundsConservativelyCoverMovingGeometry) {
    CollisionProximity proximity(geometry, .08);
    for (double hinge = 0.; hinge <= 1.5; hinge += .03) {
        update(hinge);
        const double exact = constraint.getValue(0., x, pre)[0] + .01;
        const auto bounds = proximity.lowerBounds(pre.collisionKinematics());
        ASSERT_EQ(bounds.size(), 1u);
        if (exact > 0.) { EXPECT_LE(bounds[0], exact + 1e-6); }
        if (exact <= .08) { EXPECT_LE(bounds[0], .08); }
        if (bounds[0] > .08) { EXPECT_GT(exact, .08); }
    }
}

TEST_F(ObservedGeometry, ThresholdedValuesAndActiveGradientsMatchUpstream) {
    SelfCollision exact(geometry, .01);
    ObservedCollisionConstraint bounded(geometry, .01, model.state_map, .08);
    for (double hinge : {0., .05, .1, .4, 1.}) {
        update(hinge);
        const auto [value, jacobian] = exact.getLinearApproximation(pre.collisionKinematics());
        const auto result = bounded.getLinearApproximation(0., x, pre);
        EXPECT_NEAR(result.f[0], std::min(value[0], .07), 1e-8);
        EXPECT_NEAR(bounded.getValue(0., x, pre)[0], result.f[0], 1e-8);
        if (value[0] < .07) {
            EXPECT_TRUE(result.dfdx.isApprox(jacobian * model.state_map, 1e-6));
        } else {
            EXPECT_DOUBLE_EQ(result.dfdx.norm(), 0.);
        }
    }
}

std::shared_ptr<coal::BVHModel<coal::OBBRSS>> cubeMesh(bool open = false, bool dented = false) {
    auto shape = std::make_shared<coal::BVHModel<coal::OBBRSS>>();
    std::vector<coal::Vec3s> corners, vertices;
    std::vector<coal::Triangle> triangles;
    const int faces[][3] = {{0,2,1},{1,2,3},{4,5,6},{5,7,6},{0,1,4},{1,5,4},
                           {2,6,3},{3,6,7},{0,4,2},{2,4,6},{1,3,5},{3,7,5}};
    for (int i = 0; i < 8; ++i)
        corners.emplace_back(i & 1 ? .04 : -.04, i & 2 ? .04 : -.04, i & 4 ? .04 : -.04);
    if (dented) corners[7] = coal::Vec3s::Zero();
    for (int i = 0; i < (open ? 11 : 12); ++i) {
        const auto start = vertices.size();
        for (int j : faces[i]) vertices.push_back(corners[j]); // STL-style duplicated vertices
        triangles.emplace_back(start, start + 1, start + 2);
    }
    shape->beginModel(); shape->addSubModel(vertices, triangles); shape->endModel();
    return shape;
}

TEST_F(ObservedGeometry, ConvexAccelerationPreservesSeparationAndGradient) {
    auto& g = geometry.getGeometryModel();
    auto& tool = g.geometryObjects[g.getGeometryId("tool_0")];
    tool.geometry = cubeMesh();
    std::vector<double> before;
    for (double hinge : {0., .02, .04, .06}) {
        update(hinge); before.push_back(geometry.computeDistances(pre.collisionKinematics())[0].min_distance);
    }
    ASSERT_EQ(accelerateConvexCollisionMeshes(g), 1u);
    size_t i = 0;
    for (double hinge : {0., .02, .04, .06}) {
        update(hinge);
        EXPECT_NEAR(geometry.computeDistances(pre.collisionKinematics())[0].min_distance, before[i++], 1e-6);
    }
    ObservedCollisionConstraint accelerated(geometry, .01, model.state_map);
    const auto linear = accelerated.getLinearApproximation(0., x, pre);
    x[0] += 1e-6; update(.06); const double high = accelerated.getValue(0., x, pre)[0];
    x[0] -= 2e-6; update(.06); const double low = accelerated.getValue(0., x, pre)[0];
    EXPECT_NEAR(linear.dfdx(0, 0), (high - low) / 2e-6, 1e-5);
    x[0] += 1e-6; update(.2);
    EXPECT_LT(accelerated.getValue(0., x, pre)[0], 0.);
}

TEST_F(ObservedGeometry, ConvexAccelerationRejectsOpenAndConcaveMeshes) {
    auto& g = geometry.getGeometryModel();
    auto& tool = g.geometryObjects[g.getGeometryId("tool_0")];
    for (auto mesh : {cubeMesh(true), cubeMesh(false, true)}) {
        tool.geometry = mesh;
        EXPECT_EQ(accelerateConvexCollisionMeshes(g), 0u);
        EXPECT_EQ(tool.geometry.get(), mesh.get());
    }
}

TEST_F(ObservedGeometry, MeshBoundsFallBackToActualGeometryForHolesAndContacts) {
    auto shape = std::make_shared<coal::BVHModel<coal::OBBRSS>>();
    std::vector<coal::Vec3s> vertices;
    std::vector<coal::Triangle> triangles;
    const int faces[][3] = {{0,2,1},{1,2,3},{4,5,6},{5,7,6},{0,1,4},{1,5,4},
                           {2,6,3},{3,6,7},{0,4,2},{2,4,6},{1,3,5},{3,7,5}};
    for (double z : {-.2, .2}) {
        const size_t base = vertices.size();
        for (int i = 0; i < 8; ++i)
            vertices.emplace_back(i & 1 ? .04 : -.04, i & 2 ? .04 : -.04, z + (i & 4 ? .04 : -.04));
        for (const auto& face : faces) triangles.emplace_back(base+face[0], base+face[1], base+face[2]);
    }
    shape->beginModel(); shape->addSubModel(vertices, triangles); shape->endModel();
    shape->aabb_local = coal::AABB(); // mesh loaders may leave local bounds lazy
    auto& tool = geometry.getGeometryModel().geometryObjects[geometry.getGeometryModel().getGeometryId("tool_0")];
    tool.geometry = shape;
    EXPECT_EQ(accelerateConvexCollisionMeshes(geometry.getGeometryModel()), 0u);
    update(.2);
    CollisionProximity hollow(geometry, .08);
    // The broad box spans the door, but the two actual mesh parts clear it.
    const auto exact = geometry.computeDistances(pre.collisionKinematics())[0].min_distance;
    ASSERT_GT(exact, .08);
    const auto lower = hollow.lowerBounds(pre.collisionKinematics())[0];
    EXPECT_GT(lower, .08);
    EXPECT_LE(lower, exact + 1e-6);
    ObservedCollisionConstraint bounded(geometry, .01, model.state_map, .08);
    EXPECT_NEAR(bounded.getValue(0., x, pre)[0], .07, 1e-8);
    // Moving a real part into the door must not be cleared by the bound.
    tool.placement.translation().z() = -.2;
    CollisionProximity contact(geometry, .08);
    EXPECT_LE(geometry.computeDistances(pre.collisionKinematics())[0].min_distance, 0.);
    EXPECT_LE(contact.lowerBounds(pre.collisionKinematics())[0], .08);
    EXPECT_TRUE(contact.violation(pre.collisionKinematics(), .01));
}

TEST_F(ObservedGeometry, MonitorChecksCurrentPairAndKeepsHardDistanceAndContacts) {
    CollisionProximity monitor(geometry, .010001);
    const auto check = [&](double y) {
        x[0] = y;
        update(0.);
        return monitor.violation(pre.collisionKinematics(), .01);
    };
    EXPECT_FALSE(check(.20));
    EXPECT_FALSE(check(.072));  // 12 mm
    auto hit = check(.068);
    ASSERT_TRUE(hit);
    EXPECT_NEAR(hit->distance, .008, 1e-6);
    EXPECT_FALSE(hit->contact);
    EXPECT_FALSE(hit->first.empty());
    EXPECT_FALSE(hit->second.empty());
    hit = check(.05);
    ASSERT_TRUE(hit);
    EXPECT_TRUE(hit->contact);
    EXPECT_FALSE(check(.072));  // discard old contact result
    EXPECT_THROW(monitor.violation(pre.collisionKinematics(), NAN), std::invalid_argument);
    EXPECT_THROW(monitor.violation(pre.collisionKinematics(), .02), std::invalid_argument);
}

TEST_F(ObservedGeometry, MonitorMatchesExactDistanceDuringHingeSweep) {
    CollisionProximity monitor(geometry, .010001);
    for (int i = 0; i <= 300; ++i) {
        update(.001 * i);
        const auto& pin = pre.collisionKinematics();
        const double d = geometry.computeDistances(pin)[0].min_distance;
        EXPECT_EQ(monitor.violation(pin, .01).has_value(), d <= .01) << "hinge step " << i;
    }
}
}  // namespace

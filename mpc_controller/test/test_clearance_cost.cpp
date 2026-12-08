// SPDX-License-Identifier: Apache-2.0
#include "../src/control/ClearanceCost.h"
#include <gtest/gtest.h>
#include <ocs2_pinocchio_interface/urdf.h>

namespace {
using namespace ocs2;
using namespace ocs2::mobile_manipulator;

// The wrapped cost marks every exact evaluation, including its derivatives.
class ExactMarker final : public StateCost {
public:
    ExactMarker* clone() const override { return new ExactMarker(*this); }
    double getValue(double, const vector_t&, const TargetTrajectories&, const PreComputation&) const override {
        return 1.;
    }
    ScalarFunctionQuadraticApproximation getQuadraticApproximation(
        double, const vector_t& x, const TargetTrajectories&, const PreComputation&) const override {
        auto result = ScalarFunctionQuadraticApproximation::Zero(x.size());
        result.f = 1.;
        result.dfdx.setOnes();
        return result;
    }
};

TEST(ClearanceCost, RotationInvalidatesSeparationAndDelegatesNearField) {
    // The long bar rotates about its centre. Its origin never translates.
    auto pin = getPinocchioInterfaceFromUrdfString(R"(
      <robot name="clearance"><link name="base"><collision><origin xyz="0 .52 0"/>
      <geometry><sphere radius=".04"/></geometry></collision></link>
      <link name="bar"><collision><geometry><box size="1 .04 .04"/></geometry></collision></link>
      <joint name="axis" type="revolute"><parent link="base"/><child link="bar"/>
      <axis xyz="0 0 1"/><limit lower="-2" upper="2" effort="1" velocity="1"/></joint></robot>)");
    PinocchioGeometryInterface geometry(pin, std::vector<std::pair<std::string,std::string>>{{"base","bar"}});
    ASSERT_EQ(geometry.getNumCollisionPairs(), 1u);
    ManipulatorModelInfo info{ManipulatorModelType::DefaultManipulator, 1, 1, 1, "base", "bar", "", {"axis"}};
    MobileManipulatorPreComputation pre(pin, info);
    zephyr::mpc::ClearanceCost cache(std::make_unique<ExactMarker>(), geometry, .05);
    const TargetTrajectories ref;
    for (const auto angle : {0., .01, 1.5, 1.5708, .01}) {
        const vector_t x = vector_t::Constant(1, angle);
        pre.request(Request::SoftConstraint + Request::Approximation, 0., x, vector_t::Zero(1));
        const double expected = angle > 1. ? 1. : 0.;
        EXPECT_DOUBLE_EQ(cache.getValue(0., x, ref, pre), expected);
        auto approx = cache.getQuadraticApproximation(0., x, ref, pre);
        EXPECT_DOUBLE_EQ(approx.f, expected);
        EXPECT_DOUBLE_EQ(approx.dfdx[0], expected);
    }
}
}  // namespace

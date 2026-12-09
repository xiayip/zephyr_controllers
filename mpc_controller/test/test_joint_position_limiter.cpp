#include <gtest/gtest.h>
#include <mpc_controller/control/JointPositionLimiter.h>
#include <deque>
using zephyr::mpc::JointPositionLimiter;
TEST(JointPositionLimiter, RecordedSleepEncoderReboundDoesNotWidenCommands) {
  JointPositionLimiter limits;
  limits.configure({3.},{20.},{0.},{3.63},.15,.01,.01);
  limits.reset({.000861}); // Last command at the recorded entry failure.
  ASSERT_TRUE(limits.stepPosition({-.003068},{-.001202},.005071));
  EXPECT_GE(limits.position[0],0.);
  EXPECT_LE(limits.position[0],.000861);
  const auto before = limits.position;
  EXPECT_FALSE(limits.stepPosition({-.0101},{0.},.005));
  EXPECT_EQ(limits.position,before);
  EXPECT_FALSE(limits.stepPosition({NAN},{0.},.005));
}
TEST(JointPositionLimiter, NearBoundaryStartConvergesInwardWithoutACommandJump) {
  JointPositionLimiter limits;
  limits.configure({1.,1.},{2.,2.},{0.,-2.},{2.,2.},.15,.01,.003);
  limits.reset({-.00115,2.00115});  // Recorded Sleep J2 deviation, plus the upper-bound mirror.
  for (int i=0;i<1000;++i) {
    const auto q=limits.position, v=limits.speed;
    // A policy initialized from real feedback may still lie outside the bound.
    ASSERT_TRUE(limits.stepPosition(q,{-.00115,2.00115},.005));
    EXPECT_GE(limits.position[0],q[0]); EXPECT_LE(limits.position[0],0.);
    EXPECT_LE(limits.position[1],q[1]); EXPECT_GE(limits.position[1],2.);
    for (size_t j=0;j<2;++j) {
      EXPECT_LE(std::abs(limits.speed[j]-v[j]),.01+1e-12);
      EXPECT_NEAR(limits.position[j]-q[j],limits.speed[j]*.005,1e-12);
    }
  }
  EXPECT_NEAR(limits.position[0],0.,1e-12); EXPECT_NEAR(limits.position[1],2.,1e-12);
}
TEST(JointPositionLimiter, BoundaryToleranceNeverWidensCommandRangeOrBypassesFaults) {
  JointPositionLimiter limits;
  limits.configure({1.},{2.},{0.},{2.},.15,.01,.003); limits.reset({0.});
  EXPECT_TRUE(limits.stepPosition({-.00115},{-.0029},.005));
  EXPECT_DOUBLE_EQ(limits.position[0],0.); EXPECT_DOUBLE_EQ(limits.speed[0],0.);
  for (const auto measured : {-.0031,2.0031,static_cast<double>(NAN),.3})
    EXPECT_FALSE(limits.stepPosition({measured},{0.},.005));
  for (const auto target : {-.0031,2.0031,static_cast<double>(NAN)})
    EXPECT_FALSE(limits.stepPosition({0.},{target},.005));
  EXPECT_FALSE(limits.stepPosition({0.},{0.},.1));
  EXPECT_DOUBLE_EQ(limits.position[0],0.);
  EXPECT_THROW(limits.configure({1.},{2.},{0.},{2.},.15,.01,-.001),std::invalid_argument);
  EXPECT_THROW(limits.configure({1.},{2.},{0.},{2.},.15,.01,NAN),std::invalid_argument);
}
TEST(JointPositionLimiter, TrackingFeedbackAndPeriodCannotBeBypassed) {
  JointPositionLimiter limits; limits.configure({1.0},{2.0},{-2.0},{2.0},0.15); limits.reset({0.0});
  EXPECT_FALSE(limits.stepPosition({0.3},{0.1},0.005));
  EXPECT_FALSE(limits.stepPosition({0.0},{0.1},0.1));
  EXPECT_FALSE(limits.stepPosition({NAN},{0.1},0.005));
  EXPECT_FALSE(limits.stepPosition({0.0},{NAN},0.005));
  EXPECT_FALSE(limits.stepPosition({0.0},{2.01},0.005));
  EXPECT_FALSE(limits.stepPosition({-2.01},{0.0},0.005));
}
TEST(JointPositionLimiter, ReferenceReversalsRespectBoundsAndConsistentVelocity) {
  JointPositionLimiter limits; limits.configure({1.0},{2.0},{-2.0},{2.0},0.15); limits.reset({0.0});
  for (int i=0;i<2400;++i) {
    const auto q=limits.position, v=limits.speed;
    const double dt=i%3==0 ? .008 : .004;
    ASSERT_TRUE(limits.stepPosition(q,{i<1200 ? 2.0 : -2.0},dt));
    EXPECT_LE(std::abs(limits.speed[0]),1.0+1e-12);
    EXPECT_LE(std::abs(limits.speed[0]-v[0]),2*dt+1e-12);
    EXPECT_NEAR(limits.position[0]-q[0],limits.speed[0]*dt,1e-12);
    EXPECT_GE(limits.position[0],-2.0); EXPECT_LE(limits.position[0],2.0);
  }
  EXPECT_NEAR(limits.position[0],-2.0,1e-9);
  EXPECT_NEAR(limits.speed[0],0.0,1e-9);
}
TEST(JointPositionLimiter, FrozenFeedbackBlocksMotionAndRejectsAtomically) {
  JointPositionLimiter limits; limits.configure({1.,1.},{2.,2.},{-2.,-2.},{2.,2.},.15); limits.reset({0.,0.});
  bool blocked=false;
  for (int i=0;i<200;++i) {
    const auto previous=limits.position, speed=limits.speed;
    if (!limits.stepPosition({0.,0.},{0.,1.},.005)) {
      EXPECT_EQ(limits.position,previous); EXPECT_EQ(limits.speed,speed);
      blocked=true; break;
    }
    EXPECT_LE(limits.position[1],.15);
  }
  EXPECT_TRUE(blocked);
  limits.reset({0.,0.});
  EXPECT_FALSE(limits.stepPosition({0.,0.},{1.,NAN},.005));
  EXPECT_EQ(limits.position,(std::vector<double>{0.,0.}));
  EXPECT_EQ(limits.speed,(std::vector<double>{0.,0.}));
}
TEST(JointPositionLimiter, FixedPolicyPositionSettlesWithoutAccumulatingVelocity) {
  JointPositionLimiter limits; limits.configure({3.},{20.},{-2.},{2.},.15); limits.reset({0.});
  for (int i=0;i<2000;++i) {
    const auto measured=limits.position;
    ASSERT_TRUE(limits.stepPosition(measured,{.02},.005));
  }
  EXPECT_NEAR(limits.position[0],.02,1e-12);
  EXPECT_NEAR(limits.speed[0],0.,1e-10);
}

// A local kinematic MPC mode has qdot=-gain*(q-target), with an exponential
// nominal rollout. Replans sample MEASURED q and arrive after a solve delay.
// Exercise the actual adapter against a second-order position servo, velocity
// feedforward and transport delay. This regression is not a six-axis dynamics
// identification or hardware approval; an instantaneous mock misses this case.
TEST(JointPositionLimiter, ReplanningRemainsStableWithServoDynamicsAndDelay) {
  constexpr double dt=.005, target=.03;
  for (double gain : {10.,30.,60.}) for (int delay : {0,4,8,12}) {
    SCOPED_TRACE("gain="+std::to_string(gain)+" delay_ms="+std::to_string(delay*5));
    JointPositionLimiter limits; limits.configure({3.},{20.},{-2.},{2.},.15); limits.reset({0.});
    double q=0,v=0,policy_q=0,policy_time=0,pending_q=0,pending_time=0;
    int pending_ready=-1, next_solve=0, solve_count=0;
    std::deque<std::pair<double,double>> commands(delay,{0.,0.});
    double tail_peak=0;
    for (int i=0;i<2400;++i) {
      const double now=i*dt;
      if (i==pending_ready) { policy_q=pending_q; policy_time=pending_time; }
      if (i==next_solve) {
        pending_q=q; pending_time=now; pending_ready=i+4;
        next_solve+= solve_count++%2 ? 8 : 5; // 20 ms solve, 25/40 ms policy intervals.
      }
      const double nominal=target+(policy_q-target)*std::exp(-gain*(now-policy_time+dt));
      const double prev_q=limits.position[0],prev_v=limits.speed[0];
      ASSERT_TRUE(limits.stepPosition({q},{nominal},dt));
      ASSERT_LE(std::abs(limits.speed[0]-prev_v),20*dt+1e-12);
      ASSERT_NEAR(limits.position[0]-prev_q,dt*limits.speed[0],1e-12);
      commands.emplace_back(limits.position[0],limits.speed[0]);
      const auto [cmd,cmd_v]=commands.front();commands.pop_front();
      // ~2.4 Hz natural frequency, damping .8, including MIT velocity feedback.
      for (int sub=0;sub<5;++sub) {
        v+=(225*(cmd-q)+24*(cmd_v-v))*(dt/5);
        q+=v*(dt/5);
      }
      if (i==800) q+=.005;
      ASSERT_LT(std::abs(q),.09);
      if (i>2000) tail_peak=std::max(tail_peak,std::abs(q-target));
    }
    EXPECT_LT(tail_peak,.0002);
  }
}

TEST(JointPositionLimiter, CleanupAfterInterfaceReleaseStopsWithoutInventingHeldPosition) {
  JointPositionLimiter limits;
  limits.configure({1.},{2.},{-2.},{2.},.15);
  limits.reset({.1});
  ASSERT_TRUE(limits.stepPosition({.1},{.2},.005));
  ASSERT_GT(limits.speed[0],0.);
  auto command=limits.position;
  EXPECT_FALSE(limits.hold({}));
  EXPECT_EQ(limits.position,command);
  EXPECT_DOUBLE_EQ(limits.speed[0],0.);
  EXPECT_FALSE(limits.hold({}));  // repeated cleanup/shutdown remains safe
  EXPECT_THROW(limits.reset({}),std::invalid_argument);  // activation stays strict
  EXPECT_TRUE(limits.hold({.12}));
  EXPECT_DOUBLE_EQ(limits.position[0],.12);
  EXPECT_DOUBLE_EQ(limits.speed[0],0.);
}

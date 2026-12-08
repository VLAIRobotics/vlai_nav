#include <gtest/gtest.h>
#include "bringup/chassis_driver.hpp"
namespace {
int raw(const can_frame & f, int i) {
  return static_cast<int16_t>(static_cast<uint16_t>(f.data[i]) |
    (static_cast<uint16_t>(f.data[i + 1]) << 8));
}
bringup::ChassisConfig k1() {
  bringup::ChassisConfig c; c.drive_model="k1_omni"; c.max_command_lateral_speed=.10;
  return c;
}
}
TEST(K1Command, SignedAxesMatchSdk) {
  auto f=bringup::build_k1_frame(0x50,.10,0,0); EXPECT_EQ(raw(f,0),94); EXPECT_EQ(raw(f,2),0);
  f=bringup::build_k1_frame(0x50,0,.10,0); EXPECT_EQ(raw(f,2),-94); EXPECT_EQ(raw(f,0),0);
  f=bringup::build_k1_frame(0x50,0,-.10,0); EXPECT_EQ(raw(f,2),94);
  f=bringup::build_k1_frame(0x50,0,0,.10); EXPECT_EQ(raw(f,4),-36);
  EXPECT_EQ(f.can_dlc,8); EXPECT_EQ(f.data[6],0); EXPECT_EQ(f.data[7],0);
}
TEST(K1Command, CombinedWheelEnvelopePreservesDirection) {
  auto f=bringup::build_k1_frame(0x50,.8,.8,2.0);
  EXPECT_LE(std::abs(raw(f,0))+std::abs(raw(f,2))+std::abs(raw(f,4)),800);
  EXPECT_GT(raw(f,0),0); EXPECT_LT(raw(f,2),0); EXPECT_LT(raw(f,4),0);
  EXPECT_NEAR(std::abs(raw(f,0)),std::abs(raw(f,2)),1);
}
TEST(K1Command, LateralCommandAndWatchdog) {
  auto c=k1(); bringup::validate_config(c); bringup::CommandState state(c);
  const auto now=std::chrono::steady_clock::now();geometry_msgs::msg::Twist cmd;cmd.linear.y=.1;
  ASSERT_TRUE(state.update(cmd,now)); EXPECT_LT(raw(state.frame(now),2),0);
  EXPECT_DOUBLE_EQ(state.command(now).linear.y,.1);
  auto stopped=state.frame(now+std::chrono::seconds(1));
  for (int i=0;i<8;++i) EXPECT_EQ(stopped.data[i],0);
}
TEST(K1Command, HealthHoldCoversPureStrafe) {
  auto c=k1();bringup::CommandState state(c);const auto now=std::chrono::steady_clock::now();
  state.set_health_loss_hold(true);geometry_msgs::msg::Twist cmd;cmd.linear.y=.1;
  EXPECT_TRUE(state.update(cmd,now)); EXPECT_EQ(raw(state.frame(now),2),0);
}
TEST(K1Command, ExcessiveLateralCommandLatchesStop) {
  auto c=k1();bringup::CommandState state(c);geometry_msgs::msg::Twist cmd;cmd.linear.y=1.;
  EXPECT_FALSE(state.update(cmd,std::chrono::steady_clock::now()));EXPECT_TRUE(state.safety_fault_latched());
}
TEST(K1Command, DifferentialProtocolIsRetained) {
  bringup::ChassisConfig c;bringup::CommandState state(c);geometry_msgs::msg::Twist cmd;
  cmd.linear.x=.3;cmd.linear.y=.1;cmd.angular.z=.3;const auto now=std::chrono::steady_clock::now();
  ASSERT_TRUE(state.update(cmd,now));auto f=state.frame(now);
  EXPECT_EQ(raw(f,0),0);EXPECT_EQ(raw(f,2),std::llround(.3/.83*800));
  EXPECT_EQ(raw(f,4),std::llround(-.3/2.66*800));
}
TEST(K1Command, ProtectiveScalingPreservesAxesAndOriginalWatchdog) {
  auto c=k1(); c.max_command_lateral_speed=.3;
  bringup::CommandState state(c); geometry_msgs::msg::Twist cmd;
  cmd.linear.x=.2; cmd.linear.y=.1; cmd.angular.z=.2;
  const auto now=std::chrono::steady_clock::now(); ASSERT_TRUE(state.update(cmd,now));
  auto f=state.frame(now,.5);
  EXPECT_EQ(raw(f,0),94); EXPECT_EQ(raw(f,2),-47); EXPECT_EQ(raw(f,4),-36);
  EXPECT_DOUBLE_EQ(state.command(now).linear.x,.2);
  EXPECT_EQ(raw(state.frame(now+std::chrono::seconds(1),.5),0),0);
  EXPECT_EQ(raw(state.frame(now,0.),0),0);
  EXPECT_EQ(raw(state.frame(now,std::numeric_limits<double>::quiet_NaN()),0),0);
}

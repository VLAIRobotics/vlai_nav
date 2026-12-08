#include <gtest/gtest.h>
#include <behaviortree_cpp_v3/action_node.h>
#include "../src/plan_failure_retry_bt_node.cpp"
namespace {
class Probe : public BT::ActionNodeBase {
public:
  Probe() : BT::ActionNodeBase("probe", {}) {}
  BT::NodeStatus tick() override {++calls; return next;}
  void halt() override {setStatus(BT::NodeStatus::IDLE);}
  int calls{0};
  BT::NodeStatus next{BT::NodeStatus::FAILURE};
};
class PlanRetryTest : public ::testing::Test {
protected:
 void SetUp() override {
  rclcpp::init(0,nullptr);node=rclcpp::Node::make_shared("plan_retry_regression");
  board=BT::Blackboard::create();board->set("node",node);
  geometry_msgs::msg::PoseStamped goal;goal.header.frame_id="map";goal.pose.orientation.w=1;
  board->set("goal",goal);board->set("path",nav_msgs::msg::Path{});
  board->set("planning_failure_kind",std::string("global_plan"));
  BT::NodeConfiguration cfg;cfg.blackboard=board;
  cfg.input_ports={{"goal","{goal}"},{"path","{path}"},{"max_attempts","3"},{"retry_delay","0"},{"timeout","5"}};
  cfg.output_ports={{"path","{path}"}};
  retry=std::make_unique<bringup::PlanFailureRetry>("retry",cfg);retry->setChild(&child);
 }
 void TearDown() override {retry->halt();retry.reset();board.reset();node.reset();rclcpp::shutdown();}
 rclcpp::Node::SharedPtr node;BT::Blackboard::Ptr board;Probe child;
 std::unique_ptr<bringup::PlanFailureRetry> retry;
};
TEST_F(PlanRetryTest, GlobalFailureStopsAfterThreeAttempts) {
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::RUNNING);
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::RUNNING);
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::FAILURE);EXPECT_EQ(child.calls,3);
}
TEST_F(PlanRetryTest, TransientDataCanRecover) {
 board->set("planning_failure_kind",std::string("data_unavailable"));
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::RUNNING);
 child.next=BT::NodeStatus::SUCCESS;EXPECT_EQ(retry->executeTick(),BT::NodeStatus::SUCCESS);
}
TEST_F(PlanRetryTest, InvalidGoalAndLocalBudgetAreNotRetried) {
 board->set("planning_failure_kind",std::string("invalid_goal"));
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::FAILURE);EXPECT_EQ(child.calls,1);
}
TEST_F(PlanRetryTest, LocalFailureIsNotReclassifiedAsGlobalFailure) {
 board->set("planning_failure_kind",std::string("follow_path"));
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::FAILURE);EXPECT_EQ(child.calls,1);
}
TEST_F(PlanRetryTest, ReplacingGoalGetsItsOwnRetryBudget) {
 retry->executeTick();retry->executeTick();
 auto goal=board->get<geometry_msgs::msg::PoseStamped>("goal");goal.pose.position.x=2;
 board->set("goal",goal);EXPECT_EQ(retry->executeTick(),BT::NodeStatus::RUNNING);
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::RUNNING);
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::FAILURE);
}
TEST_F(PlanRetryTest, FreshPlanRestoresBudgetForNextEpisode) {
 retry->executeTick();child.next=BT::NodeStatus::RUNNING;
 nav_msgs::msg::Path path;path.poses.resize(2);board->set("path",path);
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::RUNNING);
 child.next=BT::NodeStatus::FAILURE;
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::RUNNING);
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::RUNNING);
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::FAILURE);
}
TEST_F(PlanRetryTest, SamePositionWithNewStampGetsNewBudget) {
 retry->executeTick();retry->executeTick();
 auto goal=board->get<geometry_msgs::msg::PoseStamped>("goal");goal.header.stamp.sec=2;
 board->set("goal",goal);
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::RUNNING);
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::RUNNING);
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::FAILURE);
}
TEST_F(PlanRetryTest, HaltDoesNotContinueOldRetryEpisode) {
 retry->executeTick();retry->executeTick();retry->halt();
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::RUNNING);
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::RUNNING);
 EXPECT_EQ(retry->executeTick(),BT::NodeStatus::FAILURE);
}
}

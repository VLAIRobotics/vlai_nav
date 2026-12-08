#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <gtest/gtest.h>
#include <behaviortree_cpp_v3/action_node.h>
#include <behaviortree_cpp_v3/condition_node.h>

#include "../src/follow_path_retry_bt_node.cpp"

namespace
{
class FollowProbe : public BT::StatefulActionNode
{
public:
  FollowProbe() : BT::StatefulActionNode("follow_probe", {}) {}
  BT::NodeStatus onStart() override {++starts; return BT::NodeStatus::RUNNING;}
  BT::NodeStatus onRunning() override {return BT::NodeStatus::RUNNING;}
  void onHalted() override {}
  int starts{0};
};

class GoalCheck : public BT::ConditionNode
{
public:
  GoalCheck() : BT::ConditionNode("goal_check", {}) {}
  BT::NodeStatus tick() override {return BT::NodeStatus::SUCCESS;}
};

class FollowPathRetryTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    rclcpp::NodeOptions options;
    std::vector<std::string> args{"--ros-args"};
    for (const std::string topic : {
        "/navigation/follow_path_attempt_ack", "/navigation/follow_path_progress",
        "/navigation/teb_failure_diagnostic", "/navigation/follow_path_attempt",
        "/navigation/local_wait_status", "/navigate_to_pose_internal/_action/status"})
    {
      args.insert(args.end(), {"-r", topic + ":=/retry_regression" + topic});
    }
    node_ = std::make_shared<rclcpp::Node>("retry_regression", options.arguments(args));
    board_ = BT::Blackboard::create();
    board_->set("node", node_);
    setGoal(1.0);
    board_->set("path", nav_msgs::msg::Path{});
    BT::NodeConfiguration config;
    config.blackboard = board_;
    config.input_ports = {{"goal", "{goal}"}, {"path", "{path}"}};
    config.output_ports = {{"path", "{path}"}};
    retry_ = std::make_unique<bringup::FollowPathRetry>("retry", config);
    retry_->addChild(&follow_);
    retry_->addChild(&goal_check_);
    ack_ = node_->create_publisher<std_msgs::msg::UInt64>(
      "/navigation/follow_path_attempt_ack", 10);
    attempts_ = node_->create_subscription<std_msgs::msg::UInt64>(
      "/navigation/follow_path_attempt", 10,
      [this](std_msgs::msg::UInt64::ConstSharedPtr msg) {ack_->publish(*msg);});
    statuses_ = node_->create_publisher<action_msgs::msg::GoalStatusArray>(
      "/navigate_to_pose_internal/_action/status", 10);
    local_status_ = node_->create_subscription<std_msgs::msg::String>(
      "/navigation/local_wait_status", 10,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {last_status_ = msg->data;});
  }

  void TearDown() override
  {
    retry_->halt();
    retry_.reset();
    attempts_.reset();
    local_status_.reset();
    statuses_.reset();
    ack_.reset();
    board_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  void setGoal(double x)
  {
    target_.header.frame_id = "map";
    target_.pose.position.x = x;
    target_.pose.orientation.w = 1.0;
    board_->set("goal", target_);
  }

  void supplyPlan(double endpoint)
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    path.header.stamp = node_->now();
    auto end = target_;
    end.pose.position.x = endpoint;
    path.poses = {geometry_msgs::msg::PoseStamped{}, end};
    board_->set("path", path);
  }

  template<class Predicate>
  bool pump(Predicate done)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
      if (done()) {return true;}
      if (board_->get<nav_msgs::msg::Path>("path").poses.empty()) {
        supplyPlan(target_.pose.position.x);
      }
      retry_->executeTick();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  }

  bool identify(std::uint8_t id)
  {
    action_msgs::msg::GoalStatus status;
    status.goal_info.goal_id.uuid.back() = id;
    status.goal_info.stamp = node_->now();
    status.status = action_msgs::msg::GoalStatus::STATUS_EXECUTING;
    action_msgs::msg::GoalStatusArray msg;
    msg.status_list.push_back(status);
    const std::string expected = "goal_id=" + std::string(31, '0') + std::to_string(id);
    return pump([&]() {
        statuses_->publish(msg);
        return last_status_.find(expected) != std::string::npos;
      });
  }

  rclcpp::Node::SharedPtr node_;
  BT::Blackboard::Ptr board_;
  geometry_msgs::msg::PoseStamped target_;
  FollowProbe follow_;
  GoalCheck goal_check_;
  std::unique_ptr<bringup::FollowPathRetry> retry_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr ack_;
  rclcpp::Publisher<action_msgs::msg::GoalStatusArray>::SharedPtr statuses_;
  rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr attempts_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr local_status_;
  std::string last_status_;
};

TEST_F(FollowPathRetryTest, MatchingBlackboardPlanDoesNotRequireStatusBroadcast)
{
  EXPECT_TRUE(pump([this]() {return follow_.starts > 0;}));
}

TEST_F(FollowPathRetryTest, IdentityBeforePoseDoesNotWaitForAnotherUuid)
{
  ASSERT_TRUE(identify(1));
  ASSERT_TRUE(pump([this]() {return follow_.starts > 0;}));
  ASSERT_TRUE(identify(2));
  const auto starts = follow_.starts;
  setGoal(2.0);
  retry_->executeTick();
  EXPECT_TRUE(pump([this, starts]() {return follow_.starts > starts;}));
}

TEST_F(FollowPathRetryTest, PoseBeforeIdentityAlsoUsesNewPlan)
{
  ASSERT_TRUE(identify(1));
  ASSERT_TRUE(pump([this]() {return follow_.starts > 0;}));
  const auto starts = follow_.starts;
  setGoal(2.0);
  retry_->executeTick();
  ASSERT_TRUE(identify(2));
  EXPECT_TRUE(pump([this, starts]() {return follow_.starts > starts;}));
}

TEST_F(FollowPathRetryTest, APlanForThePreviousTargetCannotStartFollowPath)
{
  retry_->executeTick();
  supplyPlan(9.0);
  for (int i = 0; i < 20; ++i) {
    rclcpp::spin_some(node_);
    retry_->executeTick();
  }
  EXPECT_EQ(follow_.starts, 0);
  supplyPlan(1.0);
  EXPECT_TRUE(pump([this]() {return follow_.starts > 0;}));
}
}  // namespace

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/decorator_node.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace bringup
{
class PlanFailureRetry : public BT::DecoratorNode
{
public:
  PlanFailureRetry(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    stop_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_nav", 1);
    status_ = node_->create_publisher<std_msgs::msg::String>(
      "/navigation/planning_retry_status", rclcpp::QoS(1).reliable().transient_local());
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::BidirectionalPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<int>("max_attempts", 3, "Maximum planning attempts"),
      BT::InputPort<double>("retry_delay", 1.0, "Seconds between attempts"),
      BT::InputPort<double>("timeout", 5.0, "Maximum recovery episode seconds")};
  }

  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseStamped goal;
    const int attempts = getInput<int>("max_attempts").value();
    const double delay = getInput<double>("retry_delay").value();
    const double timeout = getInput<double>("timeout").value();
    if (!getInput("goal", goal) || attempts < 1 || !std::isfinite(delay) || delay < 0.0 ||
      !std::isfinite(timeout) || timeout <= 0.0)
    {
      throw BT::RuntimeError("PlanFailureRetry received invalid goal or retry limits");
    }
    if (have_goal_ && !sameGoal(goal, goal_)) {
      haltChild();
      reset();
    }
    if (!have_goal_ || !sameGoal(goal, goal_)) {
      goal_ = goal;
      publish("planning", "new_goal");
    }
    goal_ = goal;
    have_goal_ = true;
    const auto now = Clock::now();
    if (waiting_) {
      stop_->publish(geometry_msgs::msg::Twist{});
      if (now - started_ >= std::chrono::duration<double>(timeout)) {
        publish("failed", "retry_timeout");
        reset();
        return BT::NodeStatus::FAILURE;
      }
      if (now - failed_at_ < std::chrono::duration<double>(delay)) {
        return BT::NodeStatus::RUNNING;
      }
      waiting_ = false;
      publish("retrying", reason_);
    }
    const auto result = child_node_->executeTick();
    if (result == BT::NodeStatus::RUNNING) {
      nav_msgs::msg::Path path;
      if (failures_ > 0 && getInput("path", path) && !path.poses.empty()) {
        publish("recovered", "fresh_plan");
        reset();
      }
      return result;
    }
    if (result == BT::NodeStatus::SUCCESS) {
      reset();
      return result;
    }
    reason_ = "global_plan";
    config().blackboard->get("planning_failure_kind", reason_);
    haltChild();
    stop_->publish(geometry_msgs::msg::Twist{});
    if (reason_ != "global_plan" && reason_ != "data_unavailable") {
      publish("failed", reason_);
      reset();
      return BT::NodeStatus::FAILURE;
    }
    if (failures_++ == 0) {started_ = now;}
    if (failures_ >= attempts || now - started_ >= std::chrono::duration<double>(timeout)) {
      publish("failed", "retry_budget_exhausted:" + reason_);
      reset();
      return BT::NodeStatus::FAILURE;
    }
    nav_msgs::msg::Path empty;
    empty.header.frame_id = goal.header.frame_id;
    setOutput("path", empty);
    waiting_ = true;
    failed_at_ = now;
    publish("waiting", reason_);
    return BT::NodeStatus::RUNNING;
  }

  void halt() override
  {
    stop_->publish(geometry_msgs::msg::Twist{});
    publish("stopped", "goal_canceled_or_replaced");
    reset();
    have_goal_ = false;
    BT::DecoratorNode::halt();
  }

private:
  using Clock = std::chrono::steady_clock;
  static bool sameGoal(
    const geometry_msgs::msg::PoseStamped & a, const geometry_msgs::msg::PoseStamped & b)
  {
    return a.header.frame_id == b.header.frame_id && a.header.stamp == b.header.stamp &&
           std::abs(a.pose.position.x - b.pose.position.x) < 1e-4 &&
           std::abs(a.pose.position.y - b.pose.position.y) < 1e-4 &&
           std::abs(a.pose.position.z - b.pose.position.z) < 1e-4 &&
           std::abs(a.pose.orientation.x - b.pose.orientation.x) < 1e-4 &&
           std::abs(a.pose.orientation.y - b.pose.orientation.y) < 1e-4 &&
           std::abs(a.pose.orientation.z - b.pose.orientation.z) < 1e-4 &&
           std::abs(a.pose.orientation.w - b.pose.orientation.w) < 1e-4;
  }
  void reset() {waiting_ = false; failures_ = 0;}
  void publish(const std::string & state, const std::string & reason)
  {
    std_msgs::msg::String message;
    message.data = "state=" + state + ";reason=" + reason +
      ";attempt=" + std::to_string(failures_) + ";goal_x=" +
      std::to_string(goal_.pose.position.x) + ";goal_y=" + std::to_string(goal_.pose.position.y);
    status_->publish(message);
    RCLCPP_INFO(node_->get_logger(), "Global planning recovery: %s", message.data.c_str());
  }
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr stop_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  geometry_msgs::msg::PoseStamped goal_;
  Clock::time_point started_{}, failed_at_{};
  bool waiting_{false}, have_goal_{false};
  int failures_{0};
  std::string reason_;
};
}  // namespace bringup

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<bringup::PlanFailureRetry>("PlanFailureRetry");
}

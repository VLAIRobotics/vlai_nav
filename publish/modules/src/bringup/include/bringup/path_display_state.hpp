#ifndef BRINGUP__PATH_DISPLAY_STATE_HPP_
#define BRINGUP__PATH_DISPLAY_STATE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <set>

#include <action_msgs/msg/goal_status.hpp>
#include <action_msgs/msg/goal_status_array.hpp>

namespace bringup
{

enum class NavigationAction
{
  ComputePath,
  FollowPath,
  NavigateToPose
};

struct PathDisplayClear
{
  bool global{false};
  bool local{false};
};

class PathDisplayState
{
public:
  void observeClock(std::int64_t now_nanoseconds)
  {
    if (have_clock_ && now_nanoseconds < last_clock_nanoseconds_) {
      ++timeline_generation_;
    }
    last_clock_nanoseconds_ = now_nanoseconds;
    have_clock_ = true;
  }

  PathDisplayClear observeStatuses(
    NavigationAction action, const action_msgs::msg::GoalStatusArray & message)
  {
    const auto action_index = index(action);
    auto & goal_generations = goal_generations_[action_index];
    std::set<GoalUuid> current_goal_ids;
    const action_msgs::msg::GoalStatus * latest = nullptr;
    std::uint64_t latest_generation = 0;
    for (const auto & status : message.status_list) {
      const auto & goal_id = status.goal_info.goal_id.uuid;
      current_goal_ids.insert(goal_id);
      const auto inserted = goal_generations.emplace(goal_id, timeline_generation_);
      const auto generation = inserted.first->second;
      if (latest == nullptr || generation > latest_generation ||
        (generation == latest_generation &&
        (isNewer(status, *latest) ||
        (sameGoal(status, *latest) && isTerminal(status.status) &&
        !isTerminal(latest->status)))))
      {
        latest = &status;
        latest_generation = generation;
      }
    }

    // Keep only goal IDs still reported by the action server. Their generation
    // remains stable across clock rollbacks while they are in its status list.
    for (auto it = goal_generations.begin(); it != goal_generations.end();) {
      if (current_goal_ids.count(it->first) == 0) {
        it = goal_generations.erase(it);
      } else {
        ++it;
      }
    }
    if (latest == nullptr) {
      return {};
    }

    auto & action_state = states_[action_index];
    if (!action_state.initialized ||
      latest_generation > action_state.latest_goal_generation ||
      (latest_generation == action_state.latest_goal_generation &&
      isNewer(*latest, action_state.latest_goal)))
    {
      action_state.latest_goal = *latest;
      action_state.initialized = true;
      action_state.terminal_processed = false;
      action_state.latest_goal_generation = latest_generation;
    } else if (!sameGoal(*latest, action_state.latest_goal)) {
      return {};
    }

    if (!isTerminal(latest->status) || action_state.terminal_processed) {
      return {};
    }
    action_state.terminal_processed = true;
    return clearFor(action, latest->status);
  }

private:
  using GoalUuid = std::array<std::uint8_t, 16>;

  struct ActionGoalState
  {
    bool initialized{false};
    bool terminal_processed{false};
    std::uint64_t latest_goal_generation{0};
    action_msgs::msg::GoalStatus latest_goal;
  };

  static constexpr std::size_t index(NavigationAction action)
  {
    return static_cast<std::size_t>(action);
  }

  static bool isTerminal(std::uint8_t status)
  {
    using GoalStatus = action_msgs::msg::GoalStatus;
    return status == GoalStatus::STATUS_SUCCEEDED ||
           status == GoalStatus::STATUS_CANCELED ||
           status == GoalStatus::STATUS_ABORTED;
  }

  static bool isNewer(
    const action_msgs::msg::GoalStatus & candidate,
    const action_msgs::msg::GoalStatus & current)
  {
    const auto & candidate_stamp = candidate.goal_info.stamp;
    const auto & current_stamp = current.goal_info.stamp;
    if (candidate_stamp.sec != current_stamp.sec) {
      return candidate_stamp.sec > current_stamp.sec;
    }
    if (candidate_stamp.nanosec != current_stamp.nanosec) {
      return candidate_stamp.nanosec > current_stamp.nanosec;
    }
    return candidate.goal_info.goal_id.uuid > current.goal_info.goal_id.uuid;
  }

  static bool sameGoal(
    const action_msgs::msg::GoalStatus & lhs,
    const action_msgs::msg::GoalStatus & rhs)
  {
    return lhs.goal_info.goal_id.uuid == rhs.goal_info.goal_id.uuid;
  }

  static PathDisplayClear clearFor(NavigationAction action, std::uint8_t status)
  {
    using GoalStatus = action_msgs::msg::GoalStatus;
    if (action == NavigationAction::NavigateToPose) {
      return {true, true};
    }
    if (action == NavigationAction::ComputePath && status == GoalStatus::STATUS_ABORTED) {
      return {false, true};
    }
    if (action == NavigationAction::ComputePath && status == GoalStatus::STATUS_CANCELED) {
      return {true, true};
    }
    if (action == NavigationAction::FollowPath && status == GoalStatus::STATUS_ABORTED) {
      return {false, true};
    }
    return {};
  }

  std::array<ActionGoalState, 3> states_;
  std::array<std::map<GoalUuid, std::uint64_t>, 3> goal_generations_;
  std::int64_t last_clock_nanoseconds_{0};
  std::uint64_t timeline_generation_{0};
  bool have_clock_{false};
};

}  // namespace bringup

#endif  // BRINGUP__PATH_DISPLAY_STATE_HPP_

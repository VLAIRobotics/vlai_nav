#include <chrono>
#include <cmath>
#include <cstdint>
#include <array>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace bringup
{

class NavigationGoalProxy : public rclcpp::Node
{
public:
  using Action = nav2_msgs::action::NavigateToPose;
  using PublicGoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using InternalGoalHandle = rclcpp_action::ClientGoalHandle<Action>;

  NavigationGoalProxy()
  : Node("navigation_goal_proxy")
  {
    const auto public_action = declare_parameter<std::string>(
      "public_action", "/navigate_to_pose");
    const auto internal_action = declare_parameter<std::string>(
      "internal_action", "/navigate_to_pose_internal");
    const auto ready_topic = declare_parameter<std::string>(
      "navigation_ready_topic", "/navigation_ready");
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    ready_timeout_ = declare_parameter<double>("navigation_ready_timeout", 0.5);
    if (!std::isfinite(ready_timeout_) || ready_timeout_ <= 0.0) {
      throw std::invalid_argument("navigation_ready_timeout must be positive");
    }
    if (public_action.empty() || internal_action.empty() || ready_topic.empty() ||
      global_frame_.empty() || public_action == internal_action)
    {
      throw std::invalid_argument("NavigationGoalProxy action names and ready topic are invalid");
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    internal_client_ = rclcpp_action::create_client<Action>(this, internal_action);
    requested_goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/navigation/requested_goal", rclcpp::QoS(1).reliable().transient_local());
    goal_identity_pub_ = create_publisher<std_msgs::msg::String>(
      "/navigation/goal_identity", rclcpp::QoS(1).reliable().transient_local());
    ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      ready_topic, rclcpp::QoS(1).reliable(),
      [this](std_msgs::msg::Bool::ConstSharedPtr message) {
        last_ready_received_ = std::chrono::steady_clock::now();
        readyCallback(message->data);
      });
    server_ = rclcpp_action::create_server<Action>(
      this, public_action,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal) {
        return goal && validGoal(goal->pose) ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
               rclcpp_action::GoalResponse::REJECT;
      },
      [this](const std::shared_ptr<PublicGoalHandle> goal) {
        return cancelCallback(goal);
      },
      [this](const std::shared_ptr<PublicGoalHandle> goal) {acceptedCallback(goal);});
    public_client_ = rclcpp_action::create_client<Action>(this, public_action);
    goal_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", rclcpp::QoS(1),
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr pose) {
        if (!validGoal(*pose) || !public_client_->action_server_is_ready()) {
          RCLCPP_WARN(get_logger(), "Cannot submit goal_pose to the public navigation action");
          return;
        }
        Action::Goal goal;
        goal.pose = *pose;
        auto options = rclcpp_action::Client<Action>::SendGoalOptions();
        options.result_callback = [](const InternalGoalHandle::WrappedResult &) {};
        public_client_->async_send_goal(goal, options);
      });
    retry_timer_ = create_wall_timer(
      std::chrono::milliseconds(100), [this]() {
        if (ready_ && std::chrono::steady_clock::now() - last_ready_received_ >
          std::chrono::duration<double>(ready_timeout_))
        {
          RCLCPP_WARN(get_logger(), "Navigation readiness heartbeat timed out; holding goal intent");
          readyCallback(false);
        }
        retryPendingPublicFinalizations();
        dispatchWhenReady();
      });

    RCLCPP_INFO(
      get_logger(), "Navigation goal proxy active: public=%s internal=%s readiness=%s "
      "global_frame=%s",
      public_action.c_str(), internal_action.c_str(), ready_topic.c_str(),
      global_frame_.c_str());
  }

private:
  struct ForwardState
  {
    std::uint64_t generation{0};
    Action::Goal goal;
    std::shared_ptr<PublicGoalHandle> public_handle;
    std::shared_ptr<InternalGoalHandle> internal_handle;
    bool send_pending{false};
    bool cancel_requested{false};
    bool system_interrupted{false};
    bool waiting_for_pause_signal{false};
    bool waiting_for_replaced_goal{false};
    bool goal_normalized{false};
    bool transform_wait_started{false};
    bool public_terminalized{false};
    std::string source_goal_frame;
    rclcpp_action::ResultCode interrupted_result_code{rclcpp_action::ResultCode::UNKNOWN};
    std::shared_ptr<Action::Result> interrupted_result;
    std::chrono::steady_clock::time_point pause_signal_deadline{};
    std::chrono::steady_clock::time_point replaced_goal_deadline{};
    std::chrono::steady_clock::time_point transform_wait_deadline{};
  };

  enum class PublicTerminal
  {
    SUCCEEDED,
    ABORTED,
    CANCELED
  };

  struct PendingPublicFinalization
  {
    std::shared_ptr<ForwardState> state;
    PublicTerminal terminal{PublicTerminal::ABORTED};
    std::shared_ptr<Action::Result> result;
  };

  static bool validGoal(const geometry_msgs::msg::PoseStamped & pose)
  {
    const auto & position = pose.pose.position;
    const auto & orientation = pose.pose.orientation;
    const double quaternion_norm = orientation.x * orientation.x +
      orientation.y * orientation.y + orientation.z * orientation.z +
      orientation.w * orientation.w;
    return !pose.header.frame_id.empty() &&
      std::isfinite(position.x) && std::isfinite(position.y) &&
      std::isfinite(position.z) && std::isfinite(orientation.x) &&
      std::isfinite(orientation.y) && std::isfinite(orientation.z) &&
      std::isfinite(orientation.w) && quaternion_norm > 1.0e-12;
  }

  static std::string uuidText(const std::array<std::uint8_t, 16> & uuid)
  {
    std::string text;
    text.reserve(32);
    constexpr char digits[] = "0123456789abcdef";
    for (const auto byte : uuid) {
      text.push_back(digits[(byte >> 4) & 0x0f]);
      text.push_back(digits[byte & 0x0f]);
    }
    return text;
  }

  bool tryNormalizeGoal(
    const std::shared_ptr<ForwardState> & state,
    geometry_msgs::msg::PoseStamped & normalized,
    std::string & failure_reason) const
  {
    try {
      if (state->goal.pose.header.frame_id == global_frame_) {
        normalized = state->goal.pose;
      } else {
        normalized = tf_buffer_->transform(
          state->goal.pose, global_frame_, tf2::durationFromSec(0.0));
      }
    } catch (const tf2::TransformException & exception) {
      failure_reason = exception.what();
      return false;
    }
    normalized.header.frame_id = global_frame_;
    normalized.header.stamp = now();
    if (!validGoal(normalized)) {
      failure_reason = "transformed_goal_is_invalid";
      return false;
    }
    return true;
  }

  bool hasUnresolvedInternalActionsLocked() const
  {
    return !unresolved_internal_actions_.empty();
  }

  void removeUnresolvedInternalActionLocked(const std::shared_ptr<ForwardState> & state)
  {
    for (auto it = unresolved_internal_actions_.begin();
      it != unresolved_internal_actions_.end(); ++it)
    {
      if (*it == state) {
        unresolved_internal_actions_.erase(it);
        return;
      }
    }
  }

  bool tryFinalizePublicGoal(
    const std::shared_ptr<ForwardState> & state,
    const PublicTerminal terminal,
    const std::shared_ptr<Action::Result> & result)
  {
    if (!state || state->public_terminalized) {
      return true;
    }
    auto & handle = state->public_handle;
    if (handle->is_canceling()) {
      handle->canceled(result);
      state->public_terminalized = true;
      return true;
    }
    if (!handle->is_active()) {
      state->public_terminalized = true;
      return true;
    }
    if (state->cancel_requested) {
      return false;
    }
    if (!handle->is_executing()) {
      return false;
    }
    switch (terminal) {
      case PublicTerminal::SUCCEEDED:
        handle->succeed(result);
        break;
      case PublicTerminal::ABORTED:
        handle->abort(result);
        break;
      case PublicTerminal::CANCELED:
        RCLCPP_ERROR(
          get_logger(), "Refusing canceled terminal transition without a public cancel request; "
          "aborting generation=%llu",
          static_cast<unsigned long long>(state->generation));
        handle->abort(result);
        break;
    }
    state->public_terminalized = true;
    return true;
  }

  void completeOrDeferPublicGoal(
    const std::shared_ptr<ForwardState> & state,
    const PublicTerminal terminal,
    const std::shared_ptr<Action::Result> & result)
  {
    if (tryFinalizePublicGoal(state, terminal, result)) {
      return;
    }
    for (const auto & pending : pending_public_finalizations_) {
      if (pending.state == state) {
        return;
      }
    }
    pending_public_finalizations_.push_back({state, terminal, result});
    RCLCPP_WARN(
      get_logger(), "Deferring public action terminal until its legal state transition is ready; "
      "generation=%llu cancel_requested=%s",
      static_cast<unsigned long long>(state->generation),
      state->cancel_requested ? "true" : "false");
  }

  void retryPendingPublicFinalizations()
  {
    for (auto it = pending_public_finalizations_.begin();
      it != pending_public_finalizations_.end();)
    {
      if (tryFinalizePublicGoal(it->state, it->terminal, it->result)) {
        it = pending_public_finalizations_.erase(it);
      } else {
        ++it;
      }
    }
  }

  rclcpp_action::CancelResponse cancelCallback(
    const std::shared_ptr<PublicGoalHandle> & goal)
  {
    std::shared_ptr<InternalGoalHandle> internal;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!active_ || active_->public_handle != goal) {
        return rclcpp_action::CancelResponse::REJECT;
      }
      active_->cancel_requested = true;
      internal = active_->internal_handle;
    }
    if (internal) {
      internal_client_->async_cancel_goal(internal);
    }
    RCLCPP_INFO(get_logger(), "Navigation intent canceled by its action client");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void acceptedCallback(const std::shared_ptr<PublicGoalHandle> & goal)
  {
    auto state = std::make_shared<ForwardState>();
    state->goal = *goal->get_goal();
    state->source_goal_frame = state->goal.pose.header.frame_id;
    state->public_handle = goal;
    std::shared_ptr<ForwardState> replaced;
    std::shared_ptr<InternalGoalHandle> replaced_internal;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      replaced = active_;
      if (replaced) {
        replaced_internal = replaced->internal_handle;
      }
      state->generation = ++generation_;
      if (hasUnresolvedInternalActionsLocked())
      {
        state->waiting_for_replaced_goal = true;
        state->replaced_goal_deadline = std::chrono::steady_clock::now() +
          std::chrono::seconds(2);
      }
      active_ = state;
    }

    if (replaced) {
      if (replaced_internal) {
        internal_client_->async_cancel_goal(replaced_internal);
      }
      completeOrDeferPublicGoal(
        replaced, PublicTerminal::ABORTED, std::make_shared<Action::Result>());
      RCLCPP_INFO(
        get_logger(), "Navigation intent replaced generation=%llu by generation=%llu "
        "previous_public_action_finalized=%s waiting_for_previous_internal_goal=%s",
        static_cast<unsigned long long>(replaced->generation),
        static_cast<unsigned long long>(state->generation),
        replaced->public_terminalized ? "true" : "deferred",
        state->waiting_for_replaced_goal ? "true" : "false");
    }

    RCLCPP_INFO(
      get_logger(), "Navigation intent accepted generation=%llu raw_target=(%.3f,%.3f) "
      "source_frame=%s global_frame=%s",
      static_cast<unsigned long long>(state->generation),
      state->goal.pose.pose.position.x, state->goal.pose.pose.position.y,
      state->source_goal_frame.c_str(), global_frame_.c_str());
    dispatchWhenReady();
  }

  void readyCallback(const bool ready)
  {
    std::shared_ptr<InternalGoalHandle> internal;
    bool changed = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      changed = ready_ != ready;
      ready_ = ready;
      if (changed && ready_ && active_ && active_->waiting_for_replaced_goal) {
        active_->replaced_goal_deadline =
          std::chrono::steady_clock::now() + std::chrono::seconds(2);
      }
      if (!ready_ && active_) {
        if (!active_->goal_normalized) {
          active_->transform_wait_started = false;
          active_->transform_wait_deadline = {};
        }
        if (!active_->system_interrupted &&
          (active_->internal_handle || active_->send_pending))
        {
          active_->system_interrupted = true;
          internal = active_->internal_handle;
        }
      }
    }
    if (changed) {
      RCLCPP_INFO(
        get_logger(), "Navigation readiness %s; saved goal intent %s",
        ready ? "ready" : "not ready", ready ? "will be replanned" : "is held");
    }
    if (internal) {
      internal_client_->async_cancel_goal(internal);
    }
    if (ready) {
      dispatchWhenReady();
    }
  }

  void dispatchWhenReady()
  {
    std::shared_ptr<ForwardState> state;
    std::shared_ptr<ForwardState> finish_state;
    PublicTerminal finish_terminal{PublicTerminal::ABORTED};
    std::shared_ptr<Action::Result> finish_result;
    bool normalize_goal = false;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      if (!active_) {
        return;
      }
      if (active_->waiting_for_replaced_goal && !active_->cancel_requested) {
        if (!ready_) {
          return;
        }
        if (hasUnresolvedInternalActionsLocked()) {
          if (std::chrono::steady_clock::now() < active_->replaced_goal_deadline) {
            return;
          }
          RCLCPP_ERROR(
            get_logger(), "Previous Nav2 goal cancellation timed out; aborting replacement "
            "generation=%llu while retaining the internal-action stop barrier",
            static_cast<unsigned long long>(active_->generation));
          finish_state = active_;
          finish_terminal = PublicTerminal::ABORTED;
          finish_result = std::make_shared<Action::Result>();
          active_.reset();
        } else {
          active_->waiting_for_replaced_goal = false;
        }
      }
      if (!finish_state && active_->waiting_for_pause_signal) {
        if (active_->cancel_requested) {
          finish_state = active_;
          finish_terminal = PublicTerminal::CANCELED;
          finish_result = std::make_shared<Action::Result>();
          active_.reset();
        } else if (!ready_) {
          active_->waiting_for_pause_signal = false;
          active_->system_interrupted = true;
        } else if (std::chrono::steady_clock::now() >= active_->pause_signal_deadline) {
          finish_state = active_;
          finish_terminal = PublicTerminal::ABORTED;
          finish_result = active_->interrupted_result ? active_->interrupted_result :
            std::make_shared<Action::Result>();
          active_.reset();
        } else {
          return;
        }
      }
      if (!finish_state && active_) {
        if (active_->cancel_requested && !active_->send_pending && !active_->internal_handle) {
          finish_state = active_;
          finish_terminal = PublicTerminal::CANCELED;
          finish_result = std::make_shared<Action::Result>();
          active_.reset();
        } else if (ready_ && !active_->cancel_requested && !active_->send_pending &&
          !active_->internal_handle)
        {
          state = active_;
          normalize_goal = !state->goal_normalized;
          if (!normalize_goal) {
            state->send_pending = true;
          }
        }
      }
    }
    if (finish_state) {
      completeOrDeferPublicGoal(finish_state, finish_terminal, finish_result);
      return;
    }
    if (normalize_goal && state) {
      geometry_msgs::msg::PoseStamped normalized_goal;
      std::string failure_reason;
      if (!tryNormalizeGoal(state, normalized_goal, failure_reason)) {
        const auto now = std::chrono::steady_clock::now();
        bool transform_timed_out = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (active_ == state && !state->cancel_requested) {
            if (!state->transform_wait_started) {
              state->transform_wait_started = true;
              state->transform_wait_deadline = now + std::chrono::seconds(5);
            }
            transform_timed_out = now >= state->transform_wait_deadline;
            if (transform_timed_out) {
              active_.reset();
            }
          }
        }
        if (transform_timed_out) {
          RCLCPP_ERROR(
            get_logger(), "Navigation goal transform timed out: generation=%llu "
            "source_frame=%s target_frame=%s reason=%s timeout=5s",
            static_cast<unsigned long long>(state->generation),
            state->source_goal_frame.c_str(), global_frame_.c_str(), failure_reason.c_str());
          completeOrDeferPublicGoal(
            state, PublicTerminal::ABORTED, std::make_shared<Action::Result>());
        } else {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Waiting for a stable-frame goal transform: generation=%llu source_frame=%s "
            "target_frame=%s reason=%s",
            static_cast<unsigned long long>(state->generation),
            state->source_goal_frame.c_str(), global_frame_.c_str(), failure_reason.c_str());
        }
        return;
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (active_ != state || state->cancel_requested || !ready_) {
          return;
        }
        state->goal.pose = normalized_goal;
        state->goal_normalized = true;
        state->transform_wait_started = false;
      }
      requested_goal_pub_->publish(normalized_goal);
      RCLCPP_INFO(
        get_logger(), "Navigation intent frozen in global frame: generation=%llu "
        "source_frame=%s target=(%.3f,%.3f) frame=%s",
        static_cast<unsigned long long>(state->generation),
        state->source_goal_frame.c_str(), normalized_goal.pose.position.x,
        normalized_goal.pose.position.y, normalized_goal.header.frame_id.c_str());
      dispatchWhenReady();
      return;
    }
    if (!state || !internal_client_->action_server_is_ready()) {
      if (state) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (active_ == state) {
          state->send_pending = false;
        }
      }
      return;
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (active_ != state || state->cancel_requested || !ready_) {
        state->send_pending = false;
        return;
      }
      unresolved_internal_actions_.push_back(state);
    }

    auto options = rclcpp_action::Client<Action>::SendGoalOptions();
    options.goal_response_callback =
      [this, state](InternalGoalHandle::SharedPtr internal) {
        bool cancel_internal = false;
        bool dispatch_replacement = false;
        bool publish_identity = false;
        bool reject_public = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          state->send_pending = false;
          if (!internal) {
            removeUnresolvedInternalActionLocked(state);
            if (active_ == state && state->cancel_requested) {
              return;
            } else if (active_ == state && (!ready_ || state->system_interrupted)) {
              state->system_interrupted = false;
            } else if (active_ == state && ready_) {
              reject_public = true;
              active_.reset();
            }
            if (active_ && active_->waiting_for_replaced_goal &&
              !hasUnresolvedInternalActionsLocked())
            {
              active_->waiting_for_replaced_goal = false;
              dispatch_replacement = true;
            }
          } else {
            state->internal_handle = internal;
            cancel_internal = active_ != state || state->cancel_requested || !ready_;
            publish_identity = active_ == state && !state->cancel_requested && ready_;
          }
        }
        if (internal && cancel_internal) {
          internal_client_->async_cancel_goal(internal);
        }
        if (reject_public) {
          RCLCPP_ERROR(get_logger(), "Nav2 rejected the current navigation goal");
          completeOrDeferPublicGoal(
            state, PublicTerminal::ABORTED, std::make_shared<Action::Result>());
        }
        if (publish_identity && internal) {
          std_msgs::msg::String identity;
          identity.data = std::to_string(state->generation) + ":" +
            uuidText(state->public_handle->get_goal_id()) + ":" +
            uuidText(internal->get_goal_id());
          goal_identity_pub_->publish(identity);
          RCLCPP_INFO(
            get_logger(), "Navigation goal identity mapped generation=%llu public_id=%s "
            "internal_id=%s",
            static_cast<unsigned long long>(state->generation),
            uuidText(state->public_handle->get_goal_id()).c_str(),
            uuidText(internal->get_goal_id()).c_str());
        }
        if (dispatch_replacement) {
          dispatchWhenReady();
        }
      };
    options.feedback_callback =
      [this, state](InternalGoalHandle::SharedPtr,
      const std::shared_ptr<const Action::Feedback> feedback) {
        std::shared_ptr<PublicGoalHandle> target;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (active_ == state && !state->cancel_requested && ready_) {
            target = state->public_handle;
          }
        }
        if (target && feedback) {
          target->publish_feedback(std::make_shared<Action::Feedback>(*feedback));
        }
      };
    options.result_callback =
      [this, state](const InternalGoalHandle::WrappedResult & result) {
        std::shared_ptr<ForwardState> finish_state;
        PublicTerminal finish_terminal{PublicTerminal::ABORTED};
        bool retry = false;
        bool dispatch_replacement = false;
        std::shared_ptr<Action::Result> finish_result;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          state->internal_handle.reset();
          state->send_pending = false;
          removeUnresolvedInternalActionLocked(state);
          if (active_ != state) {
            finish_state = state;
            finish_terminal = state->cancel_requested ?
              PublicTerminal::CANCELED : PublicTerminal::ABORTED;
          } else if (state->cancel_requested) {
            finish_state = state;
            finish_terminal = PublicTerminal::CANCELED;
            active_.reset();
          } else if (!ready_ || state->system_interrupted) {
            state->system_interrupted = false;
            retry = ready_;
          } else if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            finish_state = state;
            finish_terminal = PublicTerminal::SUCCEEDED;
            active_.reset();
          } else {
            state->waiting_for_pause_signal = true;
            state->interrupted_result_code = result.code;
            state->interrupted_result = result.result ?
              std::make_shared<Action::Result>(*result.result) :
              std::make_shared<Action::Result>();
            state->pause_signal_deadline = std::chrono::steady_clock::now() +
              std::chrono::milliseconds(500);
          }
          if (active_ && active_->waiting_for_replaced_goal &&
            !hasUnresolvedInternalActionsLocked())
          {
            active_->waiting_for_replaced_goal = false;
            dispatch_replacement = true;
          }
          if (finish_state) {
            finish_result = result.result ?
              std::make_shared<Action::Result>(*result.result) :
              std::make_shared<Action::Result>();
          }
        }
        if (finish_state) {
          completeOrDeferPublicGoal(finish_state, finish_terminal, finish_result);
        }
        if (retry || dispatch_replacement) {
          dispatchWhenReady();
        }
      };
    try {
      internal_client_->async_send_goal(state->goal, options);
    } catch (const std::exception & exception) {
      bool finish_public = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        removeUnresolvedInternalActionLocked(state);
        state->send_pending = false;
        if (active_ == state) {
          active_.reset();
          finish_public = true;
        }
      }
      RCLCPP_ERROR(
        get_logger(), "Failed to submit internal navigation goal generation=%llu: %s",
        static_cast<unsigned long long>(state->generation), exception.what());
      if (finish_public) {
        completeOrDeferPublicGoal(
          state, PublicTerminal::ABORTED, std::make_shared<Action::Result>());
      }
      dispatchWhenReady();
    }
  }

  std::mutex mutex_;
  std::uint64_t generation_{0};
  bool ready_{false};
  double ready_timeout_{0.5};
  std::chrono::steady_clock::time_point last_ready_received_{};
  std::shared_ptr<ForwardState> active_;
  std::vector<PendingPublicFinalization> pending_public_finalizations_;
  std::vector<std::shared_ptr<ForwardState>> unresolved_internal_actions_;
  std::string global_frame_;
  tf2_ros::Buffer::SharedPtr tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Client<Action>::SharedPtr internal_client_;
  rclcpp_action::Client<Action>::SharedPtr public_client_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr requested_goal_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr goal_identity_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::TimerBase::SharedPtr retry_timer_;
};

}  // namespace bringup

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<bringup::NavigationGoalProxy>());
  rclcpp::shutdown();
  return 0;
}

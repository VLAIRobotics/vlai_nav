#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#include <QGuiApplication>
#include <QScreen>
#include <QScrollArea>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QShortcut>
#include <QKeySequence>
#include <QTime>
#include <QTimer>
#include <QVBoxLayout>

#include <action_msgs/msg/goal_status_array.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/config.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <small_gicp_relocalization/msg/relocalization_status.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace bringup
{

class NavigationStatusPanel : public rviz_common::Panel
{
public:
  explicit NavigationStatusPanel(QWidget * parent = nullptr)
  : rviz_common::Panel(parent)
  {
    auto * content = new QWidget(this);
    auto * layout = new QVBoxLayout(content);
    navigation_ = new QLabel("导航：等待状态", this);
    execution_ = new QLabel("任务执行：等待导航任务", this);
    health_ = new QLabel("定位：等待健康状态", this);
    map_matching_ = new QLabel("地图匹配：等待状态", this);
    inputs_ = new QLabel("输入：等待 IMU / 里程计", this);
    obstacles_ = new QLabel("实时障碍：等待数据", this);
    planner_ = new QLabel("规划：等待状态", this);
    for (auto * label : {navigation_, execution_, health_, map_matching_, inputs_, obstacles_, planner_}) {
      label->setWordWrap(true);
      layout->addWidget(label);
    }
    auto * cancel_button = new QPushButton("取消当前导航任务", this);
    layout->addWidget(cancel_button);
    connect(cancel_button, &QPushButton::clicked, this, [this]() {
      if (!cancel_client_->service_is_ready()) {
        messages_->appendPlainText("取消失败：导航服务尚未就绪");
        return;
      }
      cancel_client_->async_send_request(std::make_shared<action_msgs::srv::CancelGoal::Request>());
      messages_->appendPlainText("已请求取消导航任务");
    });
    save_map_button_ = new QPushButton("保存融合地图 (Ctrl+R)", this);
    save_map_status_ = new QLabel("地图保存：等待操作", this);
    save_map_status_->setWordWrap(true);
    layout->addWidget(save_map_button_);
    layout->addWidget(save_map_status_);
    connect(save_map_button_, &QPushButton::clicked, this, [this]() {saveMap();});
    auto * save_map_shortcut = new QShortcut(QKeySequence("Ctrl+R"), this);
    connect(save_map_shortcut, &QShortcut::activated, this, [this]() {saveMap();});
    legend_ = new QLabel(
      "蓝到红：膨胀代价；青色：机器人内切禁区；紫色：致命障碍\n"
      "黄线：全局路径；绿线：局部路径", this);
    legend_->setWordWrap(true);
    layout->addWidget(legend_);
    auto * heading = new QLabel("最近警告 / 错误（历史记录）", this);
    layout->addWidget(heading);
    messages_ = new QPlainTextEdit(this);
    messages_->setReadOnly(true);
    messages_->setMaximumBlockCount(40);
    messages_->setMinimumHeight(85);
    messages_->setMaximumHeight(180);
    messages_->setPlaceholderText("暂无诊断消息。规划失败时显示节点原始原因。");
    layout->addWidget(messages_);

    node_ = std::make_shared<rclcpp::Node>("navigation_status_panel",
      rclcpp::NodeOptions().use_global_arguments(false));
    save_map_client_ = node_->create_client<std_srvs::srv::Trigger>("/navigation/save_map");
    cancel_client_ = node_->create_client<action_msgs::srv::CancelGoal>(
      "/navigate_to_pose/_action/cancel_goal");
    executor_.add_node(node_);
    planning_retry_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/navigation/planning_retry_status", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr message) {
        planning_retry_status_ = message->data;
      });
    ready_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/navigation_ready", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::Bool::ConstSharedPtr message) {
        navigation_ready_ = message->data;
        if (navigation_ready_) {
          last_navigation_pause_reason_.clear();
          navigation_->setText("导航门控：已就绪");
        } else {
          showNavigationPauseReason();
        }
      });
    health_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/fastlio/health", rclcpp::QoS(1).best_effort(),
      [this](std_msgs::msg::Bool::ConstSharedPtr message) {
        have_health_ = true;
        healthy_ = message->data;
        health_received_ = Clock::now();
      });
    recovery_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/fastlio/recovery_state", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr message) {recovery_state_ = message->data;});
    matching_sub_ = node_->create_subscription<small_gicp_relocalization::msg::RelocalizationStatus>(
      "/small_gicp/relocalization_status", rclcpp::QoS(1).best_effort(),
      [this](small_gicp_relocalization::msg::RelocalizationStatus::ConstSharedPtr message) {
        matching_status_ = *message;
        matching_received_ = Clock::now();
        have_matching_ = true;
      });
    imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
      "/livox/imu", rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr message) {
        imu_received_ = Clock::now();
        imu_stamp_ = rclcpp::Time(message->header.stamp).nanoseconds();
      });
    odometry_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/Odometry", rclcpp::SensorDataQoS().keep_last(1),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
        odometry_received_ = Clock::now();
        odometry_stamp_ = rclcpp::Time(message->header.stamp).nanoseconds();
      });
    cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/obstacles/blocking", rclcpp::QoS(1).best_effort(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
        have_cloud_ = true;
        point_count_ = static_cast<std::uint64_t>(message->width) * message->height;
        cloud_received_ = Clock::now();
      });
    planner_sub_ = node_->create_subscription<action_msgs::msg::GoalStatusArray>(
      "/compute_path_to_pose/_action/status", rclcpp::QoS(1).reliable().transient_local(),
      [this](action_msgs::msg::GoalStatusArray::ConstSharedPtr message) {
        if (message->status_list.empty()) return;
        auto latest = message->status_list.end();
        for (auto it = message->status_list.begin(); it != message->status_list.end(); ++it) {
          const auto & stamp = it->goal_info.stamp;
          if (have_navigation_goal_id_ && stampLess(stamp, active_navigation_goal_stamp_)) {
            continue;
          }
          if (latest == message->status_list.end() ||
            stampLess(latest->goal_info.stamp, stamp))
          {
            latest = it;
          }
        }
        if (latest == message->status_list.end()) return;

        const auto & stamp = latest->goal_info.stamp;
        if (have_planner_status_ && stampLess(stamp, latest_planner_status_stamp_)) return;
        have_planner_status_ = true;
        latest_planner_status_stamp_ = stamp;
        latest_planner_status_ = latest->status;
        showPlannerStatus(latest_planner_status_);
      });
    navigation_goal_sub_ = node_->create_subscription<action_msgs::msg::GoalStatusArray>(
      "/navigate_to_pose/_action/status", rclcpp::QoS(1).reliable().transient_local(),
      [this](action_msgs::msg::GoalStatusArray::ConstSharedPtr message) {
        if (message->status_list.empty()) return;
        const auto latest = std::max_element(
          message->status_list.begin(), message->status_list.end(),
          [](const auto & a, const auto & b) {
            if (a.goal_info.stamp.sec != b.goal_info.stamp.sec) {
              return a.goal_info.stamp.sec < b.goal_info.stamp.sec;
            }
            return a.goal_info.stamp.nanosec < b.goal_info.stamp.nanosec;
          });
        const auto & goal_id = latest->goal_info.goal_id.uuid;
        if (!have_navigation_goal_id_ || goal_id != active_navigation_goal_id_) {
          active_navigation_goal_id_ = goal_id;
          have_navigation_goal_id_ = true;
          active_navigation_goal_stamp_ = latest->goal_info.stamp;
          local_wait_status_.clear();
          planning_retry_status_.clear();
          active_execution_goal_id_.clear();
          have_navigation_status_ = false;
          latest_navigation_status_stamp_ = builtin_interfaces::msg::Time();
          updateActiveExecutionGoalIdentity();
          planner_->setText("导航目标已更新，等待本目标规划结果");
          if (have_planner_status_ &&
            !stampLess(latest_planner_status_stamp_, active_navigation_goal_stamp_))
          {
            showPlannerStatus(latest_planner_status_);
          }
        }
        if (!have_navigation_status_ ||
          !stampLess(latest->goal_info.stamp, latest_navigation_status_stamp_))
        {
          have_navigation_status_ = true;
          latest_navigation_status_stamp_ = latest->goal_info.stamp;
          latest_navigation_status_ = latest->status;
          refreshExecutionStatus();
        }
      });
    goal_identity_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/navigation/goal_identity", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr message) {
        const auto first_separator = message->data.find(':');
        const auto second_separator = first_separator == std::string::npos ?
          std::string::npos : message->data.find(':', first_separator + 1);
        if (first_separator == std::string::npos || second_separator == std::string::npos ||
          first_separator == 0 || second_separator - first_separator != 33 ||
          message->data.size() - second_separator != 33)
        {
          mapped_public_goal_id_.clear();
          mapped_execution_goal_id_.clear();
          active_execution_goal_id_.clear();
          refreshExecutionStatus();
          return;
        }
        mapped_public_goal_id_ = message->data.substr(first_separator + 1, 32);
        mapped_execution_goal_id_ = message->data.substr(second_separator + 1, 32);
        updateActiveExecutionGoalIdentity();
        refreshExecutionStatus();
      });
    local_wait_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/navigation/local_wait_status", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr message) {
        local_wait_status_ = message->data;
        refreshExecutionStatus();
      });
    teb_failure_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/navigation/teb_failure_diagnostic", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr message) {
        if (message->data == last_teb_diagnostic_) {
          return;
        }
        last_teb_diagnostic_ = message->data;
        messages_->appendPlainText(QTime::currentTime().toString("HH:mm:ss") +
          " [TEB 碰撞诊断]\n" + QString::fromStdString(message->data));
      });
    log_sub_ = node_->create_subscription<rcl_interfaces::msg::Log>(
      "/rosout", rclcpp::QoS(50).best_effort().durability_volatile(),
      [this](rcl_interfaces::msg::Log::ConstSharedPtr message) {
        if (message->level < rcl_interfaces::msg::Log::WARN) return;
        const std::vector<std::string> sources = {
          "planner_server", "controller_server", "bt_navigator",
          "bt_navigator_navigate_to_pose_rclcpp_node", "navigation_gate",
          "global_costmap", "local_costmap", "nonground_height_filter",
          "navigation_obstacle_display", "fastdem", "laser_mapping", "livox_lidar_publisher"};
        if (std::none_of(sources.begin(), sources.end(), [&](const auto & source) {
            return message->name == source || message->name.find(source + ".") == 0;
          })) return;
        const auto text = QString::fromStdString(message->msg);
        QString hint;
        if (message->name == "navigation_gate" &&
          text.startsWith("Navigation gate PAUSED:"))
        {
          if (!navigation_ready_) {
            last_navigation_pause_reason_ = text.mid(
              QStringLiteral("Navigation gate PAUSED:").size()).trimmed();
            showNavigationPauseReason();
          }
        }
        if (text.startsWith("Goal is occupied in inflated global costmap:")) {
          hint = "本条诊断中的目标坐标落在致命代价格（254）；请重新选择该目标。\n";
        } else if (text.startsWith("Goal is in unknown space:")) {
          hint = "目标格 255 表示 NO_INFORMATION；恢复可尝试观测该格，但规划器仍拒绝穿越未知区域。\n";
        } else if (text.startsWith("Goal cost exceeds recovery threshold:")) {
          hint = "恢复入口目标代价达到致命阈值 254，恢复已停止。\n";
        } else if (text.startsWith("Cannot plan:")) {
          hint = "起点或终点不满足规划条件。原始代价：253=膨胀禁区，254=障碍，255=未知。\n";
        } else if ((text.startsWith("No connected path:") || text.contains("category=global_no_path"))) {
          hint = "未找到连通路径，请检查膨胀代价、障碍和未知区域。\n";
        } else if (text.contains("outside map bounds")) {
          hint = "起点或终点超出地图边界。\n";
        }
        messages_->appendPlainText(QTime::currentTime().toString("HH:mm:ss") + " [" +
          QString::fromStdString(message->name) + "]\n" + hint + text);
      });
    timer_ = new QTimer(this);
    connect(timer_, &QTimer::timeout, this, [this]() {
      if (!rclcpp::ok()) return;
      executor_.spin_some(std::chrono::milliseconds(5));
      refresh();
    });
    timer_->start(100);
    auto * scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setWidget(content);
    auto * outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->addWidget(scroll);
    QTimer::singleShot(500, this, [this]() {
      auto * screen = QGuiApplication::primaryScreen();
      if (!screen) return;
      auto * top = window();
      const auto area = screen->availableGeometry().adjusted(12, 12, -12, -12);
      const int border_width = top->frameGeometry().width() - top->width();
      const int border_height = top->frameGeometry().height() - top->height();
      top->resize(std::min(top->width(), std::max(1, area.width() - border_width)),
        std::min(top->height(), std::max(1, area.height() - border_height)));
      const auto frame = top->frameGeometry();
      top->move(std::clamp(frame.x(), area.left(),
        std::max(area.left(), area.right() - frame.width() + 1)),
        std::clamp(frame.y(), area.top(),
        std::max(area.top(), area.bottom() - frame.height() + 1)));
    });
  }

  void load(const rviz_common::Config & config) override
  {
    rviz_common::Panel::load(config);
    QString mode;
    config.mapGetString("Navigation Mode", &mode);
    mapped_mode_ = mode != "unmapped";
    if (!mapped_mode_) {
      legend_->setText("红色框：实际车体；代价地图显示障碍与膨胀\n"
        "黄线：全局路径；绿线：局部路径");
    }
    map_matching_->setVisible(mapped_mode_);
    save_map_button_->setVisible(mapped_mode_);
    save_map_status_->setVisible(mapped_mode_);
    refresh();
  }

  void save(rviz_common::Config config) const override
  {
    rviz_common::Panel::save(config);
    config.mapSetValue("Navigation Mode", mapped_mode_ ? "mapped" : "unmapped");
  }

  ~NavigationStatusPanel() override
  {
    timer_->stop();
    executor_.remove_node(node_);
  }

private:
  using Clock = std::chrono::steady_clock;

  static bool stampLess(
    const builtin_interfaces::msg::Time & lhs,
    const builtin_interfaces::msg::Time & rhs)
  {
    return lhs.sec < rhs.sec || (lhs.sec == rhs.sec && lhs.nanosec < rhs.nanosec);
  }

  static QString statusField(const std::string & status, const std::string & key)
  {
    const auto start = status.find(key);
    if (start == std::string::npos) {
      return {};
    }
    const auto value_start = start + key.size();
    const auto end = status.find(';', value_start);
    return QString::fromStdString(status.substr(value_start, end - value_start));
  }

  static std::string uuidText(const std::array<std::uint8_t, 16> & uuid)
  {
    constexpr char kHex[] = "0123456789abcdef";
    std::string text;
    text.reserve(uuid.size() * 2);
    for (const auto byte : uuid) {
      text.push_back(kHex[(byte >> 4) & 0x0f]);
      text.push_back(kHex[byte & 0x0f]);
    }
    return text;
  }

  void updateActiveExecutionGoalIdentity()
  {
    if (have_navigation_goal_id_ &&
      mapped_public_goal_id_ == uuidText(active_navigation_goal_id_))
    {
      active_execution_goal_id_ = mapped_execution_goal_id_;
    } else {
      active_execution_goal_id_.clear();
    }
  }

  bool localStatusMatchesCurrentGoal() const
  {
    return !active_execution_goal_id_.empty() &&
      statusField(local_wait_status_, "goal_id=").toStdString() == active_execution_goal_id_;
  }

  void refreshExecutionStatus()
  {
    using Status = action_msgs::msg::GoalStatus;
    if (have_navigation_status_ && latest_navigation_status_ == Status::STATUS_SUCCEEDED) {
      execution_->setText("任务已到达");
      return;
    }
    if (have_navigation_status_ && latest_navigation_status_ == Status::STATUS_ABORTED) {
      execution_->setText("任务失败，请查看下方规划 / 控制诊断");
      return;
    }
    if (have_navigation_status_ && latest_navigation_status_ == Status::STATUS_CANCELED) {
      execution_->setText("任务已取消");
      return;
    }
    if (mapped_mode_ && !navigation_ready_ && have_navigation_status_ &&
      (latest_navigation_status_ == Status::STATUS_ACCEPTED ||
       latest_navigation_status_ == Status::STATUS_EXECUTING))
    {
      execution_->setText("导航暂停：等待定位或感知恢复，目标已保留");
      return;
    }
    if (localStatusMatchesCurrentGoal() &&
      local_wait_status_.find("state=blocked_waiting_retry") == 0)
    {
      const auto remaining = statusField(local_wait_status_, "remaining_sec=");
      const auto collision = statusField(local_wait_status_, "last_collision=");
      QString text = QString("局部受阻，等待重试（剩余 %1 秒）").arg(remaining);
      if (!collision.isEmpty()) {
        text += "\n最后碰撞：" + collision;
      }
      execution_->setText(text);
      return;
    }
    if (localStatusMatchesCurrentGoal() && local_wait_status_.find("state=failed") == 0) {
      const auto reason = statusField(local_wait_status_, "reason=");
      const auto collision = statusField(local_wait_status_, "last_collision=");
      QString text = "局部重试失败：" + reason;
      if (!collision.isEmpty()) {
        text += "\n最后碰撞：" + collision;
      }
      execution_->setText(text);
      return;
    }
    if (localStatusMatchesCurrentGoal() && local_wait_status_.find("state=retrying") == 0) {
      execution_->setText("局部路径恢复中，正在重试");
      return;
    }
    if (localStatusMatchesCurrentGoal() && local_wait_status_.find("state=planning") == 0) {
      execution_->setText("等待当前目标的新路径");
      return;
    }
    if (localStatusMatchesCurrentGoal() && local_wait_status_.find("state=executing") == 0) {
      execution_->setText("局部路径执行中");
      return;
    }
    if (localStatusMatchesCurrentGoal() && local_wait_status_.find("state=stopped") == 0) {
      execution_->setText("局部执行已停止：正在等待任务结果或续接新的路径");
      return;
    }
    if (!have_navigation_status_) {
      execution_->setText("任务执行：等待导航任务");
      return;
    }
    switch (latest_navigation_status_) {
      case Status::STATUS_ACCEPTED:
      case Status::STATUS_EXECUTING:
        execution_->setText("任务执行中");
        break;
      case Status::STATUS_SUCCEEDED:
        execution_->setText("任务已到达");
        break;
      case Status::STATUS_ABORTED:
        execution_->setText("任务失败，请查看下方规划 / 控制诊断");
        break;
      case Status::STATUS_CANCELED:
        execution_->setText("任务已取消");
        break;
      default:
        execution_->setText("任务执行：等待导航任务");
        break;
    }
  }

  void showPlannerStatus(std::uint8_t status)
  {
    using Status = action_msgs::msg::GoalStatus;
    switch (status) {
      case Status::STATUS_ACCEPTED:
      case Status::STATUS_EXECUTING:
        planner_->setText("规划：正在计算路径");
        break;
      case Status::STATUS_SUCCEEDED:
        planner_->setText("最近一次规划：成功");
        break;
      case Status::STATUS_ABORTED:
        planner_->setText("最近一次规划：失败，请查看下方目标关联诊断");
        break;
      case Status::STATUS_CANCELED:
        planner_->setText("最近一次规划：已取消");
        break;
      default:
        planner_->setText("规划：等待状态");
        break;
    }
  }

  QString navigationPauseHint(const QString & reason) const
  {
    if (reason.contains("FAST-LIO", Qt::CaseInsensitive)) {
      return "检查 FAST-LIO 健康状态以及 LiDAR/IMU 输入。";
    }
    if (reason.contains("terrain", Qt::CaseInsensitive) ||
      reason.contains("FastDEM", Qt::CaseInsensitive))
    {
      return "检查 FastDEM 地形状态和数据时效。";
    }
    if (reason.contains("localization", Qt::CaseInsensitive) ||
      reason.contains("relocalization", Qt::CaseInsensitive) ||
      reason.contains("handoff", Qt::CaseInsensitive))
    {
      return "检查重定位状态与 map→odom 交接。";
    }
    return "检查导航门控输入和上方健康状态。";
  }

  void showNavigationPauseReason()
  {
    if (last_navigation_pause_reason_.isEmpty()) {
      navigation_->setText("导航门控：尚未就绪 / 已暂停");
      return;
    }
    navigation_->setText(QString("导航门控：已暂停\n原因：%1\n%2")
      .arg(last_navigation_pause_reason_, navigationPauseHint(last_navigation_pause_reason_)));
  }

  void saveMap()
  {
    if (!mapped_mode_) return;
    using Trigger = std_srvs::srv::Trigger;
    if (!save_map_client_->service_is_ready()) {
      save_map_status_->setText("地图保存：保存服务暂不可用");
      return;
    }
    save_map_button_->setEnabled(false);
    save_map_status_->setText("地图保存：正在收集一致快照并写入文件");
    save_map_client_->async_send_request(
      std::make_shared<Trigger::Request>(),
      [this](rclcpp::Client<Trigger>::SharedFuture future) {
        save_map_button_->setEnabled(true);
        try {
          const auto response = future.get();
          const auto prefix = response->success ? QString("地图保存完成：") : QString("地图保存失败：");
          save_map_status_->setText(prefix + QString::fromStdString(response->message));
        } catch (const std::exception & exception) {
          save_map_status_->setText(QString("地图保存失败：%1").arg(exception.what()));
        }
      });
  }

  void refresh()
  {
    if (!mapped_mode_) {
      navigation_->setText("无图导航：连续里程计定位；任务状态见规划 / 执行");
    } else if (ready_sub_->get_publisher_count() == 0) {
      navigation_->setText("导航门控：发布节点离线 / 尚未启动");
    }
    if (have_health_) {
      const double age = std::chrono::duration<double>(Clock::now() - health_received_).count();
      health_->setText(age > 0.8 ? "里程计：健康消息接收超时" :
        (healthy_ ? "里程计：健康" : "里程计：未通过健康检查"));
      if (age <= 0.8 && !healthy_) {
        health_->setText(health_->text() +
          (recovery_state_ == "RELOCALIZATION_REQUIRED" ?
          "；姿态保持，等待完整重定位" : "；姿态可能保持，禁止导航"));
      }
    }
    if (mapped_mode_ && have_matching_) {
      const double heartbeat_age = std::chrono::duration<double>(
        Clock::now() - matching_received_).count();
      const auto success_stamp = rclcpp::Time(matching_status_.last_success_time).nanoseconds();
      const double success_age = success_stamp > 0 ?
        (node_->now().nanoseconds() - success_stamp) / 1e9 : -1.0;
      const auto success_text = success_stamp > 0 ?
        QString("%1s 前").arg(std::max(0.0, success_age), 0, 'f', 1) : QString("尚无可信匹配");
      map_matching_->setText(QString("地图匹配：%1；最近成功：%2")
        .arg(heartbeat_age > 1.5 ? "状态接收超时" :
          (matching_status_.valid ? (matching_status_.degraded ? "降级保持" : "有效") : "等待可信匹配"))
        .arg(success_text));
    }
    refreshExecutionStatus();
    const auto input_age = [this](const int64_t stamp, const Clock::time_point received) {
        if (stamp <= 0) return QString("未收到");
        const double receipt_age = std::chrono::duration<double>(Clock::now() - received).count();
        const double source_age = (node_->now().nanoseconds() - stamp) / 1e9;
        return QString("源 %1s / 接收 %2s").arg(source_age, 0, 'f', 1).arg(receipt_age, 0, 'f', 1);
      };
    inputs_->setText(QString("IMU：%1\n里程计：%2；恢复状态：%3")
      .arg(input_age(imu_stamp_, imu_received_))
      .arg(input_age(odometry_stamp_, odometry_received_))
      .arg(recovery_state_.empty() ? QString("等待状态") : QString::fromStdString(recovery_state_)));
    if (have_navigation_status_ &&
      (latest_navigation_status_ == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
      latest_navigation_status_ == action_msgs::msg::GoalStatus::STATUS_ACCEPTED))
    {
      const auto state = statusField(planning_retry_status_, "state=");
      if (state == "waiting" || state == "retrying") {
        const auto reason = statusField(planning_retry_status_, "reason=");
        planner_->setText(QString("规划：%1，第 %2 次尝试（停车等待）")
          .arg(reason == "data_unavailable" ? "等待定位/地图数据恢复" : "等待可通行路径")
          .arg(statusField(planning_retry_status_, "attempt=")));
      }
    }
    if (have_cloud_) {
      const double age = std::chrono::duration<double>(Clock::now() - cloud_received_).count();
      if (age > 1.0) {
        obstacles_->setText(QString("实时障碍：已 %1 秒没有更新").arg(age, 0, 'f', 1));
      } else if (point_count_ == 0) {
        obstacles_->setText("实时障碍：已收到空帧，本帧无阻挡点");
      } else {
        obstacles_->setText(QString("实时障碍：收到 %1 点，%2 秒前接收")
          .arg(static_cast<qulonglong>(point_count_)).arg(age, 0, 'f', 1));
      }
    }
  }

  QLabel * navigation_;
  QLabel * execution_;
  QLabel * health_;
  QLabel * map_matching_;
  QLabel * inputs_;
  QLabel * obstacles_;
  QLabel * planner_;
  QPushButton * save_map_button_;
  QLabel * save_map_status_;
  QPlainTextEdit * messages_;
  QTimer * timer_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_, health_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr recovery_sub_;
  rclcpp::Subscription<small_gicp_relocalization::msg::RelocalizationStatus>::SharedPtr matching_sub_;
  small_gicp_relocalization::msg::RelocalizationStatus matching_status_;
  Clock::time_point matching_received_;
  bool have_matching_{false};
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr planner_sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr navigation_goal_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr goal_identity_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr local_wait_sub_, teb_failure_sub_;
  rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr log_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr save_map_client_;
  rclcpp::Client<action_msgs::srv::CancelGoal>::SharedPtr cancel_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr planning_retry_sub_;
  std::string planning_retry_status_;
  QLabel * legend_{nullptr};
  bool mapped_mode_{true};
  bool have_health_{false}, healthy_{false}, have_cloud_{false}, navigation_ready_{false};
  QString last_navigation_pause_reason_;
  bool have_navigation_goal_id_{false};
  std::array<std::uint8_t, 16> active_navigation_goal_id_{};
  builtin_interfaces::msg::Time active_navigation_goal_stamp_{};
  bool have_planner_status_{false};
  builtin_interfaces::msg::Time latest_planner_status_stamp_{};
  std::uint8_t latest_planner_status_{0};
  bool have_navigation_status_{false};
  builtin_interfaces::msg::Time latest_navigation_status_stamp_{};
  std::uint8_t latest_navigation_status_{0};
  std::string mapped_public_goal_id_, mapped_execution_goal_id_, active_execution_goal_id_;
  std::string local_wait_status_, last_teb_diagnostic_;
  std::uint64_t point_count_{0};
  Clock::time_point health_received_, cloud_received_;
  Clock::time_point imu_received_, odometry_received_;
  int64_t imu_stamp_{0}, odometry_stamp_{0};
  std::string recovery_state_;
};

}  // namespace bringup

PLUGINLIB_EXPORT_CLASS(bringup::NavigationStatusPanel, rviz_common::Panel)

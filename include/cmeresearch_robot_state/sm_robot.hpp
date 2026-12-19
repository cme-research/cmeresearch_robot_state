// Copyright 2026 CME Research
// SPDX-License-Identifier: GPL-3.0-only

#ifndef CMERESEARCH_ROBOT_STATE__SM_ROBOT_HPP_
#define CMERESEARCH_ROBOT_STATE__SM_ROBOT_HPP_

#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <smacc2/smacc.hpp>
#include <boost/mpl/list.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <cmeresearch_msgs/msg/robot_state.hpp>

#include "cmeresearch_robot_state/standstill.hpp"

// NOTE: the e-stop implemented here is a SOFTWARE stop. It supplements, and
// never replaces, a hardware emergency stop and is not a safety function in
// the sense of EN ISO 13849. It relies on the drivers honouring /robot_state
// and /hardware/e_stop (and stopping on heartbeat loss).

namespace cmeresearch_robot_state
{

using RobotState = cmeresearch_msgs::msg::RobotState;

// Period of the /robot_state + /hardware/e_stop heartbeat. Drivers stop when
// they hear nothing for 1 s (shared e-stop contract), so keep this well below.
static constexpr std::chrono::milliseconds HEARTBEAT_PERIOD{200};

// EVENTS
struct EvStateFinished : sc::event<EvStateFinished> {};
struct EvMissionStart : sc::event<EvMissionStart> {};
struct EvEmergencyStop : sc::event<EvEmergencyStop> {};
struct EvReset : sc::event<EvReset> {};

// STATES
struct StateInitializing;
struct StateIdle;
struct StateMoving;
struct StateEmergencyStop;

static const std::vector<std::string> DEFAULT_DRIVER_STATE_TOPICS = {
  "/cmexa_base/front_left/state",
  "/cmexa_base/front_right/state",
  "/cmexa_base/rear_left/state",
  "/cmexa_base/rear_right/state",
};

// Returns the second-to-last `/`-separated segment of `topic`.
// For "/cmexa_base/front_left/state" → "front_left". Used to populate
// RobotState.driver_names with the wheel identifier instead of the trailing
// "/state" leaf, which is what consumers (e.g. the webapp's robot-state
// panel) actually need to label each driver row.
inline std::string wheel_name_from_topic(const std::string & topic)
{
  std::vector<std::string> segments;
  std::stringstream ss(topic);
  std::string seg;
  while (std::getline(ss, seg, '/')) {
    if (!seg.empty()) {
      segments.push_back(seg);
    }
  }
  if (segments.size() >= 2) {
    return segments[segments.size() - 2];
  }
  return topic;
}

// STATE MACHINE
struct SmRobot : public smacc2::SmaccStateMachineBase<SmRobot, StateInitializing>
{
  using SmaccStateMachineBase::SmaccStateMachineBase;

  rclcpp::Publisher<cmeresearch_msgs::msg::RobotState>::SharedPtr state_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> driver_subs_;
  std::map<std::string, std::string> driver_states_;
  std::vector<std::string> driver_topics_;
  rclcpp::TimerBase::SharedPtr init_timeout_timer_;
  bool initialization_complete_ = false;
  double init_timeout_sec_ = 30.0;

  // E-stop lock, heartbeat and stand-still gating.
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr e_stop_pub_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr e_stop_trigger_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr e_stop_reset_srv_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_to_pose_client_;
  rclcpp_action::Client<nav2_msgs::action::NavigateThroughPoses>::SharedPtr
    nav_through_poses_client_;
  double standstill_velocity_ = 0.05;
  double standstill_max_age_ = 0.5;
  bool cancel_nav_goals_ = true;

  // Guards current_state_, driver_states_ and the joint_states snapshot: the
  // ROS callbacks run in the spinner thread, state entry/exit in the SMACC
  // scheduler thread.
  std::mutex mutex_;
  std::string current_state_;
  bool joint_states_received_ = false;
  std::vector<std::string> joint_names_;
  std::vector<double> joint_velocities_;
  std::chrono::steady_clock::time_point joint_states_stamp_;

  void onInitialize() override
  {
    RCLCPP_INFO(getLogger(), "SmRobot: Initializing...");

    auto node = getNode();
    declareEstopParameters();
    // `driver_topics` lets sim / dev workspaces override the 4 hardware stepper
    // driver state topics — pass `[]` to skip readiness gating entirely so the
    // state machine reaches Idle and publishes RobotState even when no
    // tinkerforge drivers are around (e.g. in Webots sim).
    driver_topics_ = node->declare_parameter<std::vector<std::string>>(
      "driver_topics", DEFAULT_DRIVER_STATE_TOPICS);
    // `init_timeout_sec` is the hard cap on how long we wait for all
    // configured drivers to report `initialized`/`idle` before forcing a
    // transition to Idle anyway. Set to 0 to disable the timeout.
    init_timeout_sec_ = node->declare_parameter<double>("init_timeout_sec", 30.0);

    state_pub_ = node->create_publisher<cmeresearch_msgs::msg::RobotState>(
      "/robot_state", rclcpp::QoS(1).transient_local());

    cmd_sub_ = node->create_subscription<std_msgs::msg::String>(
      "/robot_cmd", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        RCLCPP_INFO(getLogger(), "Received command: %s", msg->data.c_str());
        if (msg->data == "start_mission") {
          this->postEvent<EvMissionStart>();
        } else if (msg->data == "emergency_stop") {
          requestEmergencyStop("/robot_cmd");
        } else if (msg->data == "reset") {
          std::string reason;
          if (!requestReset(reason)) {
            RCLCPP_WARN(getLogger(), "Reset via /robot_cmd refused: %s", reason.c_str());
          }
        }
      });

    setupEstopInterfaces();

    const rclcpp::QoS driver_qos = rclcpp::QoS(1).transient_local();
    for (const auto & topic : driver_topics_) {
      driver_states_[topic] = "";
      auto sub = node->create_subscription<std_msgs::msg::String>(
        topic, driver_qos,
        [this, topic](const std_msgs::msg::String::SharedPtr msg) {
          std::string prev;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            prev = driver_states_[topic];
            driver_states_[topic] = msg->data;
          }
          RCLCPP_INFO(getLogger(), "Driver [%s]: %s", topic.c_str(), msg->data.c_str());
          const bool became_low_voltage = msg->data == RobotState::DRIVER_LOW_VOLTAGE &&
          prev != RobotState::DRIVER_LOW_VOLTAGE;
          const bool lost_after_init = msg->data == RobotState::DRIVER_DISCONNECTED &&
          prev != RobotState::DRIVER_DISCONNECTED && initialization_complete_;
          if (became_low_voltage) {
            RCLCPP_ERROR(getLogger(), "Low voltage on [%s] — triggering emergency stop",
              topic.c_str());
            requestEmergencyStop("driver " + topic);
          } else if (lost_after_init) {
            // A wheel driver lost its bricklet / brickd after it was ready:
            // the robot can no longer be controlled reliably. The driver itself
            // already reports 0 velocity; stop the robot until an operator
            // resets (which waits for the driver to be ready again).
            RCLCPP_ERROR(getLogger(), "Driver [%s] disconnected — triggering emergency stop",
              topic.c_str());
            requestEmergencyStop("driver " + topic);
          } else {
            checkDriversAndPost();
          }
        });
      driver_subs_.push_back(sub);
    }

    // First-time entry into the Initializing state on bringup.
    beginInitialization();
  }

  // Arm (or re-arm) the init timeout backstop. Idempotent — cancels any
  // previously running timer first so a reset->Initializing re-entry gets
  // a fresh `init_timeout_sec_` window rather than firing immediately on
  // the stale handle.
  void armInitTimeout()
  {
    init_timeout_timer_.reset();
    if (init_timeout_sec_ <= 0.0) {
      return;
    }
    const auto period =
      std::chrono::milliseconds(static_cast<int64_t>(init_timeout_sec_ * 1000.0));
    init_timeout_timer_ = getNode()->create_wall_timer(
      period,
      [this]() {
        if (initialization_complete_ || inEmergencyStop()) {
          init_timeout_timer_.reset();
          return;
        }
        // The backstop only forgives drivers that never reported anything
        // (e.g. sim / test setups without stepper drivers). A driver that
        // explicitly reports a non-ready state (connecting, disconnected,
        // error, low_voltage) keeps the robot in Initializing — otherwise an
        // emergency stop caused by a lost driver would be undone 30 s after a
        // reset with the wheel still dead. It leaves as soon as that driver
        // reports `initialized`/`idle` again (checkDriversAndPost).
        const auto driver_states = driverStatesSnapshot();
        bool reported_not_ready = false;
        for (const auto & kv : driver_states) {
          if (!kv.second.empty() && kv.second != RobotState::DRIVER_INITIALIZED &&
          kv.second != RobotState::DRIVER_IDLE)
          {
            reported_not_ready = true;
          }
        }
        RCLCPP_WARN(getLogger(),
          "Init timeout (%.1fs) reached before all drivers reported ready — %s. "
          "Driver states:", init_timeout_sec_,
          reported_not_ready ? "staying in initializing (a driver reports a fault)" :
          "forcing transition to idle");
        for (const auto & kv : driver_states) {
          RCLCPP_WARN(getLogger(), "  %s = '%s'",
            kv.first.c_str(),
            kv.second.empty() ? "<no message>" : kv.second.c_str());
        }
        init_timeout_timer_.reset();
        if (reported_not_ready) {
          return;
        }
        initialization_complete_ = true;
        this->postEvent<EvStateFinished>();
        init_timeout_timer_.reset();
      });
  }

  // Reset the readiness latch, arm the timer, and immediately try to
  // transition out. Called both from `onInitialize` (first entry) and
  // from `StateInitializing::onEntry` (every entry, also after a reset).
  void beginInitialization()
  {
    initialization_complete_ = false;
    armInitTimeout();
    checkDriversAndPost();
  }

  std::map<std::string, std::string> driverStatesSnapshot()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return driver_states_;
  }

  void checkDriversAndPost()
  {
    // An e-stop entered while still initializing ends the initialization;
    // the next one starts with the reset.
    if (initialization_complete_ || inEmergencyStop()) {
      return;
    }
    if (driver_topics_.empty()) {
      RCLCPP_INFO(getLogger(), "No driver topics configured, transitioning to idle");
      initialization_complete_ = true;
      this->postEvent<EvStateFinished>();
      return;
    }
    for (const auto & kv : driverStatesSnapshot()) {
      if (kv.second == RobotState::DRIVER_ERROR) {
        RCLCPP_ERROR(getLogger(), "Driver error on [%s], staying in initializing",
            kv.first.c_str());
        publishState(RobotState::STATE_DRIVER_ERROR);
        return;
      }
      if (kv.second != RobotState::DRIVER_INITIALIZED &&
        kv.second != RobotState::DRIVER_IDLE)
      {
        return;
      }
    }
    RCLCPP_INFO(getLogger(), "All drivers ready, transitioning to idle");
    initialization_complete_ = true;
    this->postEvent<EvStateFinished>();
  }

  // ---- E-stop lock, heartbeat, stand-still gating (software stop) ----

  void declareEstopParameters()
  {
    auto node = getNode();
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description =
      "A wheel joint (name ending in _wheel_joint) counts as standing still below this "
      "|velocity| in rad/s; an e-stop reset is refused otherwise.";
    standstill_velocity_ = node->declare_parameter<double>("standstill_velocity", 0.05, desc);
    desc.description =
      "Maximum age in s (receive time) of the latest /joint_states message for the "
      "stand-still check; older data refuses an e-stop reset.";
    standstill_max_age_ = node->declare_parameter<double>("standstill_max_age", 0.5, desc);
    desc.description =
      "Cancel all goals of /navigate_to_pose and /navigate_through_poses when entering "
      "the emergency stop.";
    cancel_nav_goals_ = node->declare_parameter<bool>("cancel_nav_goals", true, desc);
  }

  void setupEstopInterfaces()
  {
    auto node = getNode();
    using std_srvs::srv::Trigger;
    using sensor_msgs::msg::JointState;

    e_stop_pub_ = node->create_publisher<std_msgs::msg::Bool>(
      "/hardware/e_stop", rclcpp::QoS(1).reliable().transient_local());

    joint_states_sub_ = node->create_subscription<JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      [this](JointState::ConstSharedPtr msg) {
        // Other publishers (e.g. arm or caster joints) may share the topic;
        // only messages with wheel joints feed the stand-still check.
        if (!has_wheel_joint(msg->name)) {
          return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        joint_states_received_ = true;
        joint_names_ = msg->name;
        joint_velocities_ = msg->velocity;
        joint_states_stamp_ = std::chrono::steady_clock::now();
      });

    e_stop_trigger_srv_ = node->create_service<Trigger>(
      "/hardware/e_stop_trigger",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res) {
        requestEmergencyStop("/hardware/e_stop_trigger");
        res->success = true;
        res->message = "emergency stop active";
      });

    e_stop_reset_srv_ = node->create_service<Trigger>(
      "/hardware/e_stop_reset",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res) {
        std::string reason;
        res->success = requestReset(reason);
        res->message = res->success ? "emergency stop reset" : reason;
        if (!res->success) {
          RCLCPP_WARN(getLogger(), "Reset via /hardware/e_stop_reset refused: %s",
            reason.c_str());
        }
      });

    if (cancel_nav_goals_) {
      nav_to_pose_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
        node, "/navigate_to_pose");
      nav_through_poses_client_ =
        rclcpp_action::create_client<nav2_msgs::action::NavigateThroughPoses>(
        node, "/navigate_through_poses");
    }

    heartbeat_timer_ = node->create_wall_timer(HEARTBEAT_PERIOD, [this]() {heartbeat();});
  }

  // Enter the emergency stop from any state. The state is published right
  // away (before SMACC processes the event) so drivers and twist_mux lock
  // without waiting for the scheduler.
  void requestEmergencyStop(const std::string & source)
  {
    RCLCPP_ERROR(getLogger(), "Emergency stop requested by %s", source.c_str());
    publishState(RobotState::STATE_EMERGENCY_STOP);
    this->postEvent<EvEmergencyStop>();
  }

  // Leave the emergency stop; refused (false + reason) unless the robot is in
  // the emergency stop and standing still.
  bool requestReset(std::string & reason)
  {
    if (!inEmergencyStop()) {
      reason = "not in emergency stop";
      return false;
    }
    const auto still = standstill();
    if (!still.standing_still) {
      reason = "robot is not standing still: " + still.reason;
      return false;
    }
    RCLCPP_WARN(getLogger(), "Emergency stop reset accepted");
    this->postEvent<EvReset>();
    return true;
  }

  bool inEmergencyStop()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_state_ == RobotState::STATE_EMERGENCY_STOP;
  }

  StandstillResult standstill()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - joint_states_stamp_).count();
    return check_standstill(
      joint_states_received_, joint_names_, joint_velocities_, age,
      standstill_velocity_, standstill_max_age_);
  }

  template<typename ClientT>
  void cancelAllGoals(const ClientT & client, const std::string & name)
  {
    if (!client) {
      return;
    }
    if (!client->action_server_is_ready()) {
      RCLCPP_DEBUG(getLogger(), "No %s action server, nothing to cancel", name.c_str());
      return;
    }
    try {
      client->async_cancel_all_goals(
        [this, name](auto response) {
          RCLCPP_INFO(getLogger(), "%s: %zu goal(s) cancelling after emergency stop",
            name.c_str(), response ? response->goals_canceling.size() : 0u);
        });
      RCLCPP_WARN(getLogger(), "Emergency stop: cancelling all %s goals", name.c_str());
    } catch (const std::exception & e) {
      RCLCPP_WARN(getLogger(), "Could not cancel %s goals: %s", name.c_str(), e.what());
    }
  }

  // The old Nav2 goal must not resume after a reset: cancel everything.
  void cancelNavGoals()
  {
    if (!cancel_nav_goals_) {
      return;
    }
    cancelAllGoals(nav_to_pose_client_, "/navigate_to_pose");
    cancelAllGoals(nav_through_poses_client_, "/navigate_through_poses");
  }

  // Publish `state_name` as the new current state on /robot_state and
  // /hardware/e_stop. Entering the emergency stop cancels the Nav2 goals.
  void publishState(const std::string & state_name)
  {
    bool entered_estop = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      entered_estop = state_name == RobotState::STATE_EMERGENCY_STOP &&
        current_state_ != RobotState::STATE_EMERGENCY_STOP;
      current_state_ = state_name;
      publishCurrentLocked();
    }
    RCLCPP_INFO(getLogger(), "State -> %s", state_name.c_str());
    if (entered_estop) {
      cancelNavGoals();
    }
  }

  // Heartbeat: republish the current state (header.stamp = now) so drivers
  // can detect a dead state machine.
  void heartbeat()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    publishCurrentLocked();
  }

  // Caller holds mutex_ (keeps state transitions and heartbeats in order).
  void publishCurrentLocked()
  {
    if (!state_pub_ || current_state_.empty()) {
      return;
    }
    cmeresearch_msgs::msg::RobotState msg;
    msg.header.stamp = getNode()->get_clock()->now();
    msg.header.frame_id = "robot";
    msg.state = current_state_;
    for (const auto & topic : driver_topics_) {
      msg.driver_names.push_back(wheel_name_from_topic(topic));
      const auto it = driver_states_.find(topic);
      msg.driver_states.push_back(it != driver_states_.end() ? it->second : "unknown");
    }
    state_pub_->publish(msg);
    if (e_stop_pub_) {
      std_msgs::msg::Bool e_stop;
      e_stop.data = current_state_ == RobotState::STATE_EMERGENCY_STOP;
      e_stop_pub_->publish(e_stop);
    }
  }
};

// INITIALIZING STATE
struct StateInitializing : public smacc2::SmaccState<StateInitializing, SmRobot>
{
  using SmaccState::SmaccState;

  void onEntry()
  {
    RCLCPP_INFO(getLogger(), "Entering Initializing State — waiting for all 4 drivers");
    auto & sm = dynamic_cast<SmRobot &>(this->getStateMachine());
    sm.publishState(RobotState::STATE_INITIALIZING);
    // Re-arm the timeout backstop and reset the readiness latch on every
    // entry. Without this the Initializing state is one-shot — on a
    // reset->Initializing re-entry, `initialization_complete_` stays
    // `true`, `checkDriversAndPost` returns immediately, and no
    // EvStateFinished ever fires (test_04_reset_from_emergency_stop).
    // Only after publishState: before it the current state is still
    // emergency_stop, checkDriversAndPost ignores ready drivers then, and
    // the robot would wait for the init timeout instead of going idle.
    sm.beginInitialization();
  }

  void onExit()
  {
    RCLCPP_INFO(getLogger(), "Exiting Initializing State");
  }

  // The e-stop is always allowed, also while waiting for the drivers.
  typedef boost::mpl::list<
      smacc2::Transition<EvStateFinished, StateIdle>,
      smacc2::Transition<EvEmergencyStop, StateEmergencyStop>
  > reactions;

  static void staticConfigure() {}
  void runtimeConfigure() {}
};

// IDLE STATE
struct StateIdle : public smacc2::SmaccState<StateIdle, SmRobot>
{
  using SmaccState::SmaccState;

  void onEntry()
  {
    RCLCPP_INFO(getLogger(), "Entering Idle State");
    dynamic_cast<SmRobot &>(this->getStateMachine()).publishState(RobotState::STATE_IDLE);
  }

  void onExit()
  {
    RCLCPP_INFO(getLogger(), "Exiting Idle State");
  }

  typedef boost::mpl::list<
      smacc2::Transition<EvMissionStart, StateMoving>,
      smacc2::Transition<EvEmergencyStop, StateEmergencyStop>
  > reactions;

  static void staticConfigure() {}
  void runtimeConfigure() {}
};

// MOVING STATE
struct StateMoving : public smacc2::SmaccState<StateMoving, SmRobot>
{
  using SmaccState::SmaccState;

  void onEntry()
  {
    RCLCPP_INFO(getLogger(), "Entering Moving State");
    dynamic_cast<SmRobot &>(this->getStateMachine()).publishState(RobotState::STATE_MOVING);
  }

  void onExit()
  {
    RCLCPP_INFO(getLogger(), "Exiting Moving State");
  }

  typedef boost::mpl::list<
      smacc2::Transition<EvStateFinished, StateIdle>,
      smacc2::Transition<EvEmergencyStop, StateEmergencyStop>
  > reactions;

  static void staticConfigure() {}
  void runtimeConfigure() {}
};

// EMERGENCY STOP STATE
struct StateEmergencyStop : public smacc2::SmaccState<StateEmergencyStop, SmRobot>
{
  using SmaccState::SmaccState;

  void onEntry()
  {
    RCLCPP_ERROR(getLogger(), "EMERGENCY STOP");
    dynamic_cast<SmRobot &>(this->getStateMachine()).publishState(RobotState::STATE_EMERGENCY_STOP);
  }

  void onExit()
  {
    RCLCPP_INFO(getLogger(), "Exiting Emergency Stop State");
  }

  typedef boost::mpl::list<
      smacc2::Transition<EvReset, StateInitializing>
  > reactions;

  static void staticConfigure() {}
  void runtimeConfigure() {}
};

}  // namespace cmeresearch_robot_state

#endif  // CMERESEARCH_ROBOT_STATE__SM_ROBOT_HPP_

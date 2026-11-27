#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "gateway/gateway_fsm_core.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "px4_msgs/msg/battery_status.hpp"
#include "px4_msgs/msg/failsafe_flags.hpp"
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_land_detected.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"
#include "px4_msgs/srv/vehicle_command.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;
using gateway::BatterySample;
using gateway::Config;
using gateway::GatewayFsmCore;
using gateway::LandDetectedSample;
using gateway::LocalPosSample;
using gateway::PoseTarget;
using gateway::Px4CommandRequest;
using gateway::Result;
using gateway::Snapshot;
using gateway::State;
using gateway::StatusSample;
using gateway::TickOutput;

class Gateway : public rclcpp::Node {
 public:
  Gateway() : Node("gateway"), start_steady_(SteadyClock::now()) {
    // R1-R8 existing parameters
    declare_parameter<std::string>("mode", "preview");
    declare_parameter<double>("fence_xy", 10.0);
    declare_parameter<double>("z_min", -10.0);
    declare_parameter<double>("z_max", 0.0);
    declare_parameter<double>("max_speed", 2.0);
    declare_parameter<double>("max_jump", 5.0);
    declare_parameter<int>("ttl_ms", 500);
    declare_parameter<int>("cmd_timeout_ms", 1000);
    declare_parameter<int>("feedback_timeout_ms", 1000);
    declare_parameter<int>("battery_timeout_ms", 3000);
    declare_parameter<double>("battery_min", 0.20);

    // Unified FSM, Takeoff, Landing, and Bounded Retry configurable parameters
    declare_parameter<int>("prestream_duration_ms", 1200);
    declare_parameter<int>("offboard_wait_timeout_ms", 5000);
    declare_parameter<int>("arm_wait_timeout_ms", 5000);
    declare_parameter<double>("takeoff_height_m", 2.5);
    declare_parameter<double>("takeoff_speed_mps", 0.8);
    declare_parameter<double>("takeoff_alt_tol_m", 0.20);
    declare_parameter<double>("takeoff_xy_tol_m", 0.35);
    declare_parameter<double>("takeoff_vel_tol_mps", 0.20);
    declare_parameter<int>("takeoff_stable_ms", 600);
    declare_parameter<int>("takeoff_timeout_ms", 20000);
    declare_parameter<int>("land_handoff_timeout_ms", 5000);
    declare_parameter<int>("land_complete_timeout_ms", 30000);
    declare_parameter<int>("cmd_retry_interval_ms", 800);
    declare_parameter<int>("cmd_max_retries", 3);
    declare_parameter<bool>("require_land_detected", false);
    declare_parameter<int>("land_detected_timeout_ms", 2000);
    declare_parameter<double>("ground_vel_tol_mps", 0.50);
    declare_parameter<int>("target_system", 1);
    declare_parameter<int>("target_component", 1);
    declare_parameter<int>("source_system", 1);
    declare_parameter<int>("source_component", 1);

    sync_config_from_params();

    // Dynamic parameter validation (blocks leaving Live while airborne)
    param_cb_handle_ = add_on_set_parameters_callback(
        std::bind(&Gateway::on_set_parameters, this, std::placeholders::_1));

    // Upstream position target subscription
    cmd_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/gateway/cmd", 10,
        std::bind(&Gateway::cmd_callback, this, std::placeholders::_1));

    // PX4 feedback subscriptions
    pos_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        "/fmu/out/vehicle_local_position", rclcpp::SensorDataQoS(),
        std::bind(&Gateway::pos_callback, this, std::placeholders::_1));
    status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status", rclcpp::SensorDataQoS(),
        std::bind(&Gateway::status_callback, this, std::placeholders::_1));
    flags_sub_ = create_subscription<px4_msgs::msg::FailsafeFlags>(
        "/fmu/out/failsafe_flags", rclcpp::SensorDataQoS(),
        std::bind(&Gateway::flags_callback, this, std::placeholders::_1));
    battery_sub_ = create_subscription<px4_msgs::msg::BatteryStatus>(
        "/fmu/out/battery_status", rclcpp::SensorDataQoS(),
        std::bind(&Gateway::battery_callback, this, std::placeholders::_1));
    land_sub_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
        "/fmu/out/vehicle_land_detected", rclcpp::SensorDataQoS(),
        std::bind(&Gateway::land_callback, this, std::placeholders::_1));

    // PX4 Offboard control publishers
    mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
        "/fmu/in/offboard_control_mode", 10);
    sp_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
        "/fmu/in/trajectory_setpoint", 10);

    // PX4 VehicleCommand Service client (internal whitelist-gated exit only; NO raw passthrough)
    cmd_client_ = create_client<px4_msgs::srv::VehicleCommand>("/fmu/vehicle_command");

    // Upstream business intent services (Trigger)
    srv_takeoff_ = create_service<std_srvs::srv::Trigger>(
        "/gateway/request_takeoff",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          const State prev = core_.state();
          const Result r = core_.request_takeoff(steady_now_ms());
          log_state_change_if_any(prev);
          res->success = r.ok;
          res->message = r.ok ? r.reason : (r.rule + ": " + r.reason);
        });

    srv_enable_mission_ = create_service<std_srvs::srv::Trigger>(
        "/gateway/enable_mission",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          const Result r = core_.enable_mission(steady_now_ms());
          res->success = r.ok;
          res->message = r.ok ? r.reason : (r.rule + ": " + r.reason);
        });

    srv_disable_mission_ = create_service<std_srvs::srv::Trigger>(
        "/gateway/disable_mission",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          const State prev = core_.state();
          const Result r = core_.disable_mission(steady_now_ms());
          log_state_change_if_any(prev);
          res->success = r.ok;
          res->message = r.ok ? r.reason : (r.rule + ": " + r.reason);
        });

    srv_land_ = create_service<std_srvs::srv::Trigger>(
        "/gateway/request_land",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          const State prev = core_.state();
          const Result r = core_.request_land(steady_now_ms());
          log_state_change_if_any(prev);
          res->success = r.ok;
          res->message = r.ok ? r.reason : (r.rule + ": " + r.reason);
        });

    srv_reset_ = create_service<std_srvs::srv::Trigger>(
        "/gateway/reset",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          const State prev = core_.state();
          const Result r = core_.request_reset(steady_now_ms());
          log_state_change_if_any(prev);
          res->success = r.ok;
          res->message = r.ok ? r.reason : (r.rule + ": " + r.reason);
        });

    // Main 50 ms / 20 Hz timer
    last_tick_ms_ = steady_now_ms();
    timer_ = create_wall_timer(50ms, std::bind(&Gateway::timer_callback, this));
  }

 private:
  using SteadyClock = std::chrono::steady_clock;

  int64_t steady_now_ms() const {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               SteadyClock::now() - start_steady_)
        .count();
  }

  void sync_config_from_params() {
    Config cfg = core_.config();
    cfg.mode = get_parameter("mode").as_string();
    cfg.fence_xy = get_parameter("fence_xy").as_double();
    cfg.z_min = get_parameter("z_min").as_double();
    cfg.z_max = get_parameter("z_max").as_double();
    cfg.max_speed = get_parameter("max_speed").as_double();
    cfg.max_jump = get_parameter("max_jump").as_double();
    cfg.ttl_ms = get_parameter("ttl_ms").as_int();
    cfg.cmd_timeout_ms = get_parameter("cmd_timeout_ms").as_int();
    cfg.feedback_timeout_ms = get_parameter("feedback_timeout_ms").as_int();
    cfg.battery_timeout_ms = get_parameter("battery_timeout_ms").as_int();
    cfg.battery_min = get_parameter("battery_min").as_double();

    cfg.prestream_duration_ms = get_parameter("prestream_duration_ms").as_int();
    cfg.offboard_wait_timeout_ms = get_parameter("offboard_wait_timeout_ms").as_int();
    cfg.arm_wait_timeout_ms = get_parameter("arm_wait_timeout_ms").as_int();
    cfg.takeoff_height_m = get_parameter("takeoff_height_m").as_double();
    cfg.takeoff_speed_mps = get_parameter("takeoff_speed_mps").as_double();
    cfg.takeoff_alt_tol_m = get_parameter("takeoff_alt_tol_m").as_double();
    cfg.takeoff_xy_tol_m = get_parameter("takeoff_xy_tol_m").as_double();
    cfg.takeoff_vel_tol_mps = get_parameter("takeoff_vel_tol_mps").as_double();
    cfg.takeoff_stable_ms = get_parameter("takeoff_stable_ms").as_int();
    cfg.takeoff_timeout_ms = get_parameter("takeoff_timeout_ms").as_int();
    cfg.land_handoff_timeout_ms = get_parameter("land_handoff_timeout_ms").as_int();
    cfg.land_complete_timeout_ms = get_parameter("land_complete_timeout_ms").as_int();
    cfg.cmd_retry_interval_ms = get_parameter("cmd_retry_interval_ms").as_int();
    cfg.cmd_max_retries = static_cast<int>(get_parameter("cmd_max_retries").as_int());
    cfg.require_land_detected = get_parameter("require_land_detected").as_bool();
    cfg.land_detected_timeout_ms = get_parameter("land_detected_timeout_ms").as_int();
    cfg.ground_vel_tol_mps = get_parameter("ground_vel_tol_mps").as_double();
    cfg.target_system = static_cast<uint8_t>(get_parameter("target_system").as_int());
    cfg.target_component = static_cast<uint8_t>(get_parameter("target_component").as_int());
    cfg.source_system = static_cast<uint8_t>(get_parameter("source_system").as_int());
    cfg.source_component = static_cast<uint8_t>(get_parameter("source_component").as_int());
    core_.set_config(cfg);
  }

  rcl_interfaces::msg::SetParametersResult on_set_parameters(
      const std::vector<rclcpp::Parameter> &params) {
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;

    Config next_cfg = core_.config();
    const int64_t now_ms = steady_now_ms();
    for (const auto &p : params) {
      const std::string &name = p.get_name();
      if (name == "mode") {
        const State prev = core_.state();
        const Result r = core_.update_mode(p.as_string(), now_ms);
        log_state_change_if_any(prev);
        if (!r.ok) {
          res.successful = false;
          res.reason = r.reason;
          RCLCPP_WARN(get_logger(), "mode change rejected: %s", r.reason.c_str());
          return res;
        }
        next_cfg.mode = p.as_string();
      } else if (name == "fence_xy") {
        next_cfg.fence_xy = p.as_double();
      } else if (name == "z_min") {
        next_cfg.z_min = p.as_double();
      } else if (name == "z_max") {
        next_cfg.z_max = p.as_double();
      } else if (name == "max_speed") {
        next_cfg.max_speed = p.as_double();
      } else if (name == "max_jump") {
        next_cfg.max_jump = p.as_double();
      } else if (name == "ttl_ms") {
        next_cfg.ttl_ms = p.as_int();
      } else if (name == "cmd_timeout_ms") {
        next_cfg.cmd_timeout_ms = p.as_int();
      } else if (name == "feedback_timeout_ms") {
        next_cfg.feedback_timeout_ms = p.as_int();
      } else if (name == "battery_timeout_ms") {
        next_cfg.battery_timeout_ms = p.as_int();
      } else if (name == "battery_min") {
        next_cfg.battery_min = p.as_double();
      } else if (name == "prestream_duration_ms") {
        next_cfg.prestream_duration_ms = p.as_int();
      } else if (name == "offboard_wait_timeout_ms") {
        next_cfg.offboard_wait_timeout_ms = p.as_int();
      } else if (name == "arm_wait_timeout_ms") {
        next_cfg.arm_wait_timeout_ms = p.as_int();
      } else if (name == "takeoff_height_m") {
        next_cfg.takeoff_height_m = p.as_double();
      } else if (name == "takeoff_speed_mps") {
        next_cfg.takeoff_speed_mps = p.as_double();
      } else if (name == "takeoff_alt_tol_m") {
        next_cfg.takeoff_alt_tol_m = p.as_double();
      } else if (name == "takeoff_xy_tol_m") {
        next_cfg.takeoff_xy_tol_m = p.as_double();
      } else if (name == "takeoff_vel_tol_mps") {
        next_cfg.takeoff_vel_tol_mps = p.as_double();
      } else if (name == "takeoff_stable_ms") {
        next_cfg.takeoff_stable_ms = p.as_int();
      } else if (name == "takeoff_timeout_ms") {
        next_cfg.takeoff_timeout_ms = p.as_int();
      } else if (name == "land_handoff_timeout_ms") {
        next_cfg.land_handoff_timeout_ms = p.as_int();
      } else if (name == "land_complete_timeout_ms") {
        next_cfg.land_complete_timeout_ms = p.as_int();
      } else if (name == "cmd_retry_interval_ms") {
        next_cfg.cmd_retry_interval_ms = p.as_int();
      } else if (name == "cmd_max_retries") {
        next_cfg.cmd_max_retries = static_cast<int>(p.as_int());
      } else if (name == "require_land_detected") {
        next_cfg.require_land_detected = p.as_bool();
      } else if (name == "land_detected_timeout_ms") {
        next_cfg.land_detected_timeout_ms = p.as_int();
      } else if (name == "ground_vel_tol_mps") {
        next_cfg.ground_vel_tol_mps = p.as_double();
      } else if (name == "target_system") {
        next_cfg.target_system = static_cast<uint8_t>(p.as_int());
      } else if (name == "target_component") {
        next_cfg.target_component = static_cast<uint8_t>(p.as_int());
      } else if (name == "source_system") {
        next_cfg.source_system = static_cast<uint8_t>(p.as_int());
      } else if (name == "source_component") {
        next_cfg.source_component = static_cast<uint8_t>(p.as_int());
      }
    }
    core_.set_config(next_cfg);
    return res;
  }

  void log_state_change_if_any(State prev) {
    const State cur = core_.state();
    if (cur != prev) {
      RCLCPP_WARN(get_logger(), "state %s -> %s: %s",
                  GatewayFsmCore::state_name(prev),
                  GatewayFsmCore::state_name(cur),
                  core_.last_transition_reason().c_str());
    }
  }

  // Preserved JSON log format for upstream position targets
  void log_json(const char *event, const std::string &mode, const std::string &rule,
                const std::string &reason, const geometry_msgs::msg::PoseStamped &m) {
    char buf[384];
    std::snprintf(
        buf, sizeof(buf),
        "{\"t\":%.3f,\"event\":\"%s\",\"mode\":\"%s\",\"rule\":\"%s\",\"reason\":\"%s\","
        "\"x\":%.2f,\"y\":%.2f,\"z\":%.2f}",
        this->now().seconds(), event, mode.c_str(), rule.c_str(), reason.c_str(),
        m.pose.position.x, m.pose.position.y, m.pose.position.z);
    if (std::string(event) == "reject") {
      RCLCPP_WARN(get_logger(), "%s", buf);
    } else {
      RCLCPP_INFO(get_logger(), "%s", buf);
    }
  }

  void dispatch_px4_command(const Px4CommandRequest &req) {
    if (!cmd_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "vehicle_command service not ready for op=%s seq=%llu",
                           GatewayFsmCore::op_name(req.op),
                           static_cast<unsigned long long>(req.seq_id));
      return;
    }

    auto srv_req = std::make_shared<px4_msgs::srv::VehicleCommand::Request>();
    px4_msgs::msg::VehicleCommand msg{};
    msg.timestamp = get_clock()->now().nanoseconds() / 1000;
    msg.command = req.command;
    msg.param1 = req.param1;
    msg.param2 = req.param2;
    msg.param3 = req.param3;
    msg.param4 = req.param4;
    msg.param5 = req.param5;
    msg.param6 = req.param6;
    msg.param7 = req.param7;
    msg.target_system = req.target_system;
    msg.target_component = req.target_component;
    msg.source_system = req.source_system;
    msg.source_component = req.source_component;
    msg.from_external = req.from_external;
    srv_req->request = msg;

    const uint64_t seq = req.seq_id;
    const uint32_t cmd = req.command;
    const char *op_str = GatewayFsmCore::op_name(req.op);

    RCLCPP_INFO(get_logger(),
                "{\"event\":\"vehicle_command_send\",\"seq\":%llu,\"op\":\"%s\",\"cmd\":%u}",
                static_cast<unsigned long long>(seq), op_str, static_cast<unsigned>(cmd));

    cmd_client_->async_send_request(
        srv_req,
        [this, seq, cmd, op_str](rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedFuture f) {
          const auto reply = f.get()->reply;
          const State prev = core_.state();
          const Result r = core_.on_command_reply(seq, cmd, reply.result, steady_now_ms());
          log_state_change_if_any(prev);
          RCLCPP_INFO(
              get_logger(),
              "{\"event\":\"vehicle_command_reply\",\"seq\":%llu,\"op\":\"%s\","
              "\"cmd\":%u,\"result\":%u,\"handled\":\"%s\"}",
              static_cast<unsigned long long>(seq), op_str,
              static_cast<unsigned>(cmd), static_cast<unsigned>(reply.result),
              r.reason.c_str());
        });
  }

  // ---------- Callbacks ----------
  void cmd_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    const State prev = core_.state();
    PoseTarget pt;
    pt.x = msg->pose.position.x;
    pt.y = msg->pose.position.y;
    pt.z = msg->pose.position.z;
    if (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0) {
      pt.stamp_ns = 0;
    } else {
      pt.stamp_ns = rclcpp::Time(msg->header.stamp, RCL_ROS_TIME).nanoseconds();
    }

    const std::string mode = core_.config().mode;
    const Result r = core_.on_position_target(pt, this->now().nanoseconds(), steady_now_ms());
    log_state_change_if_any(prev);

    if (!r.ok) {
      log_json("reject", mode, r.rule, r.reason, *msg);
      return;
    }
    if (GatewayFsmCore::is_live_mode(mode)) {
      log_json("accept", mode, "", r.reason, *msg);
    } else if (mode == "shadow") {
      log_json("shadow", mode, "", r.reason, *msg);
    } else {
      log_json("preview", mode, "", r.reason, *msg);
    }
  }

  void pos_callback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
    LocalPosSample s;
    s.valid = msg->xy_valid && msg->z_valid;
    s.x = msg->x;
    s.y = msg->y;
    s.z = msg->z;
    s.vx = msg->vx;
    s.vy = msg->vy;
    s.vz = msg->vz;
    s.heading = msg->heading;
    core_.on_local_position(s, steady_now_ms());
  }

  void status_callback(const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
    const State prev = core_.state();
    StatusSample s;
    s.nav_state = msg->nav_state;
    s.arming_state = msg->arming_state;
    s.failsafe = msg->failsafe;
    core_.on_vehicle_status(s, steady_now_ms());
    log_state_change_if_any(prev);
  }

  void flags_callback(const px4_msgs::msg::FailsafeFlags::SharedPtr msg) {
    const bool critical =
        msg->angular_velocity_invalid || msg->attitude_invalid ||
        msg->local_altitude_invalid || msg->local_position_invalid ||
        msg->local_velocity_invalid || msg->battery_unhealthy ||
        msg->battery_low_remaining_time || msg->geofence_breached ||
        msg->fd_critical_failure || msg->fd_motor_failure;
    core_.on_failsafe_flags(critical, steady_now_ms());
  }

  void battery_callback(const px4_msgs::msg::BatteryStatus::SharedPtr msg) {
    BatterySample s;
    s.connected = msg->connected;
    s.remaining = msg->remaining;
    core_.on_battery(s, steady_now_ms());
  }

  void land_callback(const px4_msgs::msg::VehicleLandDetected::SharedPtr msg) {
    LandDetectedSample s;
    s.ground_contact = msg->ground_contact;
    s.maybe_landed = msg->maybe_landed;
    s.landed = msg->landed;
    core_.on_land_detected(s, steady_now_ms());
  }

  void timer_callback() {
    const int64_t now_ms = steady_now_ms();
    const double dt_s = std::max(0.0, static_cast<double>(now_ms - last_tick_ms_) / 1000.0);
    last_tick_ms_ = now_ms;

    // 1 Hz 精简版结构化 JSON snapshot（只保留高价值核心状态字段，便于阅读与汇报）
    const Snapshot sn = core_.snapshot(now_ms);
    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "{\"event\":\"snapshot\",\"mode\":\"%s\",\"state\":\"%s\","
        "\"nav\":%u,\"armed\":%s,\"mission\":%s,\"cmd_op\":\"%s\","
        "\"fault\":\"%s\",\"action\":\"%s\",\"health\":\"%s\",\"reason\":\"%s\"}",
        sn.mode.c_str(),
        GatewayFsmCore::state_name(sn.state),
        static_cast<unsigned>(sn.actual_nav_state),
        sn.armed ? "true" : "false",
        sn.mission_enabled ? "true" : "false",
        GatewayFsmCore::op_name(sn.pending_cmd.op),
        GatewayFsmCore::fault_type_name(sn.fault_type),
        GatewayFsmCore::fault_action_name(sn.fault_action),
        sn.health_problem.c_str(),
        sn.transition_reason.c_str());

    const State prev = core_.state();
    const TickOutput out = core_.tick(now_ms, dt_s);
    log_state_change_if_any(prev);

    if (out.command_to_send.has_value()) {
      dispatch_px4_command(*out.command_to_send);
    }

    const uint64_t now_us = get_clock()->now().nanoseconds() / 1000;
    if (out.publish_heartbeat) {
      px4_msgs::msg::OffboardControlMode hb{};
      hb.timestamp = now_us;
      hb.position = true;
      mode_pub_->publish(hb);
    }
    if (out.publish_setpoint) {
      px4_msgs::msg::TrajectorySetpoint sp{};
      sp.timestamp = now_us;
      const float nan = std::nanf("");
      sp.position = {out.setpoint_pos.x, out.setpoint_pos.y, out.setpoint_pos.z};
      sp.velocity = {nan, nan, nan};
      sp.acceleration = {nan, nan, nan};
      sp.yaw = out.setpoint_yaw;
      sp.yawspeed = nan;
      sp_pub_->publish(sp);
    }
  }

  SteadyClock::time_point start_steady_;
  int64_t last_tick_ms_{0};
  GatewayFsmCore core_;

  OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr pos_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<px4_msgs::msg::FailsafeFlags>::SharedPtr flags_sub_;
  rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr battery_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_sub_;

  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr sp_pub_;
  rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedPtr cmd_client_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_takeoff_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_enable_mission_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_disable_mission_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_land_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_reset_;

  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Gateway>());
  rclcpp::shutdown();
  return 0;
}

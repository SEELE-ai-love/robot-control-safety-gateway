#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace gateway {

// PX4 v1.15 constants (mirrors px4_msgs definitions so core stays ROS-independent for unit testing)
namespace px4_const {
constexpr uint8_t ARMING_STATE_DISARMED = 1;
constexpr uint8_t ARMING_STATE_ARMED = 2;
constexpr uint8_t NAVIGATION_STATE_OFFBOARD = 14;
constexpr uint8_t NAVIGATION_STATE_AUTO_LAND = 18;

constexpr uint32_t VEHICLE_CMD_NAV_LAND = 21;
constexpr uint32_t VEHICLE_CMD_DO_SET_MODE = 176;
constexpr uint32_t VEHICLE_CMD_COMPONENT_ARM_DISARM = 400;

constexpr uint8_t VEHICLE_CMD_RESULT_ACCEPTED = 0;
}  // namespace px4_const

struct Vec3 {
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
};

struct Result {
  bool ok{false};
  std::string rule;
  std::string reason;
};

enum class State {
  IDLE,
  PRESTREAM,
  WAIT_ARM,
  TAKEOFF,
  HOLD,
  MISSION,
  LANDING,
  RELEASED,
  FAULT
};

enum class FaultType {
  NONE,
  OFFBOARD_REJECTED_OR_TIMEOUT,
  ARM_REJECTED_OR_TIMEOUT,
  TAKEOFF_TIMEOUT,
  FEEDBACK_OR_POSITION_INVALID,
  PX4_FAILSAFE,
  BATTERY_FAULT,
  LAND_CONFIRM_TIMEOUT
};

enum class FaultAction {
  NONE,
  STOP_OUTPUT_WAIT_RESET,
  HANDOFF_PX4_LAND,
  DEFER_TO_PX4_FAILSAFE,
  KEEP_LAND_SUPERVISION
};

enum class InternalOp {
  NONE,
  ENTER_OFFBOARD,
  ARM_NORMAL,
  HANDOFF_LAND,
  // Explicitly enumerated forbidden ops for unit-test coverage & auditability
  DISARM,
  RETURN_TO_LAUNCH,
  RAW_TAKEOFF,
  OTHER_FORBIDDEN
};

struct Px4CommandRequest {
  uint64_t seq_id{0};
  InternalOp op{InternalOp::NONE};
  uint32_t command{0};
  float param1{0.0f};
  float param2{0.0f};
  float param3{0.0f};
  float param4{std::numeric_limits<float>::quiet_NaN()};
  double param5{std::numeric_limits<double>::quiet_NaN()};
  double param6{std::numeric_limits<double>::quiet_NaN()};
  float param7{std::numeric_limits<float>::quiet_NaN()};
  uint8_t target_system{1};
  uint8_t target_component{1};
  uint8_t source_system{1};
  uint8_t source_component{1};
  bool from_external{true};
};

struct PendingCommand {
  bool active{false};
  uint64_t seq_id{0};
  InternalOp op{InternalOp::NONE};
  uint32_t command{0};
  int64_t last_sent_ms{0};
  int attempts{0};
  bool in_flight{false};
  bool accepted{false};
};

struct Config {
  std::string mode{"preview"};  // preview | shadow | Live (live accepted)

  // R1-R8 existing rules
  double fence_xy{10.0};
  double z_min{-10.0};
  double z_max{0.0};
  double max_speed{2.0};
  double max_jump{5.0};
  int64_t ttl_ms{500};
  int64_t cmd_timeout_ms{1000};
  int64_t feedback_timeout_ms{1000};
  int64_t battery_timeout_ms{3000};
  double battery_min{0.20};

  // Unified FSM & Takeoff / Landing configurable thresholds
  int64_t prestream_duration_ms{1200};
  int64_t offboard_wait_timeout_ms{5000};
  int64_t arm_wait_timeout_ms{5000};
  double takeoff_height_m{2.5};
  double takeoff_speed_mps{0.8};
  double takeoff_alt_tol_m{0.20};
  double takeoff_xy_tol_m{0.35};
  double takeoff_vel_tol_mps{0.20};
  int64_t takeoff_stable_ms{600};
  int64_t takeoff_timeout_ms{20000};
  int64_t land_handoff_timeout_ms{5000};
  int64_t land_complete_timeout_ms{30000};

  // Bounded throttled retries
  int64_t cmd_retry_interval_ms{800};
  int cmd_max_retries{3};

  // Land detector & fallback
  bool require_land_detected{false};
  int64_t land_detected_timeout_ms{2000};
  double ground_vel_tol_mps{0.50};

  // Target system/component
  uint8_t target_system{1};
  uint8_t target_component{1};
  uint8_t source_system{1};
  uint8_t source_component{1};
};

struct LocalPosSample {
  bool valid{false};
  float x{0.0f}, y{0.0f}, z{0.0f};
  float vx{0.0f}, vy{0.0f}, vz{0.0f};
  float heading{0.0f};
};

struct StatusSample {
  uint8_t nav_state{0};
  uint8_t arming_state{0};
  bool failsafe{false};
};

struct LandDetectedSample {
  bool ground_contact{false};
  bool maybe_landed{false};
  bool landed{false};
};

struct BatterySample {
  bool connected{false};
  float remaining{0.0f};
};

struct PoseTarget {
  double x{0.0}, y{0.0}, z{0.0};
  int64_t stamp_ns{0};  // 0 means missing stamp
};

struct TickOutput {
  bool publish_heartbeat{false};
  bool publish_setpoint{false};
  Vec3 setpoint_pos{};
  float setpoint_yaw{0.0f};
  std::optional<Px4CommandRequest> command_to_send;
  std::vector<std::string> events;
};

struct Snapshot {
  std::string mode;
  State state{State::IDLE};
  std::string transition_reason;
  bool takeoff_authorized{false};
  bool mission_enabled{false};
  bool pending_land_request{false};
  bool land_failed_latched{false};
  PendingCommand pending_cmd{};
  uint8_t actual_nav_state{0};
  bool in_offboard{false};
  bool in_auto_land{false};
  bool armed{false};
  bool grounded_confirmed{false};
  bool landed_confirmed{false};
  bool land_detected_fresh{false};
  bool pos_fresh{false};
  bool status_fresh{false};
  bool flags_fresh{false};
  bool battery_fresh{false};
  int64_t pos_age_ms{-1};
  int64_t status_age_ms{-1};
  int64_t flags_age_ms{-1};
  int64_t battery_age_ms{-1};
  int64_t land_detected_age_ms{-1};
  bool px4_failsafe{false};
  bool critical_flags{false};
  bool battery_valid{false};
  float battery_remaining{-1.0f};
  bool have_target{false};
  bool have_live_cmd{false};
  FaultType fault_type{FaultType::NONE};
  FaultAction fault_action{FaultAction::NONE};
  std::string health_problem;
};

class GatewayFsmCore {
 public:
  explicit GatewayFsmCore(const Config &cfg = Config{}) : cfg_(cfg) {}

  static const char *state_name(State s) {
    switch (s) {
      case State::IDLE: return "IDLE";
      case State::PRESTREAM: return "PRESTREAM";
      case State::WAIT_ARM: return "WAIT_ARM";
      case State::TAKEOFF: return "TAKEOFF";
      case State::HOLD: return "HOLD";
      case State::MISSION: return "MISSION";
      case State::LANDING: return "LANDING";
      case State::RELEASED: return "RELEASED";
      case State::FAULT: return "FAULT";
    }
    return "UNKNOWN";
  }

  static const char *fault_type_name(FaultType f) {
    switch (f) {
      case FaultType::NONE: return "NONE";
      case FaultType::OFFBOARD_REJECTED_OR_TIMEOUT: return "OFFBOARD_REJECTED_OR_TIMEOUT";
      case FaultType::ARM_REJECTED_OR_TIMEOUT: return "ARM_REJECTED_OR_TIMEOUT";
      case FaultType::TAKEOFF_TIMEOUT: return "TAKEOFF_TIMEOUT";
      case FaultType::FEEDBACK_OR_POSITION_INVALID: return "FEEDBACK_OR_POSITION_INVALID";
      case FaultType::PX4_FAILSAFE: return "PX4_FAILSAFE";
      case FaultType::BATTERY_FAULT: return "BATTERY_FAULT";
      case FaultType::LAND_CONFIRM_TIMEOUT: return "LAND_CONFIRM_TIMEOUT";
    }
    return "UNKNOWN";
  }

  static const char *fault_action_name(FaultAction a) {
    switch (a) {
      case FaultAction::NONE: return "NONE";
      case FaultAction::STOP_OUTPUT_WAIT_RESET: return "STOP_OUTPUT_WAIT_RESET";
      case FaultAction::HANDOFF_PX4_LAND: return "HANDOFF_PX4_LAND";
      case FaultAction::DEFER_TO_PX4_FAILSAFE: return "DEFER_TO_PX4_FAILSAFE";
      case FaultAction::KEEP_LAND_SUPERVISION: return "KEEP_LAND_SUPERVISION";
    }
    return "UNKNOWN";
  }

  static const char *op_name(InternalOp op) {
    switch (op) {
      case InternalOp::NONE: return "NONE";
      case InternalOp::ENTER_OFFBOARD: return "ENTER_OFFBOARD";
      case InternalOp::ARM_NORMAL: return "ARM_NORMAL";
      case InternalOp::HANDOFF_LAND: return "HANDOFF_LAND";
      case InternalOp::DISARM: return "DISARM";
      case InternalOp::RETURN_TO_LAUNCH: return "RETURN_TO_LAUNCH";
      case InternalOp::RAW_TAKEOFF: return "RAW_TAKEOFF";
      case InternalOp::OTHER_FORBIDDEN: return "OTHER_FORBIDDEN";
    }
    return "UNKNOWN";
  }

  static bool is_live_mode(const std::string &mode) {
    return mode == "Live" || mode == "live";
  }

  static bool is_airborne_control_state(State s) {
    return s == State::TAKEOFF || s == State::HOLD || s == State::MISSION || s == State::LANDING;
  }

  const Config &config() const { return cfg_; }
  State state() const { return state_; }
  FaultType fault_type() const { return fault_type_; }
  FaultAction fault_action() const { return fault_action_; }
  bool takeoff_authorized() const { return takeoff_authorized_; }
  bool mission_enabled() const { return mission_enabled_; }
  bool land_failed_latched() const { return land_failed_latched_; }
  const PendingCommand &pending_command() const { return pending_cmd_; }
  const std::string &last_transition_reason() const { return last_transition_reason_; }

  // Safe parameter update with airborne Live-exit guard
  Result update_mode(const std::string &new_mode, int64_t now_ms) {
    if (new_mode != "preview" && new_mode != "shadow" &&
        new_mode != "Live" && new_mode != "live") {
      return {false, "MODE", "mode must be preview, shadow, or Live"};
    }
    if (is_live_mode(cfg_.mode) && !is_live_mode(new_mode) && is_airborne_control_state(state_)) {
      return {false, "MODE", "cannot leave Live while airborne; request land first"};
    }
    cfg_.mode = new_mode;
    if (!is_live_mode(cfg_.mode)) {
      if (state_ == State::PRESTREAM || state_ == State::WAIT_ARM) {
        clear_pending_command();
        takeoff_authorized_ = false;
        mission_enabled_ = false;
        pending_land_request_ = false;
        have_target_ = false;
        have_live_cmd_ = false;
        have_last_ = false;
        set_state(State::IDLE, "left Live while grounded; returned to IDLE", now_ms);
      } else if (state_ == State::IDLE) {
        takeoff_authorized_ = false;
      }
    }
    return {true, "", "mode updated"};
  }

  void set_config(const Config &cfg) { cfg_ = cfg; }

  // ---------- Feedback Inputs ----------
  void on_local_position(const LocalPosSample &s, int64_t now_ms) {
    pos_rx_ms_ = now_ms;
    have_pos_rx_ = true;
    cur_ = {s.x, s.y, s.z};
    vel_ = {s.vx, s.vy, s.vz};
    pos_valid_ = s.valid &&
                 std::isfinite(s.x) && std::isfinite(s.y) && std::isfinite(s.z) &&
                 std::isfinite(s.vx) && std::isfinite(s.vy) && std::isfinite(s.vz) &&
                 std::isfinite(s.heading);
    if (pos_valid_) {
      heading_ = s.heading;
    }
  }

  void on_vehicle_status(const StatusSample &s, int64_t now_ms) {
    status_rx_ms_ = now_ms;
    have_status_ = true;
    actual_nav_state_ = s.nav_state;
    in_offboard_ = (s.nav_state == px4_const::NAVIGATION_STATE_OFFBOARD);
    in_auto_land_ = (s.nav_state == px4_const::NAVIGATION_STATE_AUTO_LAND);
    armed_ = (s.arming_state == px4_const::ARMING_STATE_ARMED);
    disarmed_ = (s.arming_state == px4_const::ARMING_STATE_DISARMED);
    px4_failsafe_ = s.failsafe;

    // Rule 2: IDLE is only for confirmed grounded & disarmed standby.
    // If gateway starts while vehicle is already armed/offboard/airborne, refuse takeover.
    if (!startup_checked_) {
      startup_checked_ = true;
      if (armed_ || in_offboard_) {
        clear_pending_command();
        set_state(State::RELEASED,
                  "startup observed armed or Offboard vehicle; refusing automatic takeover",
                  now_ms);
        return;
      }
    }

    if (!is_live_mode(cfg_.mode)) {
      return;
    }

    // Immediate reaction to expected/unexpected mode changes
    if (state_ == State::PRESTREAM && in_offboard_) {
      clear_pending_command();
      if (px4_failsafe_) {
        enter_fault(FaultType::PX4_FAILSAFE, FaultAction::DEFER_TO_PX4_FAILSAFE,
                    "R7 PX4 failsafe active upon Offboard entry", now_ms);
      } else {
        set_state(State::WAIT_ARM, "Offboard confirmed", now_ms);
      }
      return;
    }

    if (state_ == State::WAIT_ARM) {
      if (!in_offboard_) {
        handle_unexpected_control_loss(now_ms, "R8 unexpected loss of Offboard in WAIT_ARM");
        return;
      }
      if (armed_) {
        clear_pending_command();
        takeoff_authorized_ = false;  // authorization fulfilled
        takeoff_start_ = cur_;
        takeoff_yaw_ = heading_;
        takeoff_ramp_z_ = cur_.z;
        takeoff_stable_since_ms_ = -1;
        set_state(State::TAKEOFF, "Arming confirmed; starting rate-limited takeoff", now_ms);
        return;
      }
    }

    if (state_ == State::TAKEOFF || state_ == State::HOLD || state_ == State::MISSION) {
      if (!in_offboard_) {
        handle_unexpected_control_loss(now_ms, "R8 unexpected loss of control (exited Offboard)");
        return;
      }
      if (!armed_) {
        handle_unexpected_control_loss(now_ms, "vehicle disarmed unexpectedly during active flight");
        return;
      }
    }

    if (state_ == State::LANDING) {
      if (!land_mode_confirmed_ && in_auto_land_) {
        // Expected Offboard -> Auto Land handoff: NOT RELEASED and NOT FAULT
        land_mode_confirmed_ = true;
        land_confirmed_at_ms_ = now_ms;
        clear_pending_command();
        last_transition_reason_ = "PX4 Auto Land confirmed; supervising touchdown and disarm";
        return;
      }
      if (!land_mode_confirmed_ && !in_offboard_ && !in_auto_land_) {
        handle_unexpected_control_loss(now_ms, "unexpected mode change before PX4 Land confirmed");
        return;
      }
    }

    if (state_ == State::FAULT && fault_action_ == FaultAction::HANDOFF_PX4_LAND) {
      if (in_auto_land_) {
        clear_pending_command();
        fault_action_ = FaultAction::KEEP_LAND_SUPERVISION;
        land_mode_confirmed_ = true;
        land_confirmed_at_ms_ = now_ms;
      }
    }
  }

  void on_failsafe_flags(bool critical_flags, int64_t now_ms) {
    flags_rx_ms_ = now_ms;
    have_flags_ = true;
    critical_flags_ = critical_flags;
  }

  void on_battery(const BatterySample &s, int64_t now_ms) {
    battery_rx_ms_ = now_ms;
    have_battery_ = true;
    battery_remaining_ = s.remaining;
    battery_valid_ = s.connected && std::isfinite(s.remaining) &&
                     s.remaining >= 0.0f && s.remaining <= 1.0f;
  }

  void on_land_detected(const LandDetectedSample &s, int64_t now_ms) {
    land_rx_ms_ = now_ms;
    have_land_detected_ = true;
    land_sample_ = s;
  }

  // ---------- Upstream Business Request Permission Table ----------
  // 1. One-shot takeoff authorization
  Result request_takeoff(int64_t now_ms) {
    if (!is_live_mode(cfg_.mode)) {
      return {false, "REQ_TAKEOFF", "gateway mode must be Live"};
    }
    if (state_ != State::IDLE) {
      return {false, "REQ_TAKEOFF", "takeoff authorization only allowed in IDLE"};
    }
    if (!is_grounded_and_disarmed(now_ms)) {
      return {false, "REQ_TAKEOFF", "vehicle must be confirmed grounded and disarmed"};
    }
    const std::string problem = health_problem(now_ms);
    if (!problem.empty()) {
      return {false, "REQ_TAKEOFF", problem};
    }
    // Consume one-shot takeoff authorization and immediately move IDLE -> PRESTREAM
    takeoff_authorized_ = true;
    mission_enabled_ = false;
    pending_land_request_ = false;
    land_failed_latched_ = false;
    have_target_ = false;
    have_live_cmd_ = false;
    have_last_ = false;
    hold_ = cur_;
    hold_yaw_ = heading_;
    takeoff_start_ = cur_;
    takeoff_yaw_ = heading_;
    prestream_entered_ms_ = now_ms;
    clear_pending_command();
    set_state(State::PRESTREAM, "one-shot takeoff authorization accepted; starting prestream", now_ms);
    return {true, "", "takeoff authorized; entered PRESTREAM"};
  }

  // 2. Mission enable (airborne HOLD only)
  Result enable_mission(int64_t now_ms) {
    if (!is_live_mode(cfg_.mode)) {
      return {false, "REQ_MISSION", "gateway mode must be Live"};
    }
    if (state_ != State::HOLD) {
      return {false, "REQ_MISSION", "mission enable only allowed in airborne HOLD"};
    }
    if (!in_offboard_ || !armed_ || !pos_fresh_and_valid(now_ms)) {
      return {false, "REQ_MISSION", "requires active Offboard, armed, and fresh valid position"};
    }
    mission_enabled_ = true;
    mission_enabled_since_ms_ = now_ms;
    have_target_ = false;
    have_live_cmd_ = false;
    return {true, "", "mission enabled; waiting for fresh valid target"};
  }

  // 3. Mission disable (HOLD or MISSION)
  Result disable_mission(int64_t now_ms) {
    if (state_ != State::HOLD && state_ != State::MISSION) {
      return {false, "REQ_MISSION", "mission disable only allowed in HOLD or MISSION"};
    }
    mission_enabled_ = false;
    if (state_ == State::MISSION) {
      enter_hold("upstream mission disabled; holding current position", now_ms);
    }
    return {true, "", "mission disabled"};
  }

  // 4. Explicit land request (HOLD or MISSION)
  Result request_land(int64_t now_ms) {
    if (!is_live_mode(cfg_.mode)) {
      return {false, "REQ_LAND", "gateway mode must be Live"};
    }
    if (state_ != State::HOLD && state_ != State::MISSION) {
      return {false, "REQ_LAND", "land request only allowed in HOLD or MISSION"};
    }
    if (!armed_ || !in_offboard_ || !pos_fresh_and_valid(now_ms)) {
      return {false, "REQ_LAND", "requires armed, Offboard control, and valid position"};
    }
    if (is_confirmed_landed_only(now_ms)) {
      return {false, "REQ_LAND", "vehicle is already confirmed landed"};
    }
    // Fixed Rule 1: If in MISSION, first cancel mission & lock current pos in HOLD,
    // preserve the land request, and enter LANDING without requiring a second send.
    if (state_ == State::MISSION) {
      mission_enabled_ = false;
      enter_hold("land requested during MISSION; mission canceled and position locked", now_ms);
    }
    mission_enabled_ = false;
    pending_land_request_ = true;
    land_failed_latched_ = false;
    start_landing_state("explicit land request approved; handing off to PX4 Land", now_ms);
    return {true, "", "landing initiated"};
  }

  // 5. Explicit reset request (RELEASED or FAULT only, grounded & disarmed)
  Result request_reset(int64_t now_ms) {
    if (state_ != State::RELEASED && state_ != State::FAULT) {
      return {false, "REQ_RESET", "reset only allowed in RELEASED or FAULT"};
    }
    if (!is_grounded_and_disarmed(now_ms)) {
      return {false, "REQ_RESET", "reset requires confirmed grounded and disarmed state"};
    }
    const std::string problem = health_problem(now_ms);
    if (!problem.empty()) {
      return {false, "REQ_RESET", "fault/health condition still active: " + problem};
    }
    clear_pending_command();
    takeoff_authorized_ = false;
    mission_enabled_ = false;
    pending_land_request_ = false;
    land_failed_latched_ = false;
    land_mode_confirmed_ = false;
    have_target_ = false;
    have_live_cmd_ = false;
    have_last_ = false;
    fault_type_ = FaultType::NONE;
    fault_action_ = FaultAction::NONE;
    set_state(State::IDLE, "explicit reset verified; returned to IDLE standby", now_ms);
    return {true, "", "reset to IDLE"};
  }

  // ---------- Upstream Position Target Validation (R1-R4) ----------
  Result validate_pose_target(const PoseTarget &m, int64_t ros_now_ns) const {
    // R1: Finite numbers
    if (!std::isfinite(m.x) || !std::isfinite(m.y) || !std::isfinite(m.z)) {
      return {false, "R1", "NaN or Inf"};
    }
    // R2: 3D fence
    if (std::fabs(m.x) > cfg_.fence_xy || std::fabs(m.y) > cfg_.fence_xy) {
      return {false, "R2", "outside horizontal fence"};
    }
    if (m.z < cfg_.z_min || m.z > cfg_.z_max) {
      return {false, "R2", "outside altitude range"};
    }
    // R4: Timestamp freshness & monotonicity (checked before R3 dt calculation)
    if (m.stamp_ns == 0) {
      return {false, "R4", "missing stamp"};
    }
    const double age_ms = static_cast<double>(ros_now_ns - m.stamp_ns) / 1e6;
    if (age_ms < 0.0) {
      return {false, "R4", "future stamp"};
    }
    if (age_ms > static_cast<double>(cfg_.ttl_ms)) {
      return {false, "R4", "stale stamp"};
    }
    if (have_last_ && m.stamp_ns <= last_stamp_ns_) {
      return {false, "R4", "non-increasing stamp"};
    }
    // R3: Speed / initial jump limit
    if (have_last_) {
      const double dt = static_cast<double>(m.stamp_ns - last_stamp_ns_) / 1e9;
      if (dt > 1e-3) {
        const double dx = m.x - last_ok_.x;
        const double dy = m.y - last_ok_.y;
        const double dz = m.z - last_ok_.z;
        const double speed = std::sqrt(dx * dx + dy * dy + dz * dz) / dt;
        if (speed > cfg_.max_speed) {
          return {false, "R3", "speed too high"};
        }
      }
    } else if (pos_valid_) {
      const double dx = m.x - cur_.x;
      const double dy = m.y - cur_.y;
      const double dz = m.z - cur_.z;
      if (std::sqrt(dx * dx + dy * dy + dz * dz) > cfg_.max_jump) {
        return {false, "R3", "jump too large"};
      }
    }
    return {true, "", ""};
  }

  // Process upstream /gateway/cmd PoseStamped
  Result on_position_target(const PoseTarget &m, int64_t ros_now_ns, int64_t steady_now_ms) {
    // Always preserve preview/shadow validation semantics without executing
    if (!is_live_mode(cfg_.mode)) {
      const Result r = validate_pose_target(m, ros_now_ns);
      if (!r.ok) return r;
      return {true, "", (cfg_.mode == "shadow") ? "would send" : "valid"};
    }

    if (state_ == State::RELEASED || state_ == State::FAULT) {
      return {false, "STATE", "output latched off; reset through explicit reset"};
    }
    if (state_ != State::HOLD && state_ != State::MISSION) {
      return {false, "STATE", "position targets only accepted in airborne HOLD or MISSION"};
    }
    if (!in_offboard_ || !armed_) {
      return {false, "STATE", "waiting for active Offboard and ARMED"};
    }
    if (state_ == State::HOLD && !mission_enabled_) {
      return {false, "STATE", "mission not enabled in HOLD"};
    }
    const std::string problem = health_problem(steady_now_ms);
    if (!problem.empty()) {
      enter_fault_from_health(problem, steady_now_ms);
      return {false, "HEALTH", problem};
    }

    const Result r = validate_pose_target(m, ros_now_ns);
    if (!r.ok) {
      // Rule 8: Illegal input MUST NOT refresh cmd_rx_ms_ or overwrite target_/last_ok_
      return r;
    }

    // Only accept targets received AFTER entering HOLD / enabling mission
    if (state_ == State::HOLD && steady_now_ms < mission_enabled_since_ms_) {
      return {false, "STATE", "target predates mission enable"};
    }

    last_ok_ = {static_cast<float>(m.x), static_cast<float>(m.y), static_cast<float>(m.z)};
    last_stamp_ns_ = m.stamp_ns;
    have_last_ = true;

    target_ = last_ok_;
    have_target_ = true;
    cmd_rx_ms_ = steady_now_ms;
    have_live_cmd_ = true;
    if (state_ == State::HOLD) {
      set_state(State::MISSION, "fresh valid target accepted under mission enable", steady_now_ms);
    }
    return {true, "", "target updated"};
  }

  // ---------- Centralized PX4 Command Whitelist & Authorization ----------
  // ALL command send & retry paths MUST pass through this single function.
  Result authorize_px4_command(const Px4CommandRequest &req, int64_t now_ms) const {
    if (!is_live_mode(cfg_.mode)) {
      return {false, "WHITELIST", "commands forbidden outside Live mode"};
    }
    if (req.target_system != cfg_.target_system || req.target_component != cfg_.target_component ||
        req.source_system != cfg_.source_system || req.source_component != cfg_.source_component ||
        !req.from_external) {
      return {false, "WHITELIST", "target/source system or component mismatch"};
    }
    if (req.target_system == 0) {
      return {false, "WHITELIST", "broadcast target_system=0 forbidden"};
    }

    switch (req.op) {
      case InternalOp::ENTER_OFFBOARD: {
        if (state_ != State::PRESTREAM) {
          return {false, "WHITELIST", "ENTER_OFFBOARD only allowed in PRESTREAM"};
        }
        if (req.command != px4_const::VEHICLE_CMD_DO_SET_MODE) {
          return {false, "WHITELIST", "command ID mismatch for ENTER_OFFBOARD"};
        }
        if (std::fabs(req.param1 - 1.0f) > 1e-3f ||
            std::fabs(req.param2 - 6.0f) > 1e-3f ||
            std::fabs(req.param3) > 1e-3f) {
          return {false, "WHITELIST", "DO_SET_MODE params must be fixed Offboard (1, 6, 0)"};
        }
        if (!takeoff_authorized_) {
          return {false, "WHITELIST", "missing active takeoff authorization"};
        }
        if (now_ms - prestream_entered_ms_ < cfg_.prestream_duration_ms) {
          return {false, "WHITELIST", "prestream heartbeat duration not satisfied"};
        }
        if (!is_grounded_and_disarmed(now_ms)) {
          return {false, "WHITELIST", "vehicle must be grounded and disarmed"};
        }
        const std::string problem = health_problem(now_ms);
        if (!problem.empty()) {
          return {false, "WHITELIST", "health check failed: " + problem};
        }
        return {true, "", "authorized ENTER_OFFBOARD"};
      }

      case InternalOp::ARM_NORMAL: {
        if (state_ != State::WAIT_ARM) {
          return {false, "WHITELIST", "ARM_NORMAL only allowed in WAIT_ARM"};
        }
        if (req.command != px4_const::VEHICLE_CMD_COMPONENT_ARM_DISARM) {
          return {false, "WHITELIST", "command ID mismatch for ARM_NORMAL"};
        }
        if (std::fabs(req.param1 - 1.0f) > 1e-3f || std::fabs(req.param2) > 1e-3f) {
          return {false, "WHITELIST", "ARM_NORMAL requires param1=1 and param2=0 (no force)"};
        }
        if (!takeoff_authorized_) {
          return {false, "WHITELIST", "missing active takeoff authorization"};
        }
        if (!in_offboard_) {
          return {false, "WHITELIST", "PX4 Offboard not confirmed"};
        }
        if (!is_grounded_and_disarmed(now_ms)) {
          return {false, "WHITELIST", "vehicle must remain grounded and disarmed"};
        }
        const std::string problem = health_problem(now_ms);
        if (!problem.empty()) {
          return {false, "WHITELIST", "health check failed: " + problem};
        }
        return {true, "", "authorized ARM_NORMAL"};
      }

      case InternalOp::HANDOFF_LAND: {
        const bool allowed_state =
            (state_ == State::LANDING && pending_land_request_) ||
            (state_ == State::FAULT && fault_action_ == FaultAction::HANDOFF_PX4_LAND);
        if (!allowed_state) {
          return {false, "WHITELIST", "HANDOFF_LAND requires LANDING or FAULT(HANDOFF_PX4_LAND)"};
        }
        if (req.command != px4_const::VEHICLE_CMD_NAV_LAND) {
          return {false, "WHITELIST", "command ID mismatch for HANDOFF_LAND"};
        }
        // Current-position landing semantics in PX4 v1.15: reject arbitrary finite lat/lon/alt
        if (!std::isnan(req.param5) || !std::isnan(req.param6) || !std::isnan(req.param7)) {
          return {false, "WHITELIST", "NAV_LAND forbids arbitrary lat/lon/alt; must be NaN for current pos"};
        }
        if (!armed_ || !in_offboard_) {
          return {false, "WHITELIST", "HANDOFF_LAND requires armed vehicle currently under Offboard"};
        }
        if (!pos_fresh_and_valid(now_ms) || !status_fresh(now_ms)) {
          return {false, "WHITELIST", "fresh valid local position and status required for PX4 Land"};
        }
        return {true, "", "authorized HANDOFF_LAND"};
      }

      case InternalOp::DISARM:
      case InternalOp::RETURN_TO_LAUNCH:
      case InternalOp::RAW_TAKEOFF:
      case InternalOp::OTHER_FORBIDDEN:
      case InternalOp::NONE:
      default:
        return {false, "WHITELIST", "operation rejected by v1 command permission table"};
    }
  }

  // ---------- Asynchronous Reply Correlation ----------
  // Stale/late callbacks with mismatched seq_id are ignored and NEVER advance FSM.
  Result on_command_reply(uint64_t seq_id, uint32_t cmd, uint8_t result, int64_t now_ms) {
    if (!pending_cmd_.active || pending_cmd_.seq_id != seq_id || pending_cmd_.command != cmd) {
      return {false, "STALE_REPLY", "ignoring stale or unmatched command reply"};
    }
    pending_cmd_.in_flight = false;

    if (result == px4_const::VEHICLE_CMD_RESULT_ACCEPTED) {
      // Accepted reply does NOT substitute for actual VehicleStatus confirmation!
      pending_cmd_.accepted = true;
      return {true, "", "command accepted; waiting for actual PX4 state confirmation"};
    }

    // Rejected reply handling per Exception Transition Table
    const InternalOp failed_op = pending_cmd_.op;
    clear_pending_command();

    if (failed_op == InternalOp::ENTER_OFFBOARD && state_ == State::PRESTREAM) {
      enter_fault(FaultType::OFFBOARD_REJECTED_OR_TIMEOUT, FaultAction::STOP_OUTPUT_WAIT_RESET,
                  "DO_SET_MODE Offboard rejected by PX4", now_ms);
      return {false, "REJECTED", "Offboard command rejected -> FAULT"};
    }
    if (failed_op == InternalOp::ARM_NORMAL && state_ == State::WAIT_ARM) {
      enter_fault(FaultType::ARM_REJECTED_OR_TIMEOUT, FaultAction::STOP_OUTPUT_WAIT_RESET,
                  "ARM command rejected by PX4", now_ms);
      return {false, "REJECTED", "Arm command rejected -> FAULT"};
    }
    if (failed_op == InternalOp::HANDOFF_LAND && state_ == State::LANDING) {
      pending_land_request_ = false;
      if (in_offboard_ && armed_ && pos_fresh_and_valid(now_ms)) {
        // Exception table: land failed while still in healthy Offboard -> back to HOLD & latch failure
        land_failed_latched_ = true;
        enter_hold("NAV_LAND rejected while Offboard healthy; holding position (land failure latched)", now_ms);
        return {false, "REJECTED", "Land rejected -> returned to HOLD with failure latched"};
      }
      enter_fault(FaultType::FEEDBACK_OR_POSITION_INVALID, FaultAction::DEFER_TO_PX4_FAILSAFE,
                  "NAV_LAND rejected and Offboard control/position unhealthy", now_ms);
      return {false, "REJECTED", "Land rejected without healthy Offboard -> FAULT"};
    }
    return {false, "REJECTED", "command rejected"};
  }

  // ---------- Main 20 Hz / 50 ms Periodic Tick ----------
  TickOutput tick(int64_t now_ms, double dt_s) {
    TickOutput out;

    if (!is_live_mode(cfg_.mode)) {
      return out;
    }

    // Handle FAULT active disposal actions (e.g. TAKEOFF_TIMEOUT -> HANDOFF_PX4_LAND)
    if (state_ == State::FAULT) {
      if (fault_action_ == FaultAction::HANDOFF_PX4_LAND && !land_mode_confirmed_) {
        if (in_offboard_ && armed_ && pos_fresh_and_valid(now_ms)) {
          out.publish_heartbeat = true;
          out.publish_setpoint = true;
          out.setpoint_pos = hold_;
          out.setpoint_yaw = hold_yaw_;
          maybe_issue_command(InternalOp::HANDOFF_LAND, now_ms, out);
        }
      }
      return out;
    }

    if (state_ == State::RELEASED) {
      return out;
    }

    // Check health during active states (except confirmed LANDING supervision where PX4 owns flight)
    if (state_ != State::IDLE && !(state_ == State::LANDING && land_mode_confirmed_)) {
      const std::string problem = health_problem(now_ms);
      if (!problem.empty()) {
        enter_fault_from_health(problem, now_ms);
        out.events.push_back("health_fault:" + problem);
        return out;
      }
    }

    switch (state_) {
      case State::IDLE:
        // Wait passively for explicit one-shot request_takeoff()
        return out;

      case State::PRESTREAM: {
        hold_ = cur_;
        hold_yaw_ = heading_;
        out.publish_heartbeat = true;
        out.publish_setpoint = true;
        out.setpoint_pos = hold_;
        out.setpoint_yaw = hold_yaw_;

        if (in_offboard_) {
          clear_pending_command();
          set_state(State::WAIT_ARM, "Offboard confirmed in tick", now_ms);
          break;
        }
        if (now_ms - prestream_entered_ms_ >= cfg_.prestream_duration_ms) {
          if (pending_cmd_.active && pending_cmd_.op == InternalOp::ENTER_OFFBOARD) {
            if (now_ms - state_entered_ms_ >= cfg_.prestream_duration_ms + cfg_.offboard_wait_timeout_ms) {
              clear_pending_command();
              enter_fault(FaultType::OFFBOARD_REJECTED_OR_TIMEOUT,
                          FaultAction::STOP_OUTPUT_WAIT_RESET,
                          "Offboard entry timeout", now_ms);
              return TickOutput{};
            }
          }
          maybe_issue_command(InternalOp::ENTER_OFFBOARD, now_ms, out);
        }
        break;
      }

      case State::WAIT_ARM: {
        if (!in_offboard_) {
          handle_unexpected_control_loss(now_ms, "R8 unexpected exit from Offboard in WAIT_ARM");
          return TickOutput{};
        }
        hold_ = cur_;
        hold_yaw_ = heading_;
        out.publish_heartbeat = true;
        out.publish_setpoint = true;
        out.setpoint_pos = hold_;
        out.setpoint_yaw = hold_yaw_;

        if (armed_) {
          clear_pending_command();
          takeoff_authorized_ = false;
          takeoff_start_ = cur_;
          takeoff_yaw_ = heading_;
          takeoff_ramp_z_ = cur_.z;
          takeoff_stable_since_ms_ = -1;
          set_state(State::TAKEOFF, "Arming confirmed in tick", now_ms);
          break;
        }
        if (now_ms - state_entered_ms_ >= cfg_.arm_wait_timeout_ms) {
          clear_pending_command();
          enter_fault(FaultType::ARM_REJECTED_OR_TIMEOUT,
                      FaultAction::STOP_OUTPUT_WAIT_RESET,
                      "Arming confirmation timeout", now_ms);
          return TickOutput{};
        }
        maybe_issue_command(InternalOp::ARM_NORMAL, now_ms, out);
        break;
      }

      case State::TAKEOFF: {
        if (!in_offboard_ || !armed_) {
          handle_unexpected_control_loss(now_ms, "unexpected loss of control during TAKEOFF");
          return TickOutput{};
        }
        // NED relative altitude target: z_target = z_start - takeoff_height_m
        const float z_target = static_cast<float>(takeoff_start_.z - cfg_.takeoff_height_m);
        const float max_step = static_cast<float>(cfg_.takeoff_speed_mps * std::max(0.0, dt_s));
        if (takeoff_ramp_z_ > z_target) {
          takeoff_ramp_z_ = std::max(z_target, takeoff_ramp_z_ - max_step);
        } else {
          takeoff_ramp_z_ = z_target;
        }

        out.publish_heartbeat = true;
        out.publish_setpoint = true;
        out.setpoint_pos = {takeoff_start_.x, takeoff_start_.y, takeoff_ramp_z_};
        out.setpoint_yaw = takeoff_yaw_;

        // Check altitude, XY error, and velocity stability window
        const double alt_err = std::fabs(cur_.z - z_target);
        const double xy_err = std::hypot(cur_.x - takeoff_start_.x, cur_.y - takeoff_start_.y);
        const double h_vel = std::hypot(vel_.x, vel_.y);
        const double v_vel = std::fabs(vel_.z);
        const bool in_tol = (alt_err <= cfg_.takeoff_alt_tol_m) &&
                            (xy_err <= cfg_.takeoff_xy_tol_m) &&
                            (h_vel <= cfg_.takeoff_vel_tol_mps) &&
                            (v_vel <= cfg_.takeoff_vel_tol_mps);
        if (in_tol) {
          if (takeoff_stable_since_ms_ < 0) {
            takeoff_stable_since_ms_ = now_ms;
          }
          if (now_ms - takeoff_stable_since_ms_ >= cfg_.takeoff_stable_ms) {
            enter_hold("takeoff altitude stabilized; entered airborne HOLD", now_ms);
            hold_ = {takeoff_start_.x, takeoff_start_.y, z_target};
            hold_yaw_ = takeoff_yaw_;
            out.setpoint_pos = hold_;
            out.setpoint_yaw = hold_yaw_;
            break;
          }
        } else {
          takeoff_stable_since_ms_ = -1;
        }

        // Exception table: takeoff timeout while localization & control still healthy -> FAULT + PX4 Land
        if (now_ms - state_entered_ms_ >= cfg_.takeoff_timeout_ms) {
          hold_ = cur_;
          hold_yaw_ = heading_;
          enter_fault(FaultType::TAKEOFF_TIMEOUT, FaultAction::HANDOFF_PX4_LAND,
                      "takeoff timeout; handing off to PX4 Land", now_ms);
          out.setpoint_pos = hold_;
          out.setpoint_yaw = hold_yaw_;
          maybe_issue_command(InternalOp::HANDOFF_LAND, now_ms, out);
        }
        break;
      }

      case State::HOLD: {
        if (!in_offboard_ || !armed_) {
          handle_unexpected_control_loss(now_ms, "unexpected loss of control in HOLD");
          return TickOutput{};
        }
        out.publish_heartbeat = true;
        out.publish_setpoint = true;
        out.setpoint_pos = hold_;
        out.setpoint_yaw = hold_yaw_;
        break;
      }

      case State::MISSION: {
        if (!in_offboard_ || !armed_) {
          handle_unexpected_control_loss(now_ms, "unexpected loss of control in MISSION");
          return TickOutput{};
        }
        // R5 timeout: lock current position, clear mission_enabled_ (requires explicit re-enable)
        if (!recent(have_live_cmd_, cmd_rx_ms_, cfg_.cmd_timeout_ms, now_ms)) {
          mission_enabled_ = false;
          enter_hold("R5 upstream command timeout; mission disabled until re-enabled", now_ms);
          out.publish_heartbeat = true;
          out.publish_setpoint = true;
          out.setpoint_pos = hold_;
          out.setpoint_yaw = hold_yaw_;
          break;
        }
        out.publish_heartbeat = true;
        out.publish_setpoint = true;
        out.setpoint_pos = have_target_ ? target_ : hold_;
        out.setpoint_yaw = hold_yaw_;
        break;
      }

      case State::LANDING: {
        if (!land_mode_confirmed_) {
          if (in_auto_land_) {
            land_mode_confirmed_ = true;
            land_confirmed_at_ms_ = now_ms;
            clear_pending_command();
            last_transition_reason_ = "PX4 Auto Land confirmed; supervising touchdown and disarm";
            // Immediately stop Offboard output once PX4 Land is confirmed
            return out;
          }
          if (!in_offboard_) {
            handle_unexpected_control_loss(now_ms, "lost Offboard before PX4 Land confirmed");
            return TickOutput{};
          }
          // Before PX4 Land confirmed: keep valid control stream active!
          out.publish_heartbeat = true;
          out.publish_setpoint = true;
          out.setpoint_pos = hold_;
          out.setpoint_yaw = hold_yaw_;

          if (now_ms - state_entered_ms_ >= cfg_.land_handoff_timeout_ms) {
            clear_pending_command();
            pending_land_request_ = false;
            land_failed_latched_ = true;
            enter_hold("NAV_LAND handoff timeout while Offboard healthy; holding (failure latched)", now_ms);
            break;
          }
          maybe_issue_command(InternalOp::HANDOFF_LAND, now_ms, out);
        } else {
          // PX4 Land confirmed: DO NOT publish heartbeat or setpoints; supervise touchdown & disarm
          // If VehicleLandDetected is unavailable (stock PX4 v1.15.4), PX4 auto-disarm during
          // confirmed AUTO_LAND is itself triggered by PX4's internal land_detector.
          const bool land_done =
              land_detected_fresh(now_ms)
                  ? (land_sample_.landed && disarmed_ && !armed_)
                  : (status_fresh(now_ms) && disarmed_ && !armed_ && !cfg_.require_land_detected);
          if (land_done) {
            pending_land_request_ = false;
            land_mode_confirmed_ = false;
            mission_enabled_ = false;
            takeoff_authorized_ = false;
            have_target_ = false;
            have_live_cmd_ = false;
            have_last_ = false;
            set_state(State::IDLE, "touchdown and disarm confirmed; returned to IDLE", now_ms);
            return out;
          }
          if (now_ms - land_confirmed_at_ms_ >= cfg_.land_complete_timeout_ms) {
            enter_fault(FaultType::LAND_CONFIRM_TIMEOUT, FaultAction::KEEP_LAND_SUPERVISION,
                        "touchdown/disarm confirmation timeout during PX4 Land", now_ms);
            return out;
          }
        }
        break;
      }

      case State::RELEASED:
      case State::FAULT:
        break;
    }

    return out;
  }

  // ---------- Health & Grounded Helpers ----------
  std::string health_problem(int64_t now_ms) const {
    if (!pos_fresh_and_valid(now_ms)) {
      return "R6 position missing, invalid or stale";
    }
    if (!status_fresh(now_ms)) {
      return "R6 vehicle_status missing or stale";
    }
    if (!recent(have_flags_, flags_rx_ms_, cfg_.feedback_timeout_ms, now_ms)) {
      return "R6 failsafe_flags missing or stale";
    }
    if (!recent(have_battery_, battery_rx_ms_, cfg_.battery_timeout_ms, now_ms)) {
      return "R6 battery_status missing or stale";
    }
    if (cfg_.require_land_detected && !land_detected_fresh(now_ms)) {
      return "R6 vehicle_land_detected required but missing or stale";
    }
    if (px4_failsafe_) {
      return "R7 PX4 failsafe active";
    }
    if (critical_flags_) {
      return "R7 critical failsafe flags";
    }
    if (!battery_valid_) {
      return "R7 battery reading invalid";
    }
    if (!std::isfinite(cfg_.battery_min) || cfg_.battery_min <= 0.0 || cfg_.battery_min >= 1.0) {
      return "R7 invalid battery_min parameter";
    }
    if (battery_remaining_ <= cfg_.battery_min) {
      return "R7 battery below minimum";
    }
    return "";
  }

  bool is_grounded_and_disarmed(int64_t now_ms) const {
    if (!status_fresh(now_ms) || !disarmed_ || armed_) {
      return false;
    }
    if (land_detected_fresh(now_ms)) {
      return land_sample_.landed;
    }
    if (cfg_.require_land_detected) {
      return false;
    }
    // Fallback when stock PX4 v1.15.4 does not publish VehicleLandDetected over DDS:
    // require fresh valid position + low velocity + disarmed
    if (!pos_fresh_and_valid(now_ms)) {
      return false;
    }
    const double speed = std::sqrt(vel_.x * vel_.x + vel_.y * vel_.y + vel_.z * vel_.z);
    return speed <= cfg_.ground_vel_tol_mps;
  }

  Snapshot snapshot(int64_t now_ms) const {
    Snapshot s;
    s.mode = cfg_.mode;
    s.state = state_;
    s.transition_reason = last_transition_reason_;
    s.takeoff_authorized = takeoff_authorized_;
    s.mission_enabled = mission_enabled_;
    s.pending_land_request = pending_land_request_;
    s.land_failed_latched = land_failed_latched_;
    s.pending_cmd = pending_cmd_;
    s.actual_nav_state = actual_nav_state_;
    s.in_offboard = in_offboard_;
    s.in_auto_land = in_auto_land_;
    s.armed = armed_;
    s.grounded_confirmed = is_grounded_and_disarmed(now_ms);
    s.landed_confirmed = is_confirmed_landed_only(now_ms);
    s.land_detected_fresh = land_detected_fresh(now_ms);
    s.pos_fresh = pos_fresh_and_valid(now_ms);
    s.status_fresh = status_fresh(now_ms);
    s.flags_fresh = recent(have_flags_, flags_rx_ms_, cfg_.feedback_timeout_ms, now_ms);
    s.battery_fresh = recent(have_battery_, battery_rx_ms_, cfg_.battery_timeout_ms, now_ms);
    s.pos_age_ms = have_pos_rx_ ? (now_ms - pos_rx_ms_) : -1;
    s.status_age_ms = have_status_ ? (now_ms - status_rx_ms_) : -1;
    s.flags_age_ms = have_flags_ ? (now_ms - flags_rx_ms_) : -1;
    s.battery_age_ms = have_battery_ ? (now_ms - battery_rx_ms_) : -1;
    s.land_detected_age_ms = have_land_detected_ ? (now_ms - land_rx_ms_) : -1;
    s.px4_failsafe = px4_failsafe_;
    s.critical_flags = critical_flags_;
    s.battery_valid = battery_valid_;
    s.battery_remaining = std::isfinite(battery_remaining_) ? battery_remaining_ : -1.0f;
    s.have_target = have_target_;
    s.have_live_cmd = have_live_cmd_;
    s.fault_type = fault_type_;
    s.fault_action = fault_action_;
    s.health_problem = health_problem(now_ms);
    return s;
  }

 private:
  static bool recent(bool received, int64_t rx_ms, int64_t timeout_ms, int64_t now_ms) {
    return received && timeout_ms > 0 && (now_ms - rx_ms) <= timeout_ms;
  }

  bool pos_fresh_and_valid(int64_t now_ms) const {
    return pos_valid_ && recent(have_pos_rx_, pos_rx_ms_, cfg_.feedback_timeout_ms, now_ms);
  }

  bool status_fresh(int64_t now_ms) const {
    return recent(have_status_, status_rx_ms_, cfg_.feedback_timeout_ms, now_ms);
  }

  bool land_detected_fresh(int64_t now_ms) const {
    return recent(have_land_detected_, land_rx_ms_, cfg_.land_detected_timeout_ms, now_ms);
  }

  bool is_confirmed_landed_only(int64_t now_ms) const {
    if (land_detected_fresh(now_ms)) {
      return land_sample_.landed;
    }
    return is_grounded_and_disarmed(now_ms);
  }

  void set_state(State next, const std::string &reason, int64_t now_ms) {
    state_ = next;
    state_entered_ms_ = now_ms;
    last_transition_reason_ = reason;
  }

  void enter_hold(const std::string &reason, int64_t now_ms) {
    hold_ = cur_;
    hold_yaw_ = heading_;
    have_target_ = false;
    have_live_cmd_ = false;
    have_last_ = false;
    set_state(State::HOLD, reason, now_ms);
  }

  void start_landing_state(const std::string &reason, int64_t now_ms) {
    clear_pending_command();
    land_mode_confirmed_ = false;
    have_target_ = false;
    have_live_cmd_ = false;
    have_last_ = false;
    set_state(State::LANDING, reason, now_ms);
  }

  void enter_fault(FaultType type, FaultAction action, const std::string &reason, int64_t now_ms) {
    clear_pending_command();
    takeoff_authorized_ = false;
    mission_enabled_ = false;
    have_target_ = false;
    have_live_cmd_ = false;
    have_last_ = false;
    fault_type_ = type;
    fault_action_ = action;
    set_state(State::FAULT, reason, now_ms);
  }

  void enter_fault_from_health(const std::string &problem, int64_t now_ms) {
    FaultType ft = FaultType::FEEDBACK_OR_POSITION_INVALID;
    if (problem.find("PX4 failsafe") != std::string::npos) {
      ft = FaultType::PX4_FAILSAFE;
    } else if (problem.find("battery") != std::string::npos) {
      ft = FaultType::BATTERY_FAULT;
    }
    enter_fault(ft, FaultAction::DEFER_TO_PX4_FAILSAFE, problem, now_ms);
  }

  void handle_unexpected_control_loss(int64_t now_ms, const std::string &reason) {
    clear_pending_command();
    takeoff_authorized_ = false;
    mission_enabled_ = false;
    pending_land_request_ = false;
    have_target_ = false;
    have_live_cmd_ = false;
    have_last_ = false;
    if (px4_failsafe_) {
      enter_fault(FaultType::PX4_FAILSAFE, FaultAction::DEFER_TO_PX4_FAILSAFE,
                  "R7 PX4 failsafe caused loss of control", now_ms);
    } else {
      set_state(State::RELEASED, reason, now_ms);
    }
  }

  void clear_pending_command() {
    pending_cmd_ = PendingCommand{};
  }

  Px4CommandRequest build_internal_request(InternalOp op) const {
    Px4CommandRequest req;
    req.op = op;
    req.target_system = cfg_.target_system;
    req.target_component = cfg_.target_component;
    req.source_system = cfg_.source_system;
    req.source_component = cfg_.source_component;
    req.from_external = true;
    const float nanf = std::numeric_limits<float>::quiet_NaN();
    const double nand = std::numeric_limits<double>::quiet_NaN();
    if (op == InternalOp::ENTER_OFFBOARD) {
      req.command = px4_const::VEHICLE_CMD_DO_SET_MODE;
      req.param1 = 1.0f;
      req.param2 = 6.0f;
      req.param3 = 0.0f;
      req.param4 = 0.0f;
      req.param5 = 0.0;
      req.param6 = 0.0;
      req.param7 = 0.0f;
    } else if (op == InternalOp::ARM_NORMAL) {
      req.command = px4_const::VEHICLE_CMD_COMPONENT_ARM_DISARM;
      req.param1 = 1.0f;
      req.param2 = 0.0f;
      req.param3 = 0.0f;
      req.param4 = 0.0f;
      req.param5 = 0.0;
      req.param6 = 0.0;
      req.param7 = 0.0f;
    } else if (op == InternalOp::HANDOFF_LAND) {
      // PX4 v1.15 current-position land semantics: NaN for yaw/lat/lon/alt
      req.command = px4_const::VEHICLE_CMD_NAV_LAND;
      req.param1 = 0.0f;
      req.param2 = 0.0f;
      req.param3 = 0.0f;
      req.param4 = nanf;
      req.param5 = nand;
      req.param6 = nand;
      req.param7 = nanf;
    }
    return req;
  }

  void maybe_issue_command(InternalOp op, int64_t now_ms, TickOutput &out) {
    if (pending_cmd_.active && pending_cmd_.op == op) {
      if (pending_cmd_.accepted) {
        return;  // Already accepted; wait for VehicleStatus confirmation or state timeout
      }
      if (pending_cmd_.attempts >= cfg_.cmd_max_retries) {
        return;  // Finite retry bound reached; wait for state timeout
      }
      if (now_ms - pending_cmd_.last_sent_ms < cfg_.cmd_retry_interval_ms) {
        return;  // Throttled retry interval
      }
    }

    Px4CommandRequest req = build_internal_request(op);
    const Result auth = authorize_px4_command(req, now_ms);
    if (!auth.ok) {
      out.events.push_back("whitelist_block:" + auth.reason);
      return;
    }

    req.seq_id = ++next_seq_id_;
    pending_cmd_.active = true;
    pending_cmd_.seq_id = req.seq_id;
    pending_cmd_.op = op;
    pending_cmd_.command = req.command;
    pending_cmd_.last_sent_ms = now_ms;
    pending_cmd_.attempts += 1;
    pending_cmd_.in_flight = true;
    pending_cmd_.accepted = false;
    out.command_to_send = req;
  }

  Config cfg_;
  State state_{State::IDLE};
  int64_t state_entered_ms_{0};
  int64_t prestream_entered_ms_{0};
  std::string last_transition_reason_{"initialized"};

  FaultType fault_type_{FaultType::NONE};
  FaultAction fault_action_{FaultAction::NONE};

  bool startup_checked_{false};
  bool takeoff_authorized_{false};
  bool mission_enabled_{false};
  int64_t mission_enabled_since_ms_{0};
  bool pending_land_request_{false};
  bool land_failed_latched_{false};
  bool land_mode_confirmed_{false};
  int64_t land_confirmed_at_ms_{0};

  uint64_t next_seq_id_{0};
  PendingCommand pending_cmd_{};

  // Feedback caches
  bool have_pos_rx_{false};
  bool pos_valid_{false};
  int64_t pos_rx_ms_{0};
  Vec3 cur_{}, vel_{}, hold_{}, target_{}, last_ok_{};
  Vec3 takeoff_start_{};
  float heading_{0.0f}, hold_yaw_{0.0f}, takeoff_yaw_{0.0f};
  float takeoff_ramp_z_{0.0f};
  int64_t takeoff_stable_since_ms_{-1};

  bool have_status_{false};
  int64_t status_rx_ms_{0};
  uint8_t actual_nav_state_{0};
  bool in_offboard_{false};
  bool in_auto_land_{false};
  bool armed_{false};
  bool disarmed_{false};
  bool px4_failsafe_{false};

  bool have_flags_{false};
  int64_t flags_rx_ms_{0};
  bool critical_flags_{false};

  bool have_battery_{false};
  int64_t battery_rx_ms_{0};
  bool battery_valid_{false};
  float battery_remaining_{0.0f};

  bool have_land_detected_{false};
  int64_t land_rx_ms_{0};
  LandDetectedSample land_sample_{};

  // Upstream target state
  bool have_target_{false};
  bool have_live_cmd_{false};
  bool have_last_{false};
  int64_t cmd_rx_ms_{0};
  int64_t last_stamp_ns_{0};
};

}  // namespace gateway

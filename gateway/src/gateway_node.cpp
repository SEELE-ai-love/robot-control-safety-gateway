#include <chrono>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <functional>
#include <memory>
#include <cmath>
#include "string"
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"//关于geometry_msgs这个是ROS2的官方几何数据包，pose_stamped知识其中一种
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"
#include "px4_msgs/msg/failsafe_flags.hpp"
#include "px4_msgs/msg/battery_status.hpp"
//关于网关检测：                 
// | R1 | x、y、z 是否为有限数，排除 NaN、Inf 
// | R2 | 目标是否超出设定的水平范围、高度范围      
// | R3 | 首条目标是否离飞机太远；后续目标变化是否太快  
// | R4 | 时间戳是否缺失、过期、来自未来、重复或倒退
// | R5 | 是否超过 1 秒没收到新的有效任务目标           | 转到 HOLD，锁定当前位置，继续发布 |
// | R6 | 位置、状态、故障标志、电量反馈是否缺失或过期    | 启动前等待；开始输出后异常则进入 FAULT，停止发布 |
// | R7 | 飞控是否报告故障、关键故障标志是否触发、电量是否异常或过低 | 启动前不放行；开始输出后进入 FAULT，停止发布   |
// | R8 | 网关已经控制时，PX4 是否退出了 Offboard    | 进入 RELEASED，停止发布，不自动抢回      | 

// 在shadow模式下进行验证，看是否金额一进入到Live并且到offboard里面去：
// Shadow
//   └─ 检查上游目标，打印结果，不输出，不完整运行接管状态机。
// 切 Live
//     ↓
// IDLE（空闲状态）
//   ├─ 必要反馈缺失／过期／不健康 → 等待，不输出
//   ├─ 启动条件满足但飞控已经是 Offboard → RELEASED
//   └─ 启动条件满足且不是 Offboard → PRESTREAM
//     ↓
// PRESTREAM
//   ├─ 只发心跳，不发位置设定值
//   ├─ 内部保持位置随当前位置更新
//   ├─ 运行健康检查失败 → FAULT
//   └─ 确认进入 Offboard → HOLD
//     ↓
// HOLD
//   ├─ 锁定位置，持续发心跳和保持目标
//   ├─ 没有上游目标 → 继续保持
//   ├─ 合格目标到来 → MISSION
//   ├─ 退出 Offboard → RELEASED
//   └─ 反馈失效／选定故障／低电量 → FAULT
//     ↓
// MISSION
//   ├─ 发现合格新目标 → 更新目标，刷新有效指令时间
//   ├─ 错误新目标 → 拒绝，不刷新时间
//   ├─ 有效目标更新超时 → 重新锁定当前位置 → HOLD
//   ├─ 退出 Offboard → RELEASED
//   └─ 反馈失效／选定故障／低电量 → FAULT

// RELEASED / FAULT
//   └─ 停止输出、拒绝任务

// ---------- 重点： ----------//
//区别于之前作的东西，网关的骨架：不局限于自己设置position去控制，没有上游目标时：发送接管时记录的保持位置。有上游目标时：发送上游指定的位置。
//架构：上流ROS2命令------>自己写的网关（回调+状态机）筛查和检测---------->(/fmu/in/*)PX4飞控(/fmu/out/*)--------->自己写的网关
using namespace std::chrono_literals;
using namespace px4_msgs::msg;

struct Vec3 { float x{0}, y{0}, z{0}; };      // PX4 的 NED：x 北，y 东，z 向下
struct Result { bool ok; std::string rule; std::string reason; };

class Gateway : public rclcpp::Node {
public:
  Gateway() : Node("gateway") {

    declare_parameter<std::string>("mode", "preview");   // preview (只校准，只打日志）/ shadow（检查完成后继续后面的流程，不发给飞控）/ live（发给PX4）
    declare_parameter<double>("fence_xy", 10.0);         // 水平围栏半径 m
    declare_parameter<double>("z_min", -10.0);           // NED：最高 10 m
    declare_parameter<double>("z_max", 0.0);             // 地面
    declare_parameter<double>("max_speed", 2.0);         // m/s
    declare_parameter<double>("max_jump", 5.0);          // 首条指令离当前位置的最大距离 m
    declare_parameter<int>("ttl_ms", 500);               // 指令最大年龄 ms
    declare_parameter<int>("cmd_timeout_ms", 1000);
    declare_parameter<int>("feedback_timeout_ms", 1000);
    declare_parameter<int>("battery_timeout_ms", 3000);
    declare_parameter<double>("battery_min", 0.20);//最低电量
    // 订阅①：上游指令（目标点）
    cmd_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/gateway/cmd", 10,
        std::bind(&Gateway::cmd_callback, this, std::placeholders::_1));
    // 订阅②：PX4 当前位置
    pos_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        "/fmu/out/vehicle_local_position", rclcpp::SensorDataQoS(),
        std::bind(&Gateway::pos_callback, this, std::placeholders::_1));
    // 订阅③：PX4 当前模式
    status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status", rclcpp::SensorDataQoS(),
        std::bind(&Gateway::status_callback, this, std::placeholders::_1));
    // 发布：心跳
    mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
        "/fmu/in/offboard_control_mode", 10);
    // 发布：设定值
    sp_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
        "/fmu/in/trajectory_setpoint", 10);
    // 定时器：50 ms，也就是 20 Hz
    timer_ = create_wall_timer(50ms, std::bind(&Gateway::timer_callback, this));
    //
    flags_sub_ = create_subscription<px4_msgs::msg::FailsafeFlags>(
    "/fmu/out/failsafe_flags", rclcpp::SensorDataQoS(),
    std::bind(&Gateway::flags_callback, this, std::placeholders::_1));
    //
    battery_sub_ = create_subscription<px4_msgs::msg::BatteryStatus>(
    "/fmu/out/battery_status", rclcpp::SensorDataQoS(),
    std::bind(&Gateway::battery_callback, this, std::placeholders::_1));
  }
//关于变量：
//cur_,飞机当前实际位置
//target_,上游要求的目标位置
//hold_,希望飞机保持的位置
private:
//枚举变量
enum class State {
  IDLE, //空闲状态
  PRESTREAM,//发送心跳和设定值
  HOLD, //悬停
  MISSION,//执行上游目标
  RELEASED, //停止传送，已放权
  FAULT//停止传送，监控异常
};
// ---------- 屎山代码重点关注 ----------//
//mode_参数:三个（shadow，Live，preview）
//status_：网关当前执行到了哪个阶段：
//in_offboard_：观察是否进入offboard模式
using SteadyClock = std::chrono::steady_clock;
using TimePoint = SteadyClock::time_point;
State state_{State::IDLE};
TimePoint pos_rx_{}, status_rx_{}, flags_rx_{}, battery_rx_{}, cmd_rx_{};
bool have_status_{false}, have_flags_{false}, have_battery_{false};
bool have_live_cmd_{false};
bool px4_failsafe_{false}, critical_flags_{false}, battery_valid_{false};
float battery_remaining_{0.0f}, heading_{0.0f}, hold_yaw_{0.0f};

rclcpp::Subscription<px4_msgs::msg::FailsafeFlags>::SharedPtr flags_sub_;
rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr battery_sub_;
static const char *state_name(State s) {
  switch (s) {
    case State::IDLE: return "IDLE";
    case State::PRESTREAM: return "PRESTREAM";
    case State::HOLD: return "HOLD";
    case State::MISSION: return "MISSION";
    case State::RELEASED: return "RELEASED";
    case State::FAULT: return "FAULT";
  }
  return "UNKNOWN";
}
void set_state(State next, const char *reason) {
  if (state_ == next) return;
  RCLCPP_WARN(get_logger(), "state %s -> %s: %s",
              state_name(state_), state_name(next), reason);
  state_ = next;
}
void stop_output(State next, const char *reason) {
  have_target_ = false;
  have_live_cmd_ = false;
  have_last_ = false;
  set_state(next, reason);
}
void enter_hold(const char *reason) {
  hold_ = cur_;
  hold_yaw_ = heading_;
  have_target_ = false;
  have_live_cmd_ = false;
  have_last_ = false;
  set_state(State::HOLD, reason);
}
bool recent(bool received, const TimePoint &rx,
            int64_t timeout_ms, const TimePoint &now) const {
  return received && timeout_ms > 0 &&
         now - rx <= std::chrono::milliseconds(timeout_ms);
}
const char *health_problem(const TimePoint &now) {
  const int64_t feedback_ms = get_parameter("feedback_timeout_ms").as_int();
  const int64_t battery_ms = get_parameter("battery_timeout_ms").as_int();
  if (!recent(have_pos_, pos_rx_, feedback_ms, now))
    return "R6 position missing, invalid or stale";
  if (!recent(have_status_, status_rx_, feedback_ms, now))
    return "R6 vehicle_status missing or stale";
  if (!recent(have_flags_, flags_rx_, feedback_ms, now))
    return "R6 failsafe_flags missing or stale";
  if (!recent(have_battery_, battery_rx_, battery_ms, now))
    return "R6 battery_status missing or stale";
  if (px4_failsafe_) return "R7 PX4 failsafe active";//PX4出现故障，包括（故障保护，手柄介入）
  if (critical_flags_) return "R7 critical failsafe flags";//内容无效，包括（角速度，位置，姿态，速度，电池，高度）
  if (!battery_valid_) return "R7 battery reading invalid";//无人机电池数据不可信
  const double minimum = get_parameter("battery_min").as_double();
  if (!std::isfinite(minimum) || minimum <= 0.0 || minimum >= 1.0)return "R7 invalid battery_min parameter";//电量手动配错拦截
  if (battery_remaining_ <= minimum) return "R7 battery below minimum";//电量过低拦截
  return "";
}
                             // ---------- validate大校验 ----------//
  Result validate(const geometry_msgs::msg::PoseStamped &m) {
    const double x = m.pose.position.x;
    const double y = m.pose.position.y;
    const double z = m.pose.position.z;
//R1:校验数据有效
    if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z))
    {
      return {false, "R1", "NaN or Inf"};
    }
//R2:获取对象，判断合规
    //get_parameter(“参数名”).as_类型
    const double fence = get_parameter("fence_xy").as_double();
    const double z_min = get_parameter("z_min").as_double();
    const double z_max = get_parameter("z_max").as_double();
    if (std::fabs(x) > fence || std::fabs(y) > fence)//绝对值大于设定的declare_paramenter，就false
      return {false, "R2", "outside horizontal fence"};
    if (z < z_min || z > z_max)//小于最小或者大于最大就false
      return {false, "R2", "outside altitude range"};
//R3：速度跳边
    const rclcpp::Time stamp(m.header.stamp, RCL_ROS_TIME);

    const double max_speed = get_parameter("max_speed").as_double();//获取对象
    const double max_jump = get_parameter("max_jump").as_double();//获取对象
    if (have_last_) {
      const double dt = (stamp - last_stamp_).seconds();
      if (dt > 1e-3)
      {
        const double dx = x - last_ok_.x, dy = y - last_ok_.y, dz = z - last_ok_.z;
        const double speed = std::sqrt(dx * dx + dy * dy + dz * dz) / dt;
        if (speed > max_speed) 
        return {false, "R3", "speed too high"};
      }
    } 
    else if (have_pos_) {
      const double dx = x - cur_.x, dy = y - cur_.y, dz = z - cur_.z;
      if (std::sqrt(dx * dx + dy * dy + dz * dz) > max_jump)
        return {false, "R3", "jump too large"};
    }

    // R4：时效 TTL（没带时间戳也会被拒）
    //时间戳=时间差，当前时间now-过去的时间
    if (m.header.stamp.sec == 0 && m.header.stamp.nanosec == 0)
    return {false, "R4", "missing stamp"};
    const double age_ms = (this->now() - stamp).seconds() * 1000.0;
    if (age_ms < 0.0) return {false, "R4", "future stamp"};
    if (age_ms > get_parameter("ttl_ms").as_int())
    return {false, "R4", "stale stamp"};
    if (have_last_ && stamp <= last_stamp_)
    return {false, "R4", "non-increasing stamp"};
    return {true, "", ""};
  }

//log_json函数：负责打印
  void log_json(const char *event, const std::string &mode, const std::string &rule,
                const std::string &reason, const geometry_msgs::msg::PoseStamped &m) {
    char buf[320];
    std::snprintf(buf, sizeof(buf),
        "{\"t\":%.3f,\"event\":\"%s\",\"mode\":\"%s\",\"rule\":\"%s\",\"reason\":\"%s\","
        "\"x\":%.2f,\"y\":%.2f,\"z\":%.2f}",
        this->now().seconds(), event, mode.c_str(), rule.c_str(), reason.c_str(),
        m.pose.position.x, m.pose.position.y, m.pose.position.z);
    if (std::string(event) == "reject")
    {
    RCLCPP_WARN(get_logger(), "%s", buf);
    }
    else 
    {
    RCLCPP_INFO(get_logger(), "%s", buf);
    }
  }

                       // ---------- 回调函数 ----------//
//cmd回调函数：判断当前处于什么parameter，三种（shadow，live，preview）
//关于*msg：
void cmd_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  const std::string mode = get_parameter("mode").as_string();
  if (mode == "Live") {
    if (state_ == State::RELEASED || state_ == State::FAULT) //停止发送任何指令阶段
    {
      log_json("reject", mode, "STATE",
               "output latched off; reset through preview", *msg);
      return;
    }
    if (!in_offboard_ ||(state_ != State::HOLD && state_ != State::MISSION)) //不是offboard或者不是悬停状态或者不是数据传给PX4阶段
    {
      log_json("reject", mode, "STATE", "waiting for Offboard HOLD", *msg);
      return;
    }
    const char *problem = health_problem(SteadyClock::now());
    if (problem[0] != '\0') {
      stop_output(State::FAULT, problem);
      log_json("reject", mode, "HEALTH", problem, *msg);
      return;
    }
  }
  const Result r = validate(*msg);
  if (!r.ok) 
  {
    log_json("reject", mode, r.rule, r.reason, *msg);
    return;
  }
  last_ok_ = {static_cast<float>(msg->pose.position.x),
              static_cast<float>(msg->pose.position.y),
              static_cast<float>(msg->pose.position.z)};
  last_stamp_ = rclcpp::Time(msg->header.stamp, RCL_ROS_TIME);
  have_last_ = true;
  if (mode == "Live") 
  {
    target_ = last_ok_;//更新目标值
    have_target_ = true;
    cmd_rx_ = SteadyClock::now();//保存有效指令的接受时间
    have_live_cmd_ = true;
    set_state(State::MISSION, "valid upstream command");//收到合法的上游指令，给PX4发target
    log_json("accept", mode, "", "target updated", *msg);
  } 
  else if 
  (mode == "shadow") 
  {
    log_json("shadow", mode, "", "would send", *msg);
  }
   else 
  {
    log_json("preview", mode, "", "valid", *msg);
  }
}
//订阅者的回调函数，负责获取当前位置：
void pos_callback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
  pos_rx_ = SteadyClock::now();
  cur_ = {msg->x, msg->y, msg->z};
  have_pos_ = msg->xy_valid && msg->z_valid &&
      std::isfinite(msg->x) && std::isfinite(msg->y) &&
      std::isfinite(msg->z) && std::isfinite(msg->heading);
  if (have_pos_) heading_ = msg->heading;
}

//订阅者的回调函数，负责获取当前状态：（观察是否是offboard）
void status_callback(const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
  status_rx_ = SteadyClock::now();
  have_status_ = true;
  in_offboard_ = msg->nav_state ==
      px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
  px4_failsafe_ = msg->failsafe;
  if (get_parameter("mode").as_string() != "Live") return;
  const bool controlling =
      state_ == State::HOLD || state_ == State::MISSION;
  if (controlling && !in_offboard_) //不是offboard并且处于（悬停或者或者接收到上游指令阶段）
  {
    stop_output(State::RELEASED, "R8 Offboard exited; control released");//是退出offboard阶段
    return;
  }
  if (state_ == State::PRESTREAM && in_offboard_) //是offboard阶段和预推流阶段
  {
    if (px4_failsafe_)//如果PX4底层错误
      stop_output(State::FAULT, "R7 PX4 failsafe active");
    else
      enter_hold("Offboard entered");
  }
}

//flag回调函数
void flags_callback(const px4_msgs::msg::FailsafeFlags::SharedPtr msg) {
  flags_rx_ = SteadyClock::now();
  have_flags_ = true;
  critical_flags_ =
      msg->angular_velocity_invalid || msg->attitude_invalid ||
      msg->local_altitude_invalid || msg->local_position_invalid ||
      msg->local_velocity_invalid || msg->battery_unhealthy ||
      msg->battery_low_remaining_time || msg->geofence_breached ||
      msg->fd_critical_failure || msg->fd_motor_failure;
}
//battery回调函数
void battery_callback(const px4_msgs::msg::BatteryStatus::SharedPtr msg) {
  battery_rx_ = SteadyClock::now();
  have_battery_ = true;
  battery_remaining_ = msg->remaining;
  battery_valid_ = msg->connected && std::isfinite(battery_remaining_) &&
                   battery_remaining_ >= 0.0f && battery_remaining_ <= 1.0f;
}

//定时器回调函数：负责判断是否可以把数据送入PX4飞控，最后一个回调函数
void timer_callback() {
  const std::string mode = get_parameter("mode").as_string();
  const auto snapshot_now = SteadyClock::now();
const int64_t feedback_ms =
    get_parameter("feedback_timeout_ms").as_int();
const int64_t battery_ms =
    get_parameter("battery_timeout_ms").as_int();
const char *snapshot_problem = health_problem(snapshot_now);

RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000,
    "{\"event\":\"snapshot\",\"mode\":\"%s\",\"state\":\"%s\","
    "\"in_offboard\":%s,"
    "\"pos_fresh\":%s,\"status_fresh\":%s,"
    "\"flags_fresh\":%s,\"battery_fresh\":%s,"
    "\"px4_failsafe\":%s,\"critical_flags\":%s,"
    "\"battery_valid\":%s,\"battery_remaining\":%.3f,"
    "\"have_target\":%s,\"have_live_cmd\":%s,"
    "\"health_problem\":\"%s\"}",
    mode.c_str(),
    state_name(state_),
    in_offboard_ ? "true" : "false",
    recent(have_pos_, pos_rx_, feedback_ms, snapshot_now)
        ? "true" : "false",
    recent(have_status_, status_rx_, feedback_ms, snapshot_now)
        ? "true" : "false",
    recent(have_flags_, flags_rx_, feedback_ms, snapshot_now)
        ? "true" : "false",
    recent(have_battery_, battery_rx_, battery_ms, snapshot_now)
        ? "true" : "false",
    px4_failsafe_ ? "true" : "false",
    critical_flags_ ? "true" : "false",
    battery_valid_ ? "true" : "false",
    std::isfinite(battery_remaining_)
        ? static_cast<double>(battery_remaining_) : -1.0,
    have_target_ ? "true" : "false",
    have_live_cmd_ ? "true" : "false",
    snapshot_problem);
  if (mode != "Live") {
    if (state_ != State::IDLE) {
      have_target_ = false;
      have_live_cmd_ = false;
      have_last_ = false;
      set_state(State::IDLE, "non-live; controller reset");
    }
    return;
  }
  if (state_ == State::RELEASED || state_ == State::FAULT) return;
  const auto now = SteadyClock::now();
  const char *problem = health_problem(now);
  if (problem[0] != '\0') {
    if (state_ == State::IDLE) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                          "waiting before output: %s", problem);
    } else {
      stop_output(State::FAULT, problem);
    }
    return;
  }
  //状态机：
  switch (state_) {
    case State::IDLE:
      if (in_offboard_) {
        stop_output(State::RELEASED, "already Offboard before gateway start");
        return;
      }
      hold_ = cur_;
      hold_yaw_ = heading_;
      have_target_ = false;
      have_live_cmd_ = false;
      have_last_ = false;
      set_state(State::PRESTREAM, "start prestream");
      break;
    case State::PRESTREAM:
      hold_ = cur_;
      hold_yaw_ = heading_;
      if (in_offboard_) enter_hold("Offboard entered");
      break;
    case State::MISSION: {
      if (!in_offboard_) {
        stop_output(State::RELEASED, "R8 Offboard exited");
        return;
      }
      const int64_t timeout_ms = get_parameter("cmd_timeout_ms").as_int();
      if (!recent(have_live_cmd_, cmd_rx_, timeout_ms, now))
        enter_hold("R5 upstream command timeout");
      break;
    }
    case State::HOLD:
      if (!in_offboard_) {
        stop_output(State::RELEASED, "R8 Offboard exited");
        return;
      }
      break;
    case State::RELEASED:
    case State::FAULT:
    return;
  }
  const uint64_t now_us = get_clock()->now().nanoseconds() / 1000;
  px4_msgs::msg::OffboardControlMode hb{};
  hb.timestamp = now_us;
  hb.position = true;
  const Vec3 &t = state_ == State::MISSION && have_target_ ? target_ : hold_;
  px4_msgs::msg::TrajectorySetpoint sp{};
  sp.timestamp = now_us;
  const float nan = std::nanf("");
  sp.position = {t.x, t.y, t.z};
  sp.velocity = {nan, nan, nan};
  sp.acceleration = {nan, nan, nan};
  sp.yaw = hold_yaw_;
  sp.yawspeed = nan;
  mode_pub_->publish(hb);
  if (in_offboard_) //官方明确要求：ROS 2 外部控制器只在 Offboard 模式发布设定值；OffboardControlMode 则需要在切入前开始持续发送，作为存活心跳。
  {
  sp_pub_->publish(sp);
  }
}
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr pos_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr sp_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  Vec3 cur_, hold_, target_,last_ok_;
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  bool have_pos_{false}, have_target_{false}, in_offboard_{false}, have_last_{false};
  bool have_hold_{false};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Gateway>());//将节点写成类（Gateway）
  rclcpp::shutdown();
  return 0;
}

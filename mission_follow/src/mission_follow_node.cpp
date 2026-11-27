#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <rclcpp/rclcpp.hpp>

namespace {

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

bool isFinite3(double a, double b, double c) {
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}

// PX4 VehicleAttitude quaternion order: q = [w, x, y, z] (FRD -> NED)
double yawFromPx4Quat(const std::array<float, 4> & q) {
  const double w = static_cast<double>(q[0]);
  const double x = static_cast<double>(q[1]);
  const double y = static_cast<double>(q[2]);
  const double z = static_cast<double>(q[3]);
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace

/**
 * mission_follow_node
 * -------------------
 * Strict architectural boundaries:
 *   1. NEVER modifies gateway/ and NEVER publishes any /fmu/in/* topic.
 *   2. Event-driven ONLY on /perception/marker: when marker disappears, stops
 *      publishing /gateway/cmd immediately (never repeats stale targets), so
 *      gateway R5 watchdog cleanly transitions MISSION -> HOLD.
 *   3. Preserves marker.header.stamp verbatim into /gateway/cmd (frame_id="ned"),
 *      so gateway R4 catches upstream camera/perception latency without knowing
 *      about the camera.
 */
class MissionFollowNode : public rclcpp::Node {
public:
  MissionFollowNode() : Node("mission_follow_node") {
    kp_xy_ = this->declare_parameter<double>("kp_xy", 0.80);
    kp_z_ = this->declare_parameter<double>("kp_z", 0.50);
    target_dist_m_ = this->declare_parameter<double>("target_dist_m", 1.00);
    max_offset_xy_m_ = this->declare_parameter<double>("max_offset_xy_m", 1.50);
    max_offset_z_m_ = this->declare_parameter<double>("max_offset_z_m", 1.00);
    lpf_alpha_ = clampVal(this->declare_parameter<double>("lpf_alpha", 0.35), 0.01, 1.0);
    min_depth_m_ = this->declare_parameter<double>("min_depth_m", 0.10);
    max_depth_m_ = this->declare_parameter<double>("max_depth_m", 6.00);
    reanchor_gap_s_ = this->declare_parameter<double>("reanchor_gap_s", 2.0);
    use_yaw_rotation_ = this->declare_parameter<bool>("use_yaw_rotation", true);

    pos_sub_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position",
      rclcpp::SensorDataQoS(),
      std::bind(&MissionFollowNode::onLocalPosition, this, std::placeholders::_1));

    att_sub_ = this->create_subscription<px4_msgs::msg::VehicleAttitude>(
      "/fmu/out/vehicle_attitude",
      rclcpp::SensorDataQoS(),
      std::bind(&MissionFollowNode::onAttitude, this, std::placeholders::_1));

    marker_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/perception/marker",
      rclcpp::QoS(10),
      std::bind(&MissionFollowNode::onMarker, this, std::placeholders::_1));

    // ONLY output topic: /gateway/cmd (strictly NO /fmu/in/* publishers)
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/gateway/cmd", rclcpp::QoS(10));

    RCLCPP_INFO(
      get_logger(),
      "{\"event\":\"startup\",\"kp_xy\":%.2f,\"kp_z\":%.2f,\"target_dist_m\":%.2f,"
      "\"max_offset_xy_m\":%.2f,\"max_offset_z_m\":%.2f,\"lpf_alpha\":%.2f}",
      kp_xy_, kp_z_, target_dist_m_, max_offset_xy_m_, max_offset_z_m_, lpf_alpha_);
  }

private:
  void onLocalPosition(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
    if (!msg->xy_valid || !msg->z_valid || !isFinite3(msg->x, msg->y, msg->z)) {
      return;
    }
    curr_n_ = static_cast<double>(msg->x);
    curr_e_ = static_cast<double>(msg->y);
    curr_d_ = static_cast<double>(msg->z);
    have_pos_ = true;
  }

  void onAttitude(const px4_msgs::msg::VehicleAttitude::SharedPtr msg) {
    if (!std::isfinite(msg->q[0]) || !std::isfinite(msg->q[1]) ||
        !std::isfinite(msg->q[2]) || !std::isfinite(msg->q[3])) {
      return;
    }
    curr_yaw_rad_ = yawFromPx4Quat(msg->q);
    have_att_ = true;
  }

  void logSkip(const std::string & reason, const rclcpp::Time & marker_stamp) {
    std::ostringstream oss;
    oss << "{\"event\":\"cmd_skip\",\"reason\":\"" << reason
        << "\",\"marker_stamp_ns\":" << marker_stamp.nanoseconds() << "}";
    RCLCPP_WARN(get_logger(), "%s", oss.str().c_str());
  }

  void onMarker(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    const rclcpp::Time marker_stamp(msg->header.stamp);
    const rclcpp::Time now = this->now();

    if (!have_pos_) {
      logSkip("no_valid_vehicle_local_position", marker_stamp);
      return;
    }

    const double cam_x = msg->pose.position.x;  // right (m)
    const double cam_y = msg->pose.position.y;  // down  (m)
    const double cam_z = msg->pose.position.z;  // forward (m)

    if (!isFinite3(cam_x, cam_y, cam_z)) {
      logSkip("non_finite_marker_pose", marker_stamp);
      return;
    }

    if (cam_z < min_depth_m_ || cam_z > max_depth_m_) {
      logSkip("marker_depth_out_of_range", marker_stamp);
      return;
    }

    // Re-anchor hover reference when starting follow or after a prolonged dropout
    const double rx_gap_s = have_last_rx_ ? (now - last_rx_time_).seconds() : 1e9;
    if (!have_anchor_ || rx_gap_s > reanchor_gap_s_) {
      anchor_n_ = curr_n_;
      anchor_e_ = curr_e_;
      anchor_d_ = curr_d_;
      have_anchor_ = true;
      filt_dn_ = 0.0;
      filt_de_ = 0.0;
      filt_dd_ = 0.0;
      RCLCPP_INFO(
        get_logger(),
        "{\"event\":\"anchor_set\",\"anchor_ned\":[%.3f,%.3f,%.3f],\"gap_s\":%.2f}",
        anchor_n_, anchor_e_, anchor_d_, std::min(rx_gap_s, 999.0));
    }
    last_rx_time_ = now;
    have_last_rx_ = true;

    // 1. OpenCV camera_optical (x=right, y=down, z=forward) -> front-mounted body FRD offset
    const double err_fwd = cam_z - target_dist_m_;
    const double err_right = cam_x;
    const double err_down = cam_y;

    // 2. Rotate horizontal body offset into PX4 local NED using current yaw
    const double yaw = (use_yaw_rotation_ && have_att_) ? curr_yaw_rad_ : 0.0;
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);
    const double raw_dn = kp_xy_ * (cy * err_fwd - sy * err_right);
    const double raw_de = kp_xy_ * (sy * err_fwd + cy * err_right);
    const double raw_dd = kp_z_ * err_down;

    // 3. Clamp offsets and apply first-order low-pass filter to prevent vision jitter tripping R3
    const double clamped_dn = clampVal(raw_dn, -max_offset_xy_m_, max_offset_xy_m_);
    const double clamped_de = clampVal(raw_de, -max_offset_xy_m_, max_offset_xy_m_);
    const double clamped_dd = clampVal(raw_dd, -max_offset_z_m_, max_offset_z_m_);

    filt_dn_ = lpf_alpha_ * clamped_dn + (1.0 - lpf_alpha_) * filt_dn_;
    filt_de_ = lpf_alpha_ * clamped_de + (1.0 - lpf_alpha_) * filt_de_;
    filt_dd_ = lpf_alpha_ * clamped_dd + (1.0 - lpf_alpha_) * filt_dd_;

    const double target_n = anchor_n_ + filt_dn_;
    const double target_e = anchor_e_ + filt_de_;
    const double target_d = anchor_d_ + filt_dd_;

    geometry_msgs::msg::PoseStamped cmd;
    // CRITICAL: Preserve marker's original capture timestamp verbatim for gateway R4 check!
    cmd.header.stamp = msg->header.stamp;
    cmd.header.frame_id = "ned";
    cmd.pose.position.x = target_n;
    cmd.pose.position.y = target_e;
    cmd.pose.position.z = target_d;
    cmd.pose.orientation.w = 1.0;
    cmd_pub_->publish(cmd);

    const double age_ms = (now - marker_stamp).seconds() * 1000.0;
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3)
        << "{\"event\":\"cmd_pub\""
        << ",\"marker_stamp_ns\":" << marker_stamp.nanoseconds()
        << ",\"age_ms\":" << std::setprecision(2) << age_ms
        << std::setprecision(3)
        << ",\"cam\":[" << cam_x << "," << cam_y << "," << cam_z << "]"
        << ",\"offset_ned\":[" << filt_dn_ << "," << filt_de_ << "," << filt_dd_ << "]"
        << ",\"target_ned\":[" << target_n << "," << target_e << "," << target_d << "]"
        << "}";
    RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());
  }

  // Parameters
  double kp_xy_{0.80};
  double kp_z_{0.50};
  double target_dist_m_{1.00};
  double max_offset_xy_m_{1.50};
  double max_offset_z_m_{1.00};
  double lpf_alpha_{0.35};
  double min_depth_m_{0.10};
  double max_depth_m_{6.00};
  double reanchor_gap_s_{2.0};
  bool use_yaw_rotation_{true};

  // Vehicle state
  bool have_pos_{false};
  double curr_n_{0.0};
  double curr_e_{0.0};
  double curr_d_{0.0};
  bool have_att_{false};
  double curr_yaw_rad_{0.0};

  // Follow anchor & filter state
  bool have_anchor_{false};
  double anchor_n_{0.0};
  double anchor_e_{0.0};
  double anchor_d_{0.0};
  double filt_dn_{0.0};
  double filt_de_{0.0};
  double filt_dd_{0.0};
  bool have_last_rx_{false};
  rclcpp::Time last_rx_time_{0, 0, RCL_ROS_TIME};

  // ROS interfaces
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr pos_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr att_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr marker_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr cmd_pub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MissionFollowNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

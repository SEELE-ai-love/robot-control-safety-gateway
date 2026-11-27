#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#if (CV_VERSION_MAJOR > 4) || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
#include <opencv2/objdetect/aruco_detector.hpp>
#define PERCEPTION_USE_ARUCO_DETECTOR_API 1
#else
#include <opencv2/aruco.hpp>
#define PERCEPTION_USE_ARUCO_DETECTOR_API 0
#endif

namespace {

struct Quaternion {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

Quaternion rotationMatrixToQuaternion(const cv::Mat & R) {
  const double m00 = R.at<double>(0, 0);
  const double m01 = R.at<double>(0, 1);
  const double m02 = R.at<double>(0, 2);
  const double m10 = R.at<double>(1, 0);
  const double m11 = R.at<double>(1, 1);
  const double m12 = R.at<double>(1, 2);
  const double m20 = R.at<double>(2, 0);
  const double m21 = R.at<double>(2, 1);
  const double m22 = R.at<double>(2, 2);

  Quaternion q;
  const double trace = m00 + m11 + m22;
  if (trace > 0.0) {
    const double s = 0.5 / std::sqrt(trace + 1.0);
    q.w = 0.25 / s;
    q.x = (m21 - m12) * s;
    q.y = (m02 - m20) * s;
    q.z = (m10 - m01) * s;
  } else if (m00 > m11 && m00 > m22) {
    const double s = 2.0 * std::sqrt(1.0 + m00 - m11 - m22);
    q.w = (m21 - m12) / s;
    q.x = 0.25 * s;
    q.y = (m01 + m10) / s;
    q.z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const double s = 2.0 * std::sqrt(1.0 + m11 - m00 - m22);
    q.w = (m02 - m20) / s;
    q.x = (m01 + m10) / s;
    q.y = 0.25 * s;
    q.z = (m12 + m21) / s;
  } else {
    const double s = 2.0 * std::sqrt(1.0 + m22 - m00 - m11);
    q.w = (m10 - m01) / s;
    q.x = (m02 + m20) / s;
    q.y = (m12 + m21) / s;
    q.z = 0.25 * s;
  }
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (norm > 1e-12) {
    q.x /= norm;
    q.y /= norm;
    q.z /= norm;
    q.w /= norm;
  }
  return q;
}

int parseArucoDictName(const std::string & name) {
  if (name == "DICT_4X4_50") return cv::aruco::DICT_4X4_50;
  if (name == "DICT_4X4_100") return cv::aruco::DICT_4X4_100;
  if (name == "DICT_4X4_250") return cv::aruco::DICT_4X4_250;
  if (name == "DICT_5X5_50") return cv::aruco::DICT_5X5_50;
  if (name == "DICT_5X5_100") return cv::aruco::DICT_5X5_100;
  if (name == "DICT_6X6_50") return cv::aruco::DICT_6X6_50;
  if (name == "DICT_6X6_250") return cv::aruco::DICT_6X6_250;
  if (name == "DICT_ARUCO_ORIGINAL") return cv::aruco::DICT_ARUCO_ORIGINAL;
  return cv::aruco::DICT_4X4_50;
}

double polygonArea(const std::vector<cv::Point2f> & pts) {
  if (pts.size() < 3) return 0.0;
  return std::abs(cv::contourArea(pts));
}

}  // namespace

class PerceptionNode : public rclcpp::Node {
public:
  PerceptionNode() : Node("perception_node") {
    // Declare required parameters
    device_index_ = this->declare_parameter<int>("device_index", 0);
    device_path_ = this->declare_parameter<std::string>("device_path", "");
    width_ = this->declare_parameter<int>("width", 640);
    height_ = this->declare_parameter<int>("height", 480);
    fps_ = this->declare_parameter<int>("fps", 30);
    fourcc_ = this->declare_parameter<std::string>("fourcc", "MJPG");
    marker_dict_name_ = this->declare_parameter<std::string>("marker_dict", "DICT_4X4_50");
    marker_size_m_ = this->declare_parameter<double>("marker_size_m", 0.15);
    target_marker_id_ = this->declare_parameter<int>("target_marker_id", -1);
    calibration_file_ = this->declare_parameter<std::string>("calibration_file", "");
    frame_id_ = this->declare_parameter<std::string>("frame_id", "camera_optical");
    artificial_delay_ms_ = this->declare_parameter<double>("artificial_delay_ms", 0.0);
    show_debug_view_ = this->declare_parameter<bool>("show_debug_view", false);
    test_video_path_ = this->declare_parameter<std::string>("test_video_path", "");
    test_video_loop_ = this->declare_parameter<bool>("test_video_loop", true);

    if (fourcc_.size() != 4) {
      RCLCPP_WARN(get_logger(), "Invalid fourcc '%s', forcing MJPG", fourcc_.c_str());
      fourcc_ = "MJPG";
    }

    initIntrinsics();
    initAruco();
    initMarkerObjectPoints();

    marker_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/perception/marker", rclcpp::QoS(1));
    stats_pub_ = this->create_publisher<std_msgs::msg::String>(
      "/perception/stats", rclcpp::QoS(10));

    stats_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&PerceptionNode::publishStats, this));

    running_.store(true);
    process_thread_ = std::thread(&PerceptionNode::processLoop, this);
    capture_thread_ = std::thread(&PerceptionNode::captureLoop, this);

    RCLCPP_INFO(
      get_logger(),
      "perception_node started | OpenCV=%s (new_aruco_api=%d) | %dx%d@%d (%s) | dict=%s size=%.3fm | calibrated=%s",
      CV_VERSION, PERCEPTION_USE_ARUCO_DETECTOR_API, width_, height_, fps_, fourcc_.c_str(),
      marker_dict_name_.c_str(), marker_size_m_, calibrated_ ? "true" : "false");
  }

  ~PerceptionNode() override {
    running_.store(false);
    frame_cv_.notify_all();
    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }
    if (process_thread_.joinable()) {
      process_thread_.join();
    }
  }

private:
  void initIntrinsics() {
    if (!calibration_file_.empty() && std::filesystem::exists(calibration_file_)) {
      try {
        cv::FileStorage fs(calibration_file_, cv::FileStorage::READ);
        if (fs.isOpened()) {
          fs["camera_matrix"] >> camera_matrix_;
          fs["distortion_coefficients"] >> dist_coeffs_;
          if (camera_matrix_.rows == 3 && camera_matrix_.cols == 3 && !dist_coeffs_.empty()) {
            camera_matrix_.convertTo(camera_matrix_, CV_64F);
            dist_coeffs_.convertTo(dist_coeffs_, CV_64F);
            calibrated_ = true;
            RCLCPP_INFO(get_logger(), "Loaded camera intrinsics from %s", calibration_file_.c_str());
            return;
          }
        }
      } catch (const cv::Exception & e) {
        RCLCPP_WARN(get_logger(), "Failed to parse calibration file %s: %s",
                    calibration_file_.c_str(), e.what());
      }
    }

    // Fallback approximate pinhole intrinsics when uncalibrated
    const double f = static_cast<double>(width_);
    const double cx = static_cast<double>(width_) * 0.5;
    const double cy = static_cast<double>(height_) * 0.5;
    camera_matrix_ = (cv::Mat_<double>(3, 3) <<
      f, 0.0, cx,
      0.0, f, cy,
      0.0, 0.0, 1.0);
    dist_coeffs_ = cv::Mat::zeros(1, 5, CV_64F);
    calibrated_ = false;
    RCLCPP_WARN(
      get_logger(),
      "Calibration file not provided/invalid ('%s'); using approximate intrinsics (fx=fy=%.1f). "
      "Run camera calibration before distance measurements!",
      calibration_file_.c_str(), f);
  }

  void initAruco() {
    const int dict_id = parseArucoDictName(marker_dict_name_);
#if PERCEPTION_USE_ARUCO_DETECTOR_API
    dictionary_ = cv::aruco::getPredefinedDictionary(dict_id);
    detector_params_ = cv::aruco::DetectorParameters();
    detector_params_.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    detector_params_.cornerRefinementWinSize = 5;
    detector_params_.cornerRefinementMaxIterations = 30;
    detector_params_.cornerRefinementMinAccuracy = 0.05;
    detector_ = std::make_unique<cv::aruco::ArucoDetector>(dictionary_, detector_params_);
#else
    dictionary_ = cv::aruco::getPredefinedDictionary(dict_id);
    detector_params_ = cv::aruco::DetectorParameters::create();
    detector_params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    detector_params_->cornerRefinementWinSize = 5;
    detector_params_->cornerRefinementMaxIterations = 30;
    detector_params_->cornerRefinementMinAccuracy = 0.05;
#endif
  }

  void initMarkerObjectPoints() {
    const float half = static_cast<float>(marker_size_m_ * 0.5);
    // OpenCV ArUco corner order: top-left, top-right, bottom-right, bottom-left
    obj_points_ = {
      cv::Point3f(-half,  half, 0.0f),
      cv::Point3f( half,  half, 0.0f),
      cv::Point3f( half, -half, 0.0f),
      cv::Point3f(-half, -half, 0.0f)
    };
  }

  bool openCapture(cv::VideoCapture & cap) {
    cap.release();
    if (!test_video_path_.empty()) {
      if (!cap.open(test_video_path_, cv::CAP_ANY)) {
        RCLCPP_ERROR(get_logger(), "Failed to open test_video_path: %s", test_video_path_.c_str());
        return false;
      }
      RCLCPP_INFO(get_logger(), "Opened offline test video: %s", test_video_path_.c_str());
      return true;
    }

    bool ok = false;
    if (!device_path_.empty()) {
      ok = cap.open(device_path_, cv::CAP_V4L2);
    } else {
      ok = cap.open(device_index_, cv::CAP_V4L2);
    }
    if (!ok || !cap.isOpened()) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *this->get_clock(), 2000,
        "Failed to open V4L2 camera (device_path='%s', device_index=%d)",
        device_path_.c_str(), device_index_);
      return false;
    }

    // Configure FOURCC=MJPG before width/height/fps (required by many UVC drivers)
    const int fourcc_code = cv::VideoWriter::fourcc(
      fourcc_[0], fourcc_[1], fourcc_[2], fourcc_[3]);
    cap.set(cv::CAP_PROP_FOURCC, fourcc_code);
    cap.set(cv::CAP_PROP_FRAME_WIDTH, width_);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
    cap.set(cv::CAP_PROP_FPS, fps_);
    cap.set(cv::CAP_PROP_BUFFERSIZE, 1);

    const int got_w = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH));
    const int got_h = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
    const double got_fps = cap.get(cv::CAP_PROP_FPS);
    RCLCPP_INFO(
      get_logger(),
      "Camera opened (V4L2): negotiated %dx%d @ %.1f fps (requested %dx%d @ %d %s)",
      got_w, got_h, got_fps, width_, height_, fps_, fourcc_.c_str());
    return true;
  }

  void captureLoop() {
    cv::VideoCapture cap;
    bool has_prev_grab = false;
    auto prev_grab_steady = std::chrono::steady_clock::now();
    const bool is_offline_video = !test_video_path_.empty();
    const auto offline_period = std::chrono::microseconds(
      fps_ > 0 ? (1000000 / fps_) : 33333);
    auto next_offline_tick = std::chrono::steady_clock::now();

    while (running_.load() && rclcpp::ok()) {
      if (!cap.isOpened()) {
        if (!openCapture(cap)) {
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
          continue;
        }
        has_prev_grab = false;
        next_offline_tick = std::chrono::steady_clock::now();
      }

      if (is_offline_video) {
        next_offline_tick += offline_period;
        std::this_thread::sleep_until(next_offline_tick);
      }

      if (!cap.grab()) {
        if (is_offline_video && test_video_loop_) {
          cap.set(cv::CAP_PROP_POS_FRAMES, 0);
          continue;
        }
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *this->get_clock(), 1000,
          "Camera grab() failed (camera unplugged or stream lost); retrying reopen...");
        cap.release();
        has_prev_grab = false;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        continue;
      }

      // CRITICAL REQUIREMENT #3: Capture ROS timestamp immediately after grab() returns
      const rclcpp::Time capture_stamp = this->now();
      const auto grab_steady = std::chrono::steady_clock::now();

      cv::Mat frame;
      if (!cap.retrieve(frame) || frame.empty()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *this->get_clock(), 1000,
          "Camera retrieve() returned empty frame");
        continue;
      }

      // Update inter-frame capture interval stats
      {
        std::lock_guard<std::mutex> lk(stats_mutex_);
        ++window_frames_captured_;
        if (has_prev_grab) {
          const double dt_ms =
            std::chrono::duration<double, std::milli>(grab_steady - prev_grab_steady).count();
          window_dt_ms_.push_back(dt_ms);
        }
      }
      prev_grab_steady = grab_steady;
      has_prev_grab = true;

      // Single-slot latest-frame handoff: overwrite any unread frame (drop old frames)
      {
        std::lock_guard<std::mutex> lk(frame_mutex_);
        if (has_new_frame_) {
          std::lock_guard<std::mutex> slk(stats_mutex_);
          ++window_dropped_frames_;
        }
        latest_frame_ = std::move(frame);
        latest_stamp_ = capture_stamp;
        has_new_frame_ = true;
      }
      frame_cv_.notify_one();
    }
    cap.release();
  }

  void processLoop() {
    cv::Mat gray;
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;

    while (running_.load() && rclcpp::ok()) {
      cv::Mat work_frame;
      rclcpp::Time work_stamp;
      {
        std::unique_lock<std::mutex> lk(frame_mutex_);
        frame_cv_.wait(lk, [this]() {
          return !running_.load() || has_new_frame_;
        });
        if (!running_.load()) {
          break;
        }
        work_frame = std::move(latest_frame_);
        work_stamp = latest_stamp_;
        has_new_frame_ = false;
      }

      if (work_frame.empty()) {
        continue;
      }

      const auto t_proc_start = std::chrono::steady_clock::now();

      if (work_frame.channels() == 3) {
        cv::cvtColor(work_frame, gray, cv::COLOR_BGR2GRAY);
      } else if (work_frame.channels() == 4) {
        cv::cvtColor(work_frame, gray, cv::COLOR_BGRA2GRAY);
      } else {
        gray = work_frame;
      }

      ids.clear();
      corners.clear();
#if PERCEPTION_USE_ARUCO_DETECTOR_API
      detector_->detectMarkers(gray, corners, ids);
#else
      cv::aruco::detectMarkers(gray, dictionary_, corners, ids, detector_params_);
#endif

      int selected_idx = -1;
      if (!ids.empty()) {
        if (target_marker_id_ >= 0) {
          for (size_t i = 0; i < ids.size(); ++i) {
            if (ids[i] == target_marker_id_) {
              selected_idx = static_cast<int>(i);
              break;
            }
          }
        } else {
          double best_area = -1.0;
          for (size_t i = 0; i < corners.size(); ++i) {
            const double area = polygonArea(corners[i]);
            if (area > best_area) {
              best_area = area;
              selected_idx = static_cast<int>(i);
            }
          }
        }
      }

      bool published = false;
      cv::Vec3d pub_rvec(0.0, 0.0, 0.0), pub_tvec(0.0, 0.0, 0.0);
      int pub_id = -1;
      if (selected_idx >= 0) {
        cv::Vec3d rvec, tvec;
        const bool pnp_ok = cv::solvePnP(
          obj_points_,
          corners[static_cast<size_t>(selected_idx)],
          camera_matrix_,
          dist_coeffs_,
          rvec,
          tvec,
          false,
          cv::SOLVEPNP_IPPE_SQUARE);

        if (pnp_ok &&
            std::isfinite(tvec[0]) && std::isfinite(tvec[1]) && std::isfinite(tvec[2]) &&
            tvec[2] > 0.0) {
          cv::Mat rot_mat;
          cv::Rodrigues(rvec, rot_mat);
          const Quaternion q = rotationMatrixToQuaternion(rot_mat);

          geometry_msgs::msg::PoseStamped msg;
          rclcpp::Time out_stamp = work_stamp;
          if (artificial_delay_ms_ > 0.0) {
            const auto delay_ns = static_cast<int64_t>(artificial_delay_ms_ * 1e6);
            out_stamp = work_stamp - rclcpp::Duration::from_nanoseconds(delay_ns);
          }
          msg.header.stamp = out_stamp;
          msg.header.frame_id = frame_id_;
          msg.pose.position.x = tvec[0];
          msg.pose.position.y = tvec[1];
          msg.pose.position.z = tvec[2];
          msg.pose.orientation.x = q.x;
          msg.pose.orientation.y = q.y;
          msg.pose.orientation.z = q.z;
          msg.pose.orientation.w = q.w;
          marker_pub_->publish(msg);
          published = true;
          pub_rvec = rvec;
          pub_tvec = tvec;
          pub_id = ids[static_cast<size_t>(selected_idx)];
        }
      }
      // REQUIREMENT #4: When no marker is detected, publish NOTHING (never repeat previous pose).

      const double proc_ms =
        std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - t_proc_start).count();

      if (show_debug_view_) {
        cv::Mat vis = work_frame.clone();
        if (!ids.empty()) {
          cv::aruco::drawDetectedMarkers(vis, corners, ids);
        }
        std::ostringstream overlay;
        overlay << std::fixed << std::setprecision(2);
        if (published) {
          cv::drawFrameAxes(
            vis, camera_matrix_, dist_coeffs_, pub_rvec, pub_tvec,
            static_cast<float>(marker_size_m_ * 0.6));
          overlay << "ID=" << pub_id
                  << " | X=" << pub_tvec[0] << " Y=" << pub_tvec[1]
                  << " Z=" << pub_tvec[2] << "m | " << proc_ms << "ms";
        } else {
          overlay << "NO MARKER | proc=" << proc_ms << "ms";
        }
        cv::putText(
          vis, overlay.str(), cv::Point(10, 28),
          cv::FONT_HERSHEY_SIMPLEX, 0.60,
          published ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 165, 255), 2);
        cv::imshow("Perception Debug View", vis);
        cv::waitKey(1);
      }

      {
        std::lock_guard<std::mutex> slk(stats_mutex_);
        ++window_frames_processed_;
        if (published) {
          ++window_detections_;
        }
        window_proc_ms_.push_back(proc_ms);
      }
    }
  }

  void publishStats() {
    std::vector<double> dt_copy;
    std::vector<double> proc_copy;
    uint64_t captured = 0;
    uint64_t processed = 0;
    uint64_t dropped = 0;
    uint64_t detections = 0;

    {
      std::lock_guard<std::mutex> lk(stats_mutex_);
      dt_copy.swap(window_dt_ms_);
      proc_copy.swap(window_proc_ms_);
      captured = window_frames_captured_;
      processed = window_frames_processed_;
      dropped = window_dropped_frames_;
      detections = window_detections_;
      window_frames_captured_ = 0;
      window_frames_processed_ = 0;
      window_dropped_frames_ = 0;
      window_detections_ = 0;
    }

    double dt_mean = 0.0, dt_std = 0.0, dt_max = 0.0, fps = 0.0;
    if (!dt_copy.empty()) {
      double sum = 0.0;
      for (double v : dt_copy) {
        sum += v;
        if (v > dt_max) dt_max = v;
      }
      dt_mean = sum / static_cast<double>(dt_copy.size());
      double sq_sum = 0.0;
      for (double v : dt_copy) {
        const double d = v - dt_mean;
        sq_sum += d * d;
      }
      dt_std = std::sqrt(sq_sum / static_cast<double>(dt_copy.size()));
      if (dt_mean > 1e-6) {
        fps = 1000.0 / dt_mean;
      }
    }

    double proc_mean = 0.0, proc_max = 0.0;
    if (!proc_copy.empty()) {
      double sum = 0.0;
      for (double v : proc_copy) {
        sum += v;
        if (v > proc_max) proc_max = v;
      }
      proc_mean = sum / static_cast<double>(proc_copy.size());
    }

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "{"
        << "\"fps\":" << fps << ","
        << "\"dt_mean_ms\":" << dt_mean << ","
        << "\"dt_std_ms\":" << dt_std << ","
        << "\"dt_max_ms\":" << dt_max << ","
        << "\"proc_ms\":" << proc_mean << ","
        << "\"proc_max_ms\":" << proc_max << ","
        << "\"frames_captured\":" << captured << ","
        << "\"frames_processed\":" << processed << ","
        << "\"dropped_frames\":" << dropped << ","
        << "\"detections\":" << detections << ","
        << "\"calibrated\":" << (calibrated_ ? "true" : "false") << ","
        << "\"opencv\":\"" << CV_VERSION << "\""
        << "}";

    std_msgs::msg::String msg;
    msg.data = oss.str();
    stats_pub_->publish(msg);
  }

  // Parameters
  int device_index_{0};
  std::string device_path_;
  int width_{640};
  int height_{480};
  int fps_{30};
  std::string fourcc_{"MJPG"};
  std::string marker_dict_name_{"DICT_4X4_50"};
  double marker_size_m_{0.15};
  int target_marker_id_{-1};
  std::string calibration_file_;
  std::string frame_id_{"camera_optical"};
  double artificial_delay_ms_{0.0};
  bool show_debug_view_{false};
  std::string test_video_path_;
  bool test_video_loop_{true};

  // Camera calibration & ArUco
  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;
  bool calibrated_{false};
  std::vector<cv::Point3f> obj_points_;

#if PERCEPTION_USE_ARUCO_DETECTOR_API
  cv::aruco::Dictionary dictionary_;
  cv::aruco::DetectorParameters detector_params_;
  std::unique_ptr<cv::aruco::ArucoDetector> detector_;
#else
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> detector_params_;
#endif

  // ROS 2 publishers & timer
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr marker_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_pub_;
  rclcpp::TimerBase::SharedPtr stats_timer_;

  // Capture -> Process single-slot latest-frame handoff
  std::atomic<bool> running_{false};
  std::thread capture_thread_;
  std::thread process_thread_;
  std::mutex frame_mutex_;
  std::condition_variable frame_cv_;
  cv::Mat latest_frame_;
  rclcpp::Time latest_stamp_{0, 0, RCL_ROS_TIME};
  bool has_new_frame_{false};

  // 1-second rolling stats
  std::mutex stats_mutex_;
  std::vector<double> window_dt_ms_;
  std::vector<double> window_proc_ms_;
  uint64_t window_frames_captured_{0};
  uint64_t window_frames_processed_{0};
  uint64_t window_dropped_frames_{0};
  uint64_t window_detections_{0};
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PerceptionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

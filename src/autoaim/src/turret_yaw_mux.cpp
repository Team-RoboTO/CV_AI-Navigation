#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

// Runtime ROS log gate. Launch files default enable_ros_logs=false in
// competition; these wrappers avoid entering RCLCPP_* macros at all when the
// flag is off, while keeping the original log call sites maintainable.
#define AA_RCLCPP_LOG_IF(enabled, macro_name, ...) \
  do { \
    if (enabled) { \
      macro_name(__VA_ARGS__); \
    } \
  } while (0)
#define AA_RCLCPP_DEBUG(enabled, ...) AA_RCLCPP_LOG_IF(enabled, RCLCPP_DEBUG, __VA_ARGS__)
#define AA_RCLCPP_INFO(enabled, ...) AA_RCLCPP_LOG_IF(enabled, RCLCPP_INFO, __VA_ARGS__)
#define AA_RCLCPP_WARN(enabled, ...) AA_RCLCPP_LOG_IF(enabled, RCLCPP_WARN, __VA_ARGS__)
#define AA_RCLCPP_ERROR(enabled, ...) AA_RCLCPP_LOG_IF(enabled, RCLCPP_ERROR, __VA_ARGS__)
#define AA_RCLCPP_FATAL(enabled, ...) AA_RCLCPP_LOG_IF(enabled, RCLCPP_FATAL, __VA_ARGS__)
#define AA_RCLCPP_INFO_THROTTLE(enabled, ...) AA_RCLCPP_LOG_IF(enabled, RCLCPP_INFO_THROTTLE, __VA_ARGS__)
#define AA_RCLCPP_WARN_THROTTLE(enabled, ...) AA_RCLCPP_LOG_IF(enabled, RCLCPP_WARN_THROTTLE, __VA_ARGS__)

class TurretYawMux : public rclcpp::Node
{
public:
  TurretYawMux()
  : Node("turret_yaw_mux")
  {
    cv_cmd_topic_ = declare_parameter<std::string>("cv_cmd_topic", "/cmd_vel_AI");
    detection_topic_ = declare_parameter<std::string>("detection_topic", "/detector/armors");
    micro_status_topic_ = declare_parameter<std::string>("micro_status_topic", "/micro_status");
    output_topic_ = declare_parameter<std::string>("output_topic", "/turret/cmd");
    // Runtime log gate for the sentry mux. False skips AA_RCLCPP_* wrappers
    // entirely and does not affect /turret/cmd arbitration.
    enable_ros_logs_ = declare_parameter<bool>("enable_ros_logs", false);

    idle_target_topic_ = declare_parameter<std::string>("idle_target_topic", "/turret/idle_target");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");

    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 50.0);

    detection_timeout_sec_ = declare_parameter<double>("detection_timeout", 0.50);
    cv_cmd_timeout_sec_ = declare_parameter<double>("cv_cmd_timeout", 0.50);
    min_detection_score_ = declare_parameter<double>("min_detection_score", 0.12);
    tf_timeout_sec_ = declare_parameter<double>("tf_timeout", 0.05);

    valid_class_ids_ = declare_parameter<std::vector<std::string>>(
      "valid_class_ids",
      std::vector<std::string>{"0", "2"});

    target_classes_from_micro_status_ = declare_parameter<bool>(
      "target_classes_from_micro_status", true);
    target_color_status_index_ = declare_parameter<int>("target_color_status_index", 4);
    micro_color_target_classes_ = declare_parameter<std::vector<std::string>>(
      "micro_color_target_classes",
      std::vector<std::string>{"0", "2"});

    use_idle_target_when_no_detection_ = declare_parameter<bool>(
      "use_idle_target_when_no_detection", true);
    freeze_when_no_detection_ = declare_parameter<bool>(
      "freeze_when_no_detection", true);

    // --- SCAN (search) mode when no detection ---
    // Sweeps +/- scan_amplitude_deg around the yaw captured at startup
    // (initial pose). After scan_spin_timeout seconds without any valid
    // detection it performs one full 360 deg spin, then resumes the sweep.
    // Priority when active: CV > SCAN > IDLE_TARGET > FREEZE.
    enable_scan_when_no_detection_ = declare_parameter<bool>(
      "enable_scan_when_no_detection", false);
    scan_amplitude_deg_ = declare_parameter<double>("scan_amplitude_deg", 60.0);
    scan_yaw_rate_deg_s_ = declare_parameter<double>("scan_yaw_rate_deg_s", 30.0);
    scan_spin_timeout_sec_ = declare_parameter<double>("scan_spin_timeout", 15.0);
    scan_spin_rate_deg_s_ = declare_parameter<double>("scan_spin_rate_deg_s", 30.0);
    scan_spin_direction_ = declare_parameter<double>("scan_spin_direction", 1.0);
    // Applied once, when the initial micro yaw is captured.
    scan_center_offset_deg_ = declare_parameter<double>("scan_center_offset_deg", 0.0);
    // "hold_entry" freezes the pitch measured when SCAN starts,
    // "static" uses scan_pitch_static.
    scan_pitch_mode_ = declare_parameter<std::string>("scan_pitch_mode", "hold_entry");
    scan_pitch_static_ = declare_parameter<double>("scan_pitch_static", 0.0);

    // SCAN arming gate: the loop starts only when /micro_status reports the
    // in-match game progress value for at least scan_match_start_delay
    // seconds. Before that the scan state machine stays INACTIVE (no command
    // accumulates while the robot is in manual / preparation).
    scan_require_match_ = declare_parameter<bool>("scan_require_match", true);
    scan_game_progress_index_ = declare_parameter<int>("scan_game_progress_index", 5);
    scan_match_progress_value_ = declare_parameter<int>("scan_match_progress_value", 4);
    scan_match_start_delay_sec_ = declare_parameter<double>("scan_match_start_delay", 10.0);

    // "match_start": the sweep center is the yaw the turret has when the
    // scan first arms (match start + delay). "boot": the yaw captured at the
    // very first /micro_status after boot.
    scan_center_source_ = declare_parameter<std::string>("scan_center_source", "match_start");

    // Watchdog: if the turret is not following the scan command by more than
    // this (micro still in manual, turret pipeline disabled, ...), re-seed
    // the command from the actual micro yaw instead of running away.
    // 0 disables.
    scan_follow_error_limit_deg_ = declare_parameter<double>(
      "scan_follow_error_limit_deg", 45.0);

    yaw_sign_ = declare_parameter<double>("yaw_sign", 1.0);
    yaw_zero_offset_ = declare_parameter<double>("yaw_zero_offset", 0.0);

    idle_yaw_rate_limit_ = declare_parameter<double>("idle_yaw_rate_limit", 1.50);
    idle_recompute_period_sec_ = declare_parameter<double>("idle_recompute_period", 0.10);
    idle_yaw_deadband_ = declare_parameter<double>("idle_yaw_deadband", 0.03);

    idle_pitch_mode_ = declare_parameter<std::string>("idle_pitch_mode", "hold_last_micro");
    idle_pitch_static_ = declare_parameter<double>("idle_pitch_static", -0.115);
    idle_pitch_sign_ = declare_parameter<double>("idle_pitch_sign", 1.0);
    idle_pitch_zero_offset_ = declare_parameter<double>("idle_pitch_zero_offset", -0.115);
    idle_target_z_ = declare_parameter<double>("idle_target_z", 0.42);
    use_idle_point_z_ = declare_parameter<bool>("use_idle_point_z", false);
    gimbal_height_ = declare_parameter<double>("gimbal_height", 0.42);

    use_default_idle_target_ = declare_parameter<bool>("use_default_idle_target", false);
    default_idle_target_x_ = declare_parameter<double>("default_idle_target_x", 6.0);
    default_idle_target_y_ = declare_parameter<double>("default_idle_target_y", 4.0);
    default_idle_target_z_ = declare_parameter<double>("default_idle_target_z", 0.42);

    target_reset_distance_ = declare_parameter<double>("target_reset_distance", 0.50);

    valid_class_set_ = makeClassSet(valid_class_ids_);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    cv_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cv_cmd_topic_,
      10,
      std::bind(&TurretYawMux::onCvCmd, this, std::placeholders::_1));

    detection_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
      detection_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&TurretYawMux::onDetections, this, std::placeholders::_1));

    micro_status_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      micro_status_topic_,
      10,
      std::bind(&TurretYawMux::onMicroStatus, this, std::placeholders::_1));

    idle_target_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      idle_target_topic_,
      10,
      std::bind(&TurretYawMux::onIdleTarget, this, std::placeholders::_1));

    turret_cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      output_topic_,
      10);

    const double safe_rate = std::max(1.0, publish_rate_hz_);
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / safe_rate));

    timer_ = create_wall_timer(
      period,
      std::bind(&TurretYawMux::onTimer, this));

    parameter_callback_handle_ = add_on_set_parameters_callback(
      std::bind(&TurretYawMux::onSetParameters, this, std::placeholders::_1));

    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "turret_yaw_mux started");
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  cv_cmd_topic: %s", cv_cmd_topic_.c_str());
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  detection_topic: %s", detection_topic_.c_str());
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  micro_status_topic: %s", micro_status_topic_.c_str());
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  idle_target_topic: %s", idle_target_topic_.c_str());
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  output_topic: %s", output_topic_.c_str());
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  map_frame: %s", map_frame_.c_str());
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  base_frame: %s", base_frame_.c_str());
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  detection_timeout: %.3f", detection_timeout_sec_);
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  cv_cmd_timeout: %.3f", cv_cmd_timeout_sec_);
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  min_detection_score: %.3f", min_detection_score_);
    AA_RCLCPP_INFO(enable_ros_logs_,
      get_logger(),
      "  target_classes_from_micro_status: %s",
      target_classes_from_micro_status_ ? "true" : "false");
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  target_color_status_index: %d", target_color_status_index_);
    AA_RCLCPP_INFO(enable_ros_logs_,
      get_logger(),
      "  use_idle_target_when_no_detection: %s",
      use_idle_target_when_no_detection_ ? "true" : "false");
    AA_RCLCPP_INFO(enable_ros_logs_,
      get_logger(),
      "  freeze_when_no_detection fallback: %s",
      freeze_when_no_detection_ ? "true" : "false");
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  yaw_sign: %.3f", yaw_sign_);
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  yaw_zero_offset: %.3f", yaw_zero_offset_);
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  idle_yaw_rate_limit: %.3f", idle_yaw_rate_limit_);
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  idle_recompute_period: %.3f", idle_recompute_period_sec_);
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  idle_yaw_deadband: %.3f", idle_yaw_deadband_);
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  target_reset_distance: %.3f", target_reset_distance_);
    AA_RCLCPP_INFO(enable_ros_logs_,
      get_logger(),
      "  enable_scan_when_no_detection: %s",
      enable_scan_when_no_detection_ ? "true" : "false");
    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(),
      "  scan: amp=%.1f deg, sweep=%.1f deg/s, spin_timeout=%.1f s, spin=%.1f deg/s, dir=%.0f",
      scan_amplitude_deg_, scan_yaw_rate_deg_s_, scan_spin_timeout_sec_,
      scan_spin_rate_deg_s_, scan_spin_direction_);
    logValidClasses();
  }

private:
  static std::unordered_set<std::string> makeClassSet(
    const std::vector<std::string> & ids)
  {
    std::unordered_set<std::string> out;

    for (const auto & id : ids) {
      out.insert(id);
    }

    return out;
  }

  static double clampAbs(double v, double limit)
  {
    if (limit <= 0.0) {
      return v;
    }

    if (v > limit) {
      return limit;
    }

    if (v < -limit) {
      return -limit;
    }

    return v;
  }

  static double sqr(double x)
  {
    return x * x;
  }

  void logValidClasses()
  {
    std::string classes;

    for (size_t i = 0; i < valid_class_ids_.size(); ++i) {
      classes += valid_class_ids_[i];

      if (i + 1 < valid_class_ids_.size()) {
        classes += ", ";
      }
    }

    AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "  valid_class_ids: [%s]", classes.c_str());
  }

  static double deg2rad(double deg)
  {
    return deg * std::acos(-1.0) / 180.0;
  }

  // Moves value toward target by at most max_step. Returns true when the
  // target has been reached exactly.
  static bool stepToward(double & value, double target, double max_step)
  {
    if (max_step <= 0.0) {
      return value == target;
    }

    const double diff = target - value;

    if (std::abs(diff) <= max_step) {
      value = target;
      return true;
    }

    value += (diff > 0.0) ? max_step : -max_step;
    return false;
  }

  void resetIdleUnwrap()
  {
    have_last_desired_internal_yaw_ = false;
    last_desired_internal_yaw_unwrapped_ = 0.0;
    have_idle_command_ = false;
  }

  void resetScan()
  {
    // Keeps the captured scan center (the startup pose reference); only the
    // sweep/spin state machine restarts on the next detection loss.
    scan_phase_ = ScanPhase::INACTIVE;
  }

  rcl_interfaces::msg::SetParametersResult onSetParameters(
    const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto & param : params) {
      const auto & name = param.get_name();

      if (name == "detection_timeout") {
        const double v = param.as_double();

        if (v <= 0.0) {
          result.successful = false;
          result.reason = "detection_timeout must be > 0";
          return result;
        }

        detection_timeout_sec_ = v;
      }
      else if (name == "cv_cmd_timeout") {
        const double v = param.as_double();

        if (v <= 0.0) {
          result.successful = false;
          result.reason = "cv_cmd_timeout must be > 0";
          return result;
        }

        cv_cmd_timeout_sec_ = v;
      }
      else if (name == "min_detection_score") {
        const double v = param.as_double();

        if (v < 0.0 || v > 1.0) {
          result.successful = false;
          result.reason = "min_detection_score must be in [0, 1]";
          return result;
        }

        min_detection_score_ = v;
      }
      else if (name == "tf_timeout") {
        const double v = param.as_double();

        if (v <= 0.0) {
          result.successful = false;
          result.reason = "tf_timeout must be > 0";
          return result;
        }

        tf_timeout_sec_ = v;
      }
      else if (name == "valid_class_ids") {
        valid_class_ids_ = param.as_string_array();
        valid_class_set_ = makeClassSet(valid_class_ids_);
        logValidClasses();
      }
      else if (name == "target_classes_from_micro_status") {
        target_classes_from_micro_status_ = param.as_bool();
      }
      else if (name == "target_color_status_index") {
        target_color_status_index_ = param.as_int();
      }
      else if (name == "micro_color_target_classes") {
        micro_color_target_classes_ = param.as_string_array();
      }
      else if (name == "use_idle_target_when_no_detection") {
        use_idle_target_when_no_detection_ = param.as_bool();
        resetIdleUnwrap();
      }
      else if (name == "freeze_when_no_detection") {
        freeze_when_no_detection_ = param.as_bool();
      }
      else if (name == "yaw_sign") {
        yaw_sign_ = param.as_double();
        resetIdleUnwrap();
      }
      else if (name == "yaw_zero_offset") {
        yaw_zero_offset_ = param.as_double();
        resetIdleUnwrap();
      }
      else if (name == "idle_yaw_rate_limit") {
        idle_yaw_rate_limit_ = param.as_double();
      }
      else if (name == "idle_recompute_period") {
        const double v = param.as_double();

        if (v <= 0.0) {
          result.successful = false;
          result.reason = "idle_recompute_period must be > 0";
          return result;
        }

        idle_recompute_period_sec_ = v;
      }
      else if (name == "idle_yaw_deadband") {
        const double v = param.as_double();

        if (v < 0.0) {
          result.successful = false;
          result.reason = "idle_yaw_deadband must be >= 0";
          return result;
        }

        idle_yaw_deadband_ = v;
      }
      else if (name == "idle_pitch_mode") {
        idle_pitch_mode_ = param.as_string();
        have_idle_command_ = false;
      }
      else if (name == "idle_pitch_static") {
        idle_pitch_static_ = param.as_double();
        have_idle_command_ = false;
      }
      else if (name == "idle_pitch_sign") {
        idle_pitch_sign_ = param.as_double();
        have_idle_command_ = false;
      }
      else if (name == "idle_pitch_zero_offset") {
        idle_pitch_zero_offset_ = param.as_double();
        have_idle_command_ = false;
      }
      else if (name == "idle_target_z") {
        idle_target_z_ = param.as_double();
        have_idle_command_ = false;
      }
      else if (name == "use_idle_point_z") {
        use_idle_point_z_ = param.as_bool();
        have_idle_command_ = false;
      }
      else if (name == "gimbal_height") {
        gimbal_height_ = param.as_double();
        have_idle_command_ = false;
      }
      else if (name == "use_default_idle_target") {
        use_default_idle_target_ = param.as_bool();
        resetIdleUnwrap();
      }
      else if (name == "default_idle_target_x") {
        default_idle_target_x_ = param.as_double();
        resetIdleUnwrap();
      }
      else if (name == "default_idle_target_y") {
        default_idle_target_y_ = param.as_double();
        resetIdleUnwrap();
      }
      else if (name == "default_idle_target_z") {
        default_idle_target_z_ = param.as_double();
        resetIdleUnwrap();
      }
      else if (name == "target_reset_distance") {
        const double v = param.as_double();

        if (v < 0.0) {
          result.successful = false;
          result.reason = "target_reset_distance must be >= 0";
          return result;
        }

        target_reset_distance_ = v;
      }
      else if (name == "enable_scan_when_no_detection") {
        enable_scan_when_no_detection_ = param.as_bool();

        if (!enable_scan_when_no_detection_) {
          resetScan();
        }
      }
      else if (name == "scan_amplitude_deg") {
        const double v = param.as_double();

        if (v < 0.0) {
          result.successful = false;
          result.reason = "scan_amplitude_deg must be >= 0";
          return result;
        }

        scan_amplitude_deg_ = v;
      }
      else if (name == "scan_yaw_rate_deg_s") {
        const double v = param.as_double();

        if (v <= 0.0) {
          result.successful = false;
          result.reason = "scan_yaw_rate_deg_s must be > 0";
          return result;
        }

        scan_yaw_rate_deg_s_ = v;
      }
      else if (name == "scan_spin_timeout") {
        const double v = param.as_double();

        if (v <= 0.0) {
          result.successful = false;
          result.reason = "scan_spin_timeout must be > 0";
          return result;
        }

        scan_spin_timeout_sec_ = v;
      }
      else if (name == "scan_spin_rate_deg_s") {
        const double v = param.as_double();

        if (v <= 0.0) {
          result.successful = false;
          result.reason = "scan_spin_rate_deg_s must be > 0";
          return result;
        }

        scan_spin_rate_deg_s_ = v;
      }
      else if (name == "scan_spin_direction") {
        scan_spin_direction_ = param.as_double();
      }
      else if (name == "scan_pitch_mode") {
        scan_pitch_mode_ = param.as_string();
      }
      else if (name == "scan_pitch_static") {
        scan_pitch_static_ = param.as_double();
      }
      else if (name == "scan_require_match") {
        scan_require_match_ = param.as_bool();
      }
      else if (name == "scan_game_progress_index") {
        scan_game_progress_index_ = param.as_int();
      }
      else if (name == "scan_match_progress_value") {
        scan_match_progress_value_ = param.as_int();
      }
      else if (name == "scan_match_start_delay") {
        const double v = param.as_double();

        if (v < 0.0) {
          result.successful = false;
          result.reason = "scan_match_start_delay must be >= 0";
          return result;
        }

        scan_match_start_delay_sec_ = v;
      }
      else if (name == "scan_center_source") {
        scan_center_source_ = param.as_string();
        // Re-capture the center at the next arming with the new source.
        have_scan_center_ = false;
        resetScan();
      }
      else if (name == "scan_follow_error_limit_deg") {
        const double v = param.as_double();

        if (v < 0.0) {
          result.successful = false;
          result.reason = "scan_follow_error_limit_deg must be >= 0";
          return result;
        }

        scan_follow_error_limit_deg_ = v;
      }
    }

    return result;
  }

  void onCvCmd(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_cv_cmd_ = *msg;
    last_cv_cmd_time_ = now();
    have_cv_cmd_ = true;
  }

  void onMicroStatus(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
  {
    if (msg->data.size() < 2) {
      return;
    }

    micro_yaw_ = static_cast<double>(msg->data[0]);
    micro_pitch_ = static_cast<double>(msg->data[1]);
    have_micro_status_ = true;

    // Yaw at boot: possible scan center when scan_center_source == "boot".
    if (!have_scan_center_boot_ && std::isfinite(micro_yaw_)) {
      scan_center_boot_yaw_ = micro_yaw_;
      have_scan_center_boot_ = true;

      AA_RCLCPP_INFO(enable_ros_logs_,
        get_logger(),
        "Boot micro yaw captured: %.3f rad", scan_center_boot_yaw_);
    }

    updateMatchState(*msg);
    updateValidClassesFromMicroStatus(*msg);
  }

  void updateMatchState(const std_msgs::msg::Float32MultiArray & msg)
  {
    if (scan_game_progress_index_ < 0 ||
        static_cast<size_t>(scan_game_progress_index_) >= msg.data.size())
    {
      return;
    }

    const double raw =
      static_cast<double>(msg.data[static_cast<size_t>(scan_game_progress_index_)]);

    if (!std::isfinite(raw)) {
      return;
    }

    const int progress = static_cast<int>(std::lround(raw));
    const bool now_in_match = (progress == scan_match_progress_value_);

    if (now_in_match && !in_match_) {
      in_match_ = true;
      match_start_time_ = now();

      // Sweep center = the yaw the micro reports at the very moment the
      // match starts (game_progress -> 4). Re-captured at every new match
      // start. The 10 s arming delay only postpones when the loop begins
      // moving, not this reference.
      if (scan_center_source_ != "boot" && std::isfinite(micro_yaw_)) {
        scan_center_yaw_ = micro_yaw_ + deg2rad(scan_center_offset_deg_);
        have_scan_center_ = true;

        AA_RCLCPP_INFO(enable_ros_logs_,
          get_logger(),
          "Scan center captured at match start: %.3f rad (offset %.1f deg)",
          scan_center_yaw_, scan_center_offset_deg_);
      }

      AA_RCLCPP_INFO(enable_ros_logs_,
        get_logger(),
        "Match started (game_progress=%d). Scan arms in %.1f s.",
        progress, scan_match_start_delay_sec_);
    } else if (!now_in_match && in_match_) {
      in_match_ = false;
      resetScan();

      AA_RCLCPP_INFO(enable_ros_logs_,
        get_logger(),
        "Left match state (game_progress=%d): scan disarmed", progress);
    }
  }

  bool scanArmed(const rclcpp::Time & tnow) const
  {
    if (!scan_require_match_) {
      return true;
    }

    if (!in_match_) {
      return false;
    }

    const double since_start = (tnow - match_start_time_).seconds();
    return since_start >= scan_match_start_delay_sec_;
  }

  void updateValidClassesFromMicroStatus(const std_msgs::msg::Float32MultiArray & msg)
  {
    if (!target_classes_from_micro_status_) {
      return;
    }

    if (target_color_status_index_ < 0 ||
        static_cast<size_t>(target_color_status_index_) >= msg.data.size())
    {
      AA_RCLCPP_WARN_THROTTLE(enable_ros_logs_,
        get_logger(), *get_clock(), 2000,
        "/micro_status[%d] is not available; keeping current valid_class_ids",
        target_color_status_index_);
      return;
    }

    const double raw_color =
      static_cast<double>(msg.data[static_cast<size_t>(target_color_status_index_)]);

    if (!std::isfinite(raw_color)) {
      return;
    }

    const int micro_color = static_cast<int>(std::lround(raw_color));

    if (std::abs(raw_color - static_cast<double>(micro_color)) > 0.25) {
      AA_RCLCPP_WARN_THROTTLE(enable_ros_logs_,
        get_logger(), *get_clock(), 2000,
        "/micro_status[%d] color should be near 0 or 1, got %.3f",
        target_color_status_index_, raw_color);
      return;
    }

    if (micro_color < 0 ||
        static_cast<size_t>(micro_color) >= micro_color_target_classes_.size())
    {
      AA_RCLCPP_WARN_THROTTLE(enable_ros_logs_,
        get_logger(), *get_clock(), 2000,
        "/micro_status[%d]=%d has no mapping in micro_color_target_classes",
        target_color_status_index_, micro_color);
      return;
    }

    const std::string target_class =
      micro_color_target_classes_[static_cast<size_t>(micro_color)];

    if (target_class.empty() || target_class == "1") {
      AA_RCLCPP_WARN_THROTTLE(enable_ros_logs_,
        get_logger(), *get_clock(), 2000,
        "Invalid target class from micro color mapping: '%s'",
        target_class.c_str());
      return;
    }

    if (valid_class_ids_.size() == 1 &&
        valid_class_ids_[0] == target_class &&
        have_micro_target_color_ &&
        last_micro_target_color_ == micro_color)
    {
      return;
    }

    valid_class_ids_ = std::vector<std::string>{target_class};
    valid_class_set_ = makeClassSet(valid_class_ids_);
    have_micro_target_color_ = true;
    last_micro_target_color_ = micro_color;

    have_valid_detection_ = false;
    last_valid_detection_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);

    AA_RCLCPP_INFO(enable_ros_logs_,
      get_logger(),
      "Target class from /micro_status[%d]=%d -> detector class '%s'",
      target_color_status_index_,
      micro_color,
      target_class.c_str());
  }

  void onIdleTarget(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    const bool first_target = !have_idle_target_;

    bool target_changed_significantly = first_target;

    if (!first_target) {
      const std::string old_frame =
        idle_target_.header.frame_id.empty() ? map_frame_ : idle_target_.header.frame_id;
      const std::string new_frame =
        msg->header.frame_id.empty() ? map_frame_ : msg->header.frame_id;

      const double dist = std::sqrt(
        sqr(msg->point.x - idle_target_.point.x) +
        sqr(msg->point.y - idle_target_.point.y) +
        sqr(msg->point.z - idle_target_.point.z));

      if (old_frame != new_frame || dist > target_reset_distance_) {
        target_changed_significantly = true;
      }
    }

    idle_target_ = *msg;
    have_idle_target_ = true;

    // Non resettare l'unwrap a ogni messaggio periodico uguale.
    // Resetta solo se il target cambia davvero.
    if (target_changed_significantly) {
      resetIdleUnwrap();

      AA_RCLCPP_INFO(enable_ros_logs_,
        get_logger(),
        "Idle target changed/reset unwrap: frame=%s target=(%.2f, %.2f, %.2f)",
        idle_target_.header.frame_id.c_str(),
        idle_target_.point.x,
        idle_target_.point.y,
        idle_target_.point.z);
    }
  }

  void onDetections(const vision_msgs::msg::Detection2DArray::SharedPtr msg)
  {
    bool valid_detection = false;
    std::string best_class;
    double best_score = -1.0;

    for (const auto & det : msg->detections) {
      for (const auto & res : det.results) {
        const std::string & class_id = res.hypothesis.class_id;
        const double score = static_cast<double>(res.hypothesis.score);

        if (valid_class_set_.count(class_id) > 0 && score >= min_detection_score_) {
          valid_detection = true;

          if (score > best_score) {
            best_score = score;
            best_class = class_id;
          }
        }
      }
    }

    if (valid_detection) {
      last_valid_detection_time_ = now();
      have_valid_detection_ = true;

      AA_RCLCPP_DEBUG(enable_ros_logs_,
        get_logger(),
        "Valid detection: class_id=%s score=%.3f",
        best_class.c_str(),
        best_score);
    }
  }

  bool isFresh(const rclcpp::Time & stamp, double timeout_sec) const
  {
    const double age = (now() - stamp).seconds();
    return age >= 0.0 && age <= timeout_sec;
  }

  // Re-branch the sweep center onto the 2*pi-equivalent value nearest to
  // yaw_ref. The micro yaw command is additive/continuous, so after full
  // spins (or a long CV chase) the "initial pose" must be reached on the
  // nearest branch instead of unwinding accumulated turns.
  void rebranchScanCenter(double yaw_ref)
  {
    const double two_pi = 2.0 * std::acos(-1.0);
    const double k = std::round((yaw_ref - scan_center_yaw_) / two_pi);
    scan_center_yaw_ += k * two_pi;
  }

  // Enter (or re-enter) the scan cycle from the actual turret yaw:
  // RETURN slowly to the initial-pose yaw, then restart the +/- sweep.
  void startScanReturn(const rclcpp::Time & tnow, const char * reason)
  {
    scan_cmd_yaw_ = micro_yaw_;
    scan_pitch_hold_ = micro_pitch_;
    rebranchScanCenter(scan_cmd_yaw_);
    last_scan_tick_time_ = tnow;
    scan_phase_ = ScanPhase::RETURN;

    AA_RCLCPP_INFO(enable_ros_logs_,
      get_logger(),
      "SCAN %s: yaw=%.3f -> returning to initial yaw %.3f at %.1f deg/s",
      reason, scan_cmd_yaw_, scan_center_yaw_, scan_yaw_rate_deg_s_);
  }

  // SCAN mode state machine (armed only in-match, see scanArmed()):
  //   RETURN  go back to the initial-pose yaw at scan_yaw_rate_deg_s
  //   SWEEP   triangle wave, initial yaw +/- scan_amplitude_deg
  //   SPIN    after scan_spin_timeout s of SWEEP without any detection,
  //           one full 360 (cmd + 2*pi, the micro yaw is additive), then
  //           RETURN and restart the cycle with the timer reset.
  // Any valid detection + fresh CV command aborts every phase immediately
  // (onTimer gives CV priority and calls resetScan()).
  bool computeScanCommand(geometry_msgs::msg::Twist & out, const rclcpp::Time & tnow)
  {
    if (!have_micro_status_) {
      AA_RCLCPP_WARN_THROTTLE(enable_ros_logs_,
        get_logger(), *get_clock(), 1000,
        "Cannot scan: no /micro_status yaw feedback yet");
      return false;
    }

    if (!scanArmed(tnow)) {
      // Manual / preparation / countdown: keep the state machine fully
      // inactive so no command accumulates before the loop is allowed to
      // start. The mux falls through to IDLE_TARGET / FREEZE.
      resetScan();
      return false;
    }

    // Scan center reference. Normally already captured at the game_progress
    // -> 4 transition in updateMatchState(). This block only covers
    // scan_center_source == "boot" and the fallback case (center somehow
    // not captured yet, e.g. scan_require_match == false).
    if (!have_scan_center_) {
      double base = micro_yaw_;

      if (scan_center_source_ == "boot" && have_scan_center_boot_) {
        base = scan_center_boot_yaw_;
      }

      scan_center_yaw_ = base + deg2rad(scan_center_offset_deg_);
      have_scan_center_ = true;

      AA_RCLCPP_INFO(enable_ros_logs_,
        get_logger(),
        "Scan center set (fallback, source=%s): %.3f rad (offset %.1f deg)",
        scan_center_source_.c_str(), scan_center_yaw_, scan_center_offset_deg_);
    }

    const double pi = std::acos(-1.0);
    const double two_pi = 2.0 * pi;

    const double amplitude = deg2rad(std::max(0.0, scan_amplitude_deg_));
    const double sweep_rate = deg2rad(std::max(0.0, scan_yaw_rate_deg_s_));
    const double spin_rate = deg2rad(std::max(0.0, scan_spin_rate_deg_s_));
    const double spin_dir = (scan_spin_direction_ < 0.0) ? -1.0 : 1.0;

    if (scan_phase_ == ScanPhase::INACTIVE) {
      startScanReturn(tnow, "start");
    }

    // Watchdog: if the turret is not following the command (micro still in
    // manual, turret pipeline disabled, mechanical stall, ...) do not run
    // away — re-seed the whole cycle from the actual yaw.
    const double follow_limit = deg2rad(scan_follow_error_limit_deg_);

    if (follow_limit > 0.0 &&
        std::abs(scan_cmd_yaw_ - micro_yaw_) > follow_limit)
    {
      AA_RCLCPP_WARN_THROTTLE(enable_ros_logs_,
        get_logger(), *get_clock(), 1000,
        "SCAN follow error %.1f deg > %.1f deg: re-seeding from micro yaw",
        std::abs(scan_cmd_yaw_ - micro_yaw_) * 180.0 / pi,
        scan_follow_error_limit_deg_);

      startScanReturn(tnow, "re-seed");
    }

    double dt = (tnow - last_scan_tick_time_).seconds();
    last_scan_tick_time_ = tnow;

    if (!std::isfinite(dt) || dt < 0.0) {
      dt = 0.0;
    }
    // Guard against long stalls (e.g. /micro_status dropout while another
    // fallback ran): never step more than 0.2 s worth of motion at once.
    dt = std::min(dt, 0.2);

    // SWEEP -> SPIN after scan_spin_timeout seconds without any detection.
    // The timer starts when the sweep (re)starts, so RETURN and SPIN never
    // count toward it: after every detection episode the cycle restarts
    // from zero.
    if (scan_phase_ == ScanPhase::SWEEP &&
        scan_spin_timeout_sec_ > 0.0 &&
        (tnow - sweep_cycle_start_).seconds() >= scan_spin_timeout_sec_)
    {
      scan_spin_target_ = scan_cmd_yaw_ + spin_dir * two_pi;
      scan_phase_ = ScanPhase::SPIN;

      AA_RCLCPP_INFO(enable_ros_logs_,
        get_logger(),
        "SCAN: no detection for %.1f s -> 360 deg spin (from %.3f to %.3f)",
        scan_spin_timeout_sec_, scan_cmd_yaw_, scan_spin_target_);
    }

    if (scan_phase_ == ScanPhase::RETURN) {
      if (stepToward(scan_cmd_yaw_, scan_center_yaw_, sweep_rate * dt)) {
        // Back at the initial yaw: restart the sweep cycle from zero.
        scan_sweep_target_ = scan_center_yaw_ + amplitude;
        sweep_cycle_start_ = tnow;
        scan_phase_ = ScanPhase::SWEEP;

        AA_RCLCPP_INFO(enable_ros_logs_,
          get_logger(),
          "SCAN: at initial yaw %.3f, sweep +/-%.1f deg restarted",
          scan_center_yaw_, scan_amplitude_deg_);
      }
    } else if (scan_phase_ == ScanPhase::SWEEP) {
      if (stepToward(scan_cmd_yaw_, scan_sweep_target_, sweep_rate * dt)) {
        // Endpoint reached: reverse toward the opposite endpoint.
        scan_sweep_target_ =
          (scan_sweep_target_ >= scan_center_yaw_)
            ? scan_center_yaw_ - amplitude
            : scan_center_yaw_ + amplitude;
      }
    } else {  // ScanPhase::SPIN
      if (stepToward(scan_cmd_yaw_, scan_spin_target_, spin_rate * dt)) {
        // Full turn complete. The additive command grew by 2*pi: re-branch
        // the center next to it and return there, then the sweep restarts.
        rebranchScanCenter(scan_cmd_yaw_);
        scan_phase_ = ScanPhase::RETURN;

        AA_RCLCPP_INFO(enable_ros_logs_,
          get_logger(),
          "SCAN: spin complete at %.3f, returning to initial yaw %.3f",
          scan_cmd_yaw_, scan_center_yaw_);
      }
    }

    out.angular.z = scan_cmd_yaw_;
    out.angular.y =
      (scan_pitch_mode_ == "static") ? scan_pitch_static_ : scan_pitch_hold_;
    out.angular.x = 0.0;
    out.linear.z = 0.0;

    return true;
  }

  bool computeIdleCommand(geometry_msgs::msg::Twist & out, const rclcpp::Time & tnow)
  {
    geometry_msgs::msg::PointStamped target;

    if (have_idle_target_) {
      target = idle_target_;
    } else if (use_default_idle_target_) {
      target.header.frame_id = map_frame_;
      target.header.stamp.sec = 0;
      target.header.stamp.nanosec = 0;
      target.point.x = default_idle_target_x_;
      target.point.y = default_idle_target_y_;
      target.point.z = default_idle_target_z_;
    } else {
      return false;
    }

    if (!have_micro_status_) {
      AA_RCLCPP_WARN_THROTTLE(enable_ros_logs_,
        get_logger(), *get_clock(), 1000,
        "Cannot compute idle turret target: no /micro_status yaw feedback yet");
      return false;
    }

    const std::string source_frame =
      target.header.frame_id.empty() ? map_frame_ : target.header.frame_id;

    target.header.frame_id = source_frame;
    target.header.stamp.sec = 0;
    target.header.stamp.nanosec = 0;

    const double idle_age = (tnow - last_idle_recompute_time_).seconds();

    if (have_idle_command_ &&
        idle_age >= 0.0 &&
        idle_age < idle_recompute_period_sec_)
    {
      out.angular.z = idle_yaw_cmd_;
      out.angular.y = idle_pitch_cmd_;
      out.angular.x = 0.0;
      out.linear.z = 0.0;
      return true;
    }

    geometry_msgs::msg::PointStamped target_in_base;

    try {
      target_in_base = tf_buffer_->transform(
        target,
        base_frame_,
        tf2::durationFromSec(tf_timeout_sec_));
    } catch (const tf2::TransformException & ex) {
      AA_RCLCPP_WARN_THROTTLE(enable_ros_logs_,
        get_logger(), *get_clock(), 1000,
        "Cannot compute idle turret target: transform target %s -> %s unavailable: %s",
        source_frame.c_str(),
        base_frame_.c_str(),
        ex.what());
      return false;
    }

    const double dx_base = target_in_base.point.x;
    const double dy_base = target_in_base.point.y;
    const double dz_base = target_in_base.point.z;

    const double horizontal_dist = std::hypot(dx_base, dy_base);

    if (horizontal_dist < 0.05) {
      AA_RCLCPP_WARN_THROTTLE(enable_ros_logs_,
        get_logger(), *get_clock(), 1000,
        "Cannot compute idle turret target: target too close to robot");
      return false;
    }

    const double desired_yaw_base = std::atan2(dy_base, dx_base);

    const double pi = std::acos(-1.0);
    const double two_pi = 2.0 * pi;

    const double current_internal_yaw_unwrapped =
      yaw_sign_ * micro_yaw_ + yaw_zero_offset_;

    // Fix anti-salto ±2π:
    // scegli il ramo del desired_yaw_base rispetto al desired precedente,
    // non rispetto al micro_yaw corrente.
    const double unwrap_reference =
      have_last_desired_internal_yaw_
        ? last_desired_internal_yaw_unwrapped_
        : current_internal_yaw_unwrapped;

    const double k = std::round(
      (unwrap_reference - desired_yaw_base) / two_pi);

    const double desired_internal_yaw_unwrapped =
      desired_yaw_base + k * two_pi;

    have_last_desired_internal_yaw_ = true;
    last_desired_internal_yaw_unwrapped_ = desired_internal_yaw_unwrapped;

    double delta_internal =
      desired_internal_yaw_unwrapped - current_internal_yaw_unwrapped;

    if (std::abs(delta_internal) < idle_yaw_deadband_) {
      delta_internal = 0.0;
    }

    if (idle_yaw_rate_limit_ > 0.0) {
      const double max_step = idle_yaw_rate_limit_ * idle_recompute_period_sec_;
      delta_internal = clampAbs(delta_internal, max_step);
    }

    idle_yaw_cmd_ = micro_yaw_ + yaw_sign_ * delta_internal;

    if (idle_pitch_mode_ == "static") {
      idle_pitch_cmd_ = idle_pitch_static_;
    } else if (idle_pitch_mode_ == "target") {
      const double target_z_base =
        use_idle_point_z_ ? dz_base : (idle_target_z_ - gimbal_height_);

      idle_pitch_cmd_ =
        idle_pitch_sign_ * std::atan2(target_z_base, horizontal_dist) +
        idle_pitch_zero_offset_;
    } else if (idle_pitch_mode_ == "hold_last_micro" && have_micro_status_) {
      idle_pitch_cmd_ = micro_pitch_;
    } else {
      idle_pitch_cmd_ = last_output_pitch_;
    }

    last_idle_recompute_time_ = tnow;
    have_idle_command_ = true;

    out.angular.z = idle_yaw_cmd_;
    out.angular.y = idle_pitch_cmd_;
    out.angular.x = 0.0;
    out.linear.z = 0.0;

    AA_RCLCPP_INFO(enable_ros_logs_,
      get_logger(),
      "IDLE_TARGET update: source_frame=%s target_base=(%.2f, %.2f, %.2f), desired_base=%.3f, micro_yaw=%.3f, current_unwrapped=%.3f, ref_unwrapped=%.3f, desired_unwrapped=%.3f, cmd_yaw=%.3f, delta=%.3f",
      source_frame.c_str(),
      dx_base,
      dy_base,
      dz_base,
      desired_yaw_base,
      micro_yaw_,
      current_internal_yaw_unwrapped,
      unwrap_reference,
      desired_internal_yaw_unwrapped,
      idle_yaw_cmd_,
      delta_internal);

    return true;
  }

  void onTimer()
  {
    const rclcpp::Time tnow = now();

    const bool detection_fresh =
      have_valid_detection_ &&
      isFresh(last_valid_detection_time_, detection_timeout_sec_);

    const bool cv_cmd_fresh =
      have_cv_cmd_ &&
      isFresh(last_cv_cmd_time_, cv_cmd_timeout_sec_);

    const bool cv_mode = detection_fresh && cv_cmd_fresh;

    geometry_msgs::msg::Twist out;
    bool scan_mode = false;
    bool idle_mode = false;
    bool freeze_mode = false;

    if (cv_mode) {
      out.angular.z = last_cv_cmd_.angular.z;
      out.angular.y = last_cv_cmd_.angular.y;
      out.angular.x = last_cv_cmd_.angular.x;
      out.linear.z = 1.0;

      resetIdleUnwrap();
      resetScan();
    }
    else if (enable_scan_when_no_detection_ && computeScanCommand(out, tnow)) {
      scan_mode = true;
      resetIdleUnwrap();
    }
    else if (use_idle_target_when_no_detection_ && computeIdleCommand(out, tnow)) {
      idle_mode = true;
    }
    else {
      freeze_mode = true;

      if (freeze_when_no_detection_ && have_micro_status_) {
        out.angular.z = micro_yaw_;
        out.angular.y = micro_pitch_;
      } else {
        out.angular.z = last_output_yaw_;
        out.angular.y = last_output_pitch_;
      }

      out.angular.x = 0.0;
      out.linear.z = 0.0;
    }

    last_output_yaw_ = out.angular.z;
    last_output_pitch_ = out.angular.y;

    if (cv_mode != last_cv_mode_ ||
        scan_mode != last_scan_mode_ ||
        idle_mode != last_idle_mode_ ||
        freeze_mode != last_freeze_mode_)
    {
      if (cv_mode) {
        AA_RCLCPP_INFO(enable_ros_logs_,
          get_logger(),
          "Turret mode -> CV  detection_age=%.3f  cv_cmd_age=%.3f",
          (tnow - last_valid_detection_time_).seconds(),
          (tnow - last_cv_cmd_time_).seconds());
      } else if (scan_mode) {
        AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "Turret mode -> SCAN");
      } else if (idle_mode) {
        AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "Turret mode -> IDLE_TARGET");
      } else {
        AA_RCLCPP_INFO(enable_ros_logs_, get_logger(), "Turret mode -> FREEZE");
      }

      last_cv_mode_ = cv_mode;
      last_scan_mode_ = scan_mode;
      last_idle_mode_ = idle_mode;
      last_freeze_mode_ = freeze_mode;
    }

    turret_cmd_pub_->publish(out);
  }

private:
  std::string cv_cmd_topic_;
  std::string detection_topic_;
  std::string micro_status_topic_;
  std::string idle_target_topic_;
  std::string output_topic_;
  std::string map_frame_;
  std::string base_frame_;

  double publish_rate_hz_{50.0};
  double detection_timeout_sec_{0.50};
  double cv_cmd_timeout_sec_{0.50};
  double min_detection_score_{0.12};
  double tf_timeout_sec_{0.05};

  bool freeze_when_no_detection_{true};
  bool use_idle_target_when_no_detection_{true};
  bool enable_ros_logs_{false};

  double yaw_sign_{1.0};
  double yaw_zero_offset_{0.0};

  double idle_yaw_rate_limit_{1.50};
  double idle_recompute_period_sec_{0.10};
  double idle_yaw_deadband_{0.03};

  std::string idle_pitch_mode_{"hold_last_micro"};
  double idle_pitch_static_{0.0};
  double idle_pitch_sign_{1.0};
  double idle_pitch_zero_offset_{0.0};
  double idle_target_z_{0.42};
  bool use_idle_point_z_{false};
  double gimbal_height_{0.42};

  bool use_default_idle_target_{false};
  double default_idle_target_x_{6.0};
  double default_idle_target_y_{4.0};
  double default_idle_target_z_{0.42};

  double target_reset_distance_{0.50};

  std::vector<std::string> valid_class_ids_{"0", "2"};
  std::unordered_set<std::string> valid_class_set_;

  bool target_classes_from_micro_status_{true};
  int target_color_status_index_{4};
  std::vector<std::string> micro_color_target_classes_{"0", "2"};
  bool have_micro_target_color_{false};
  int last_micro_target_color_{-1};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cv_cmd_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detection_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr micro_status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr idle_target_sub_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr turret_cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    parameter_callback_handle_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  geometry_msgs::msg::Twist last_cv_cmd_;
  rclcpp::Time last_cv_cmd_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_valid_detection_time_{0, 0, RCL_ROS_TIME};

  bool have_cv_cmd_{false};
  bool have_valid_detection_{false};

  bool have_micro_status_{false};
  double micro_yaw_{0.0};
  double micro_pitch_{0.0};

  geometry_msgs::msg::PointStamped idle_target_;
  bool have_idle_target_{false};

  rclcpp::Time last_idle_recompute_time_{0, 0, RCL_ROS_TIME};
  bool have_idle_command_{false};
  double idle_yaw_cmd_{0.0};
  double idle_pitch_cmd_{0.0};

  bool have_last_desired_internal_yaw_{false};
  double last_desired_internal_yaw_unwrapped_{0.0};

  double last_output_yaw_{0.0};
  double last_output_pitch_{0.0};

  // --- SCAN mode ---
  enum class ScanPhase { INACTIVE, RETURN, SWEEP, SPIN };

  bool enable_scan_when_no_detection_{false};
  double scan_amplitude_deg_{60.0};
  double scan_yaw_rate_deg_s_{30.0};
  double scan_spin_timeout_sec_{15.0};
  double scan_spin_rate_deg_s_{30.0};
  double scan_spin_direction_{1.0};
  double scan_center_offset_deg_{0.0};
  std::string scan_pitch_mode_{"hold_entry"};
  double scan_pitch_static_{0.0};

  bool scan_require_match_{true};
  int scan_game_progress_index_{5};
  int scan_match_progress_value_{4};
  double scan_match_start_delay_sec_{10.0};
  std::string scan_center_source_{"match_start"};
  double scan_follow_error_limit_deg_{45.0};

  bool in_match_{false};
  rclcpp::Time match_start_time_{0, 0, RCL_ROS_TIME};

  bool have_scan_center_boot_{false};
  double scan_center_boot_yaw_{0.0};

  bool have_scan_center_{false};
  double scan_center_yaw_{0.0};

  ScanPhase scan_phase_{ScanPhase::INACTIVE};
  double scan_cmd_yaw_{0.0};
  double scan_sweep_target_{0.0};
  double scan_spin_target_{0.0};
  double scan_pitch_hold_{0.0};
  rclcpp::Time sweep_cycle_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_scan_tick_time_{0, 0, RCL_ROS_TIME};

  bool last_cv_mode_{false};
  bool last_scan_mode_{false};
  bool last_idle_mode_{false};
  bool last_freeze_mode_{false};
};


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<TurretYawMux>();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}

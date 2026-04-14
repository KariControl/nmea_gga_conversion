#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <builtin_interfaces/msg/time.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nmea_msgs/msg/sentence.hpp>
#include <pure_gnss_msgs/msg/gnss_fusion_input.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>
#include <std_msgs/msg/float32.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class NmeaGgaConversion : public rclcpp::Node
{
public:
  explicit NmeaGgaConversion(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  struct GgaMeasurement
  {
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    std::string frame_id;
    std::string raw_sentence;
    double lat_deg{0.0};
    double lon_deg{0.0};
    double alt_m{0.0};
    double hdop{std::numeric_limits<double>::quiet_NaN()};
    int fix_quality{0};
    int num_satellites{0};
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double position_confidence{0.0};
    double sigma_xy_m{1.0e3};
    int8_t navsat_status{sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX};
    bool valid_fix{false};
  };

  struct DopplerMeasurement
  {
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    double speed{0.0};
    double speed_variance{1.0e6};
    double heading{0.0};
    double heading_variance{1.0e6};
    bool has_valid_heading{false};
  };

  struct MatchedMeasurement
  {
    GgaMeasurement primary;
    bool has_secondary{false};
    GgaMeasurement secondary;
    bool has_doppler{false};
    DopplerMeasurement doppler;
  };

  struct OutputPose
  {
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    Eigen::Isometry3d T_map_base{Eigen::Isometry3d::Identity()};
    double cov_x{1.0e6};
    double cov_y{1.0e6};
    double cov_z{1.0e6};
    double cov_yaw{1.0e6};
    double speed{0.0};
    double speed_variance{1.0e6};
    float position_confidence{0.0F};
    int8_t fix_status{sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX};
    int primary_fix_quality{0};
    int secondary_fix_quality{0};
    double primary_hdop{std::numeric_limits<double>::quiet_NaN()};
    double secondary_hdop{std::numeric_limits<double>::quiet_NaN()};
    bool dual_antenna_used{false};
    bool heading_valid{false};
    bool lever_arm_applied{false};
    std::string heading_source{"none"};
    std::string note{"none"};
  };

  void declareParameters();
  void loadParameters();
  void validateParameters() const;
  void initializeProjection();

  void primarySentenceCallback(const nmea_msgs::msg::Sentence::SharedPtr msg);
  void secondarySentenceCallback(const nmea_msgs::msg::Sentence::SharedPtr msg);
  void dopplerCallback(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg);

  bool parseGgaSentence(
    const nmea_msgs::msg::Sentence & msg, GgaMeasurement & output, std::string & error) const;
  bool validateNmeaChecksum(const std::string & sentence) const;
  bool parseLatitude(const std::string & raw, const std::string & hemi, double & lat_deg) const;
  bool parseLongitude(const std::string & raw, const std::string & hemi, double & lon_deg) const;
  void gaussKruger(double rad_phi, double rad_lambda, double & x, double & y) const;

  double fixScore(int fix_quality) const;
  double hdopScore(double hdop) const;
  double positionConfidence(int fix_quality, double hdop) const;
  double horizontalSigmaMeters(int fix_quality, double hdop) const;
  int8_t ggaQualityToNavSatStatus(int fix_quality) const;

  void onFlushTimer();
  void onHeartbeat();
  void publishDiagnostics(uint8_t level, const std::string & message);
  void publishStatusOnly(const rclcpp::Time & stamp, int8_t fix_status, float confidence);
  void publishOutput(const OutputPose & output);
  void publishConfidence(float confidence);

  void updateLatestInputStampLocked(const rclcpp::Time & stamp);
  void pruneBuffersLocked();
  void bufferPrimaryMeasurementLocked(const GgaMeasurement & primary);
  void bufferSecondaryMeasurementLocked(const GgaMeasurement & secondary);
  void bufferDopplerMeasurementLocked(const DopplerMeasurement & doppler);
  bool findClosestSecondaryMeasurementLocked(
    const rclcpp::Time & stamp, std::size_t & index, int64_t & delta_ns) const;
  bool findClosestDopplerMeasurementLocked(
    const rclcpp::Time & stamp, std::size_t & index, int64_t & delta_ns) const;
  std::vector<MatchedMeasurement> collectReadyMatchesLocked(const rclcpp::Time & now);

  OutputPose buildOutputPose(const MatchedMeasurement & matched);
  bool resolveAntennaPosition(
    const std::string & antenna_frame_id,
    const std::vector<double> & fallback_position_base,
    Eigen::Vector3d & antenna_position_base,
    std::string & status) const;

  rclcpp::Time resolveStamp(const builtin_interfaces::msg::Time & stamp) const;
  int64_t syncToleranceNanoseconds() const;
  int64_t bufferRetentionNanoseconds() const;

  static double deg2rad(double degree);
  static double sanitizeVariance(double value);
  static double sanitizeCovariance(double value);
  static double normalizeAngle(double angle);
  static Eigen::Quaterniond quatFromYaw(double yaw);

  // Parameters
  std::string projector_type_{"TransverseMercator"};
  std::string vertical_datum_{"WGS84"};
  double map_origin_lat_deg_{35.681236};
  double map_origin_lon_deg_{139.767125};
  double map_origin_altitude_ignored_{0.0};
  double scale_factor_{0.9996};
  bool use_legacy_projection_params_{false};

  // Legacy aliases kept for backward compatibility.
  std::vector<double> p0_;
  std::vector<double> gnss0_;
  double a_{6378137.0};
  double F_{298.257223563};
  double m0_{0.9996};
  double min_x_{0.0};
  double min_y_{0.0};
  bool subtract_min_offset_{false};

  std::string frame_id_{"map"};
  std::string child_frame_id_{"base_link"};

  bool use_secondary_gga_{false};
  bool use_doppler_heading_{false};
  bool use_tf_for_antenna_geometry_{true};
  std::string primary_antenna_frame_id_{"gnss_primary_antenna"};
  std::string secondary_antenna_frame_id_{"gnss_secondary_antenna"};
  std::vector<double> primary_antenna_position_base_;
  std::vector<double> secondary_antenna_position_base_;

  double initial_heading_deg_{0.0};
  double initial_heading_rad_{0.0};
  bool use_previous_heading_fallback_{true};
  bool apply_lever_arm_without_heading_{false};
  double no_heading_lever_arm_extra_cov_scale_{1.0};
  double yaw_variance_without_heading_{1.0e6};

  double doppler_min_speed_mps_{1.33};
  double doppler_speed_sigma_th_{10.0};
  double doppler_heading_sigma_deg_th_{10.0};

  std::vector<double> fix_confidence_table_;
  std::vector<double> fix_sigma_xy_table_m_;
  double hdop_good_threshold_{1.2};
  double hdop_confidence_exponent_{2.0};
  double min_hdop_for_sigma_{0.5};
  double max_hdop_for_sigma_{20.0};
  double vertical_sigma_scale_{2.0};

  double dual_antenna_min_baseline_m_{0.3};
  double dual_antenna_baseline_tolerance_m_{2.0};
  double dual_antenna_heading_sigma_floor_deg_{0.5};

  double sync_tolerance_sec_{0.03};
  double buffer_retention_sec_{1.0};
  int max_buffer_size_{100};

  bool publish_global_pose_{true};
  bool publish_pose_with_covariance_{true};
  bool publish_gnss_odometry_{true};
  bool publish_gnss_fusion_input_{true};
  bool publish_confidence_{true};
  bool publish_diagnostics_{true};

  double heartbeat_hz_{2.0};
  double flush_timer_hz_{50.0};
  double input_stale_timeout_sec_{2.0};

  bool enable_checksum_validation_{true};
  bool use_ellipsoid_height_from_geoid_separation_{true};

  // Projection state
  double origin_lat_rad_{0.0};
  double origin_lon_rad_{0.0};
  double offset_z_{0.0};
  std::array<double, 5> alpha_{};
  std::array<double, 6> A_{};
  double A_bar_{0.0};
  double S_bar_phi0_{0.0};
  double kt_{0.0};
  Eigen::Matrix2d K_{Eigen::Matrix2d::Identity()};
  Eigen::Rotation2Dd R_{0.0};

  // Runtime state
  mutable std::mutex mutex_;
  std::deque<GgaMeasurement> primary_buffer_;
  std::deque<GgaMeasurement> secondary_buffer_;
  std::deque<DopplerMeasurement> doppler_buffer_;
  bool has_latest_input_stamp_{false};
  rclcpp::Time latest_input_stamp_{0, 0, RCL_ROS_TIME};

  bool has_last_primary_{false};
  bool has_last_secondary_{false};
  bool has_last_doppler_{false};
  bool has_last_output_{false};
  bool has_last_valid_heading_{false};

  rclcpp::Time last_primary_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_secondary_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_doppler_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_output_stamp_{0, 0, RCL_ROS_TIME};

  int last_primary_fix_quality_{0};
  double last_primary_hdop_{std::numeric_limits<double>::quiet_NaN()};
  float last_position_confidence_{0.0F};
  double last_output_cov_xy_{1.0e6};
  double last_output_cov_yaw_{1.0e6};
  int8_t last_fix_status_{sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX};
  double last_valid_heading_rad_{0.0};
  double last_speed_mps_{0.0};
  std::string last_heading_source_{"none"};
  std::string last_note_{"none"};
  std::string last_parse_error_{"none"};
  bool last_dual_antenna_used_{false};

  // ROS interface
  rclcpp::Subscription<nmea_msgs::msg::Sentence>::SharedPtr sub_primary_gga_;
  rclcpp::Subscription<nmea_msgs::msg::Sentence>::SharedPtr sub_secondary_gga_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr sub_doppler_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_pose_cov_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<pure_gnss_msgs::msg::GnssFusionInput>::SharedPtr pub_gnss_fusion_input_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_confidence_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_diag_;

  rclcpp::TimerBase::SharedPtr flush_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

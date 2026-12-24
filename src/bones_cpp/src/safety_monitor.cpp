#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <iomanip>
#include <sstream>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"

namespace {
constexpr double kGeofenceXyM = 36.0;
constexpr double kMaxAltM = 24.5;
constexpr double kLidarWarnM = 2.6;
constexpr std::size_t kImuWindow = 50;
}  // namespace

class BonesSafetyMonitor : public rclcpp::Node {
public:
  BonesSafetyMonitor() : Node("bones_cpp_safety_monitor") {
    auto sensor_qos = rclcpp::SensorDataQoS();
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/bones/odometry", 20,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) { on_odom(*msg); });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/bones/imu", 50,
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) { on_imu(*msg); });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/bones/scan", sensor_qos,
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { on_scan(*msg); });

    health_pub_ = create_publisher<std_msgs::msg::String>("/bones/cpp_safety_monitor", 10);
    timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      [this]() { publish_health(); });

    RCLCPP_INFO(get_logger(), "Bones C++ safety_monitor started (10 Hz diagnostics)");
  }

private:
  void on_odom(const nav_msgs::msg::Odometry & msg) {
    px_ = msg.pose.pose.position.x;
    py_ = msg.pose.pose.position.y;
    pz_ = msg.pose.pose.position.z;
    const double vx = msg.twist.twist.linear.x;
    const double vy = msg.twist.twist.linear.y;
    const double vz = msg.twist.twist.linear.z;
    horiz_spd_ = std::hypot(vx, vy);
    vert_spd_ = vz;
    odom_seen_ = true;
  }

  void on_imu(const sensor_msgs::msg::Imu & msg) {
    const double ax = msg.linear_acceleration.x;
    const double ay = msg.linear_acceleration.y;
    const double az = msg.linear_acceleration.z;
    const double mag = std::sqrt(ax * ax + ay * ay + az * az) - 9.80665;
    imu_res_.push_back(mag);
    if (imu_res_.size() > kImuWindow) {
      imu_res_.pop_front();
    }
  }

  void on_scan(const sensor_msgs::msg::LaserScan & msg) {
    double best = 99.0;
    const double rmin = std::max(0.85, static_cast<double>(msg.range_min));
    const double rmax = std::min(28.0, static_cast<double>(msg.range_max));
    for (float r : msg.ranges) {
      if (std::isfinite(r) && r >= rmin && r <= rmax) {
        best = std::min(best, static_cast<double>(r));
      }
    }
    lidar_min_ = best;
  }

  double imu_rms() const {
    if (imu_res_.empty()) {
      return 0.0;
    }
    double sum_sq = 0.0;
    for (double v : imu_res_) {
      sum_sq += v * v;
    }
    return std::sqrt(sum_sq / static_cast<double>(imu_res_.size()));
  }

  void publish_health() {
    const bool geofence_ok = std::abs(px_) <= kGeofenceXyM && std::abs(py_) <= kGeofenceXyM;
    const bool alt_ok = pz_ <= kMaxAltM;
    const bool lidar_ok = lidar_min_ >= kLidarWarnM;
    const double vib = imu_rms();
    std::string level = "OK";
    if (!geofence_ok || !alt_ok) {
      level = "CRITICAL";
    } else if (!lidar_ok || vib > 4.5) {
      level = "WARN";
    }

    std::ostringstream os;
    os << std::fixed << std::setprecision(3)
       << "{\"source\":\"cpp_rclcpp\",\"odom_seen\":" << (odom_seen_ ? "true" : "false")
       << ",\"level\":\"" << level
       << "\",\"horiz_speed_ms\":" << horiz_spd_
       << ",\"vert_speed_ms\":" << vert_spd_
       << ",\"imu_vib_rms\":" << vib
       << ",\"lidar_min_m\":" << lidar_min_
       << ",\"geofence_ok\":" << (geofence_ok ? "true" : "false")
       << ",\"alt_ok\":" << (alt_ok ? "true" : "false") << "}";

    std_msgs::msg::String out;
    out.data = os.str();
    health_pub_->publish(out);
  }

  double px_{0.0}, py_{0.0}, pz_{0.36};
  double horiz_spd_{0.0}, vert_spd_{0.0};
  double lidar_min_{99.0};
  bool odom_seen_{false};
  std::deque<double> imu_res_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BonesSafetyMonitor>());
  rclcpp::shutdown();
  return 0;
}

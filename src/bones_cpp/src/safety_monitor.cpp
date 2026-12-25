#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <iomanip>
#include <sstream>
#include <string>

#include "bones_cpp/safety_rules.hpp"
#include "bones_interfaces/msg/safety_status.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"

namespace {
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
    status_pub_ = create_publisher<bones_interfaces::msg::SafetyStatus>("/bones/cpp_safety_status", 10);
    timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      [this]() { publish_health(); });

    RCLCPP_INFO(
      get_logger(),
      "Bones C++ safety_monitor started (10 Hz JSON + typed bones_interfaces/SafetyStatus)");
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
    const double vib = imu_rms();
    const bones_cpp::SafetyEval ev = bones_cpp::evaluate_safety(px_, py_, pz_, lidar_min_, vib);

    bones_interfaces::msg::SafetyStatus typed;
    typed.stamp = now();
    typed.source = "cpp_rclcpp";
    typed.level = ev.level;
    typed.odom_seen = odom_seen_;
    typed.geofence_ok = ev.geofence_ok;
    typed.alt_ok = ev.alt_ok;
    typed.lidar_ok = ev.lidar_ok;
    typed.horiz_speed_ms = static_cast<float>(horiz_spd_);
    typed.vert_speed_ms = static_cast<float>(vert_spd_);
    typed.imu_vib_rms = static_cast<float>(vib);
    typed.lidar_min_m = static_cast<float>(lidar_min_);
    typed.reason = ev.reason;
    status_pub_->publish(typed);

    std::ostringstream os;
    os << std::fixed << std::setprecision(3)
       << "{\"source\":\"cpp_rclcpp\",\"odom_seen\":" << (odom_seen_ ? "true" : "false")
       << ",\"level\":\"" << ev.level
       << "\",\"reason\":\"" << ev.reason
       << "\",\"horiz_speed_ms\":" << horiz_spd_
       << ",\"vert_speed_ms\":" << vert_spd_
       << ",\"imu_vib_rms\":" << vib
       << ",\"lidar_min_m\":" << lidar_min_
       << ",\"geofence_ok\":" << (ev.geofence_ok ? "true" : "false")
       << ",\"alt_ok\":" << (ev.alt_ok ? "true" : "false")
       << ",\"lidar_ok\":" << (ev.lidar_ok ? "true" : "false") << "}";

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
  rclcpp::Publisher<bones_interfaces::msg::SafetyStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BonesSafetyMonitor>());
  rclcpp::shutdown();
  return 0;
}

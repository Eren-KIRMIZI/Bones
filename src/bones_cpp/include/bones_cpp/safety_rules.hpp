#ifndef BONES_CPP__SAFETY_RULES_HPP_
#define BONES_CPP__SAFETY_RULES_HPP_

#include <cmath>
#include <string>

namespace bones_cpp {

struct SafetyConfig {
  double geofence_xy_m = 36.0;
  double max_alt_m = 24.5;
  double lidar_warn_m = 2.6;
  double vib_warn_rms = 4.5;
  double vib_crit_rms = 9.0;
};

struct SafetyEval {
  bool geofence_ok = true;
  bool alt_ok = true;
  bool lidar_ok = true;
  std::string level = "OK";
  std::string reason = "NOMINAL";
};

inline SafetyEval evaluate_safety(
  double px,
  double py,
  double pz,
  double lidar_min_m,
  double imu_vib_rms,
  const SafetyConfig & cfg = SafetyConfig{})
{
  SafetyEval ev;
  ev.geofence_ok = std::abs(px) <= cfg.geofence_xy_m && std::abs(py) <= cfg.geofence_xy_m;
  ev.alt_ok = pz <= cfg.max_alt_m;
  ev.lidar_ok = lidar_min_m >= cfg.lidar_warn_m;

  if (!ev.geofence_ok) {
    ev.level = "CRITICAL";
    ev.reason = "GEOFENCE_BREACH";
  } else if (!ev.alt_ok) {
    ev.level = "CRITICAL";
    ev.reason = "ALTITUDE_LIMIT";
  } else if (imu_vib_rms > cfg.vib_crit_rms) {
    ev.level = "CRITICAL";
    ev.reason = "IMU_VIBRATION_CRITICAL";
  } else if (!ev.lidar_ok) {
    ev.level = "WARN";
    ev.reason = "LIDAR_PROXIMITY";
  } else if (imu_vib_rms > cfg.vib_warn_rms) {
    ev.level = "WARN";
    ev.reason = "IMU_VIBRATION_HIGH";
  } else {
    ev.level = "OK";
    ev.reason = "NOMINAL";
  }
  return ev;
}

}  // namespace bones_cpp

#endif  // BONES_CPP__SAFETY_RULES_HPP_

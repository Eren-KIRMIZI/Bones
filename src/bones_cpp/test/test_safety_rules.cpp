#include <cassert>
#include <iostream>

#include "bones_cpp/safety_rules.hpp"

int main() {
  using bones_cpp::SafetyConfig;
  using bones_cpp::evaluate_safety;

  const SafetyConfig cfg;

  // 1. Nominal hover
  {
    const auto ev = evaluate_safety(2.0, -3.0, 4.0, 12.0, 0.5, cfg);
    assert(ev.level == "OK");
    assert(ev.geofence_ok && ev.alt_ok && ev.lidar_ok);
    assert(ev.reason == "NOMINAL");
  }
  // 2. Lidar proximity warning
  {
    const auto ev = evaluate_safety(0.0, 0.0, 3.0, 1.8, 0.4, cfg);
    assert(ev.level == "WARN");
    assert(!ev.lidar_ok);
    assert(ev.reason == "LIDAR_PROXIMITY");
  }
  // 3. IMU vibration warning & critical
  {
    const auto ev_w = evaluate_safety(0.0, 0.0, 3.0, 10.0, 5.2, cfg);
    assert(ev_w.level == "WARN");
    assert(ev_w.reason == "IMU_VIBRATION_HIGH");

    const auto ev_c = evaluate_safety(0.0, 0.0, 3.0, 10.0, 9.8, cfg);
    assert(ev_c.level == "CRITICAL");
    assert(ev_c.reason == "IMU_VIBRATION_CRITICAL");
  }
  // 4. Geofence breach
  {
    const auto ev = evaluate_safety(40.0, 0.0, 4.0, 10.0, 0.2, cfg);
    assert(ev.level == "CRITICAL");
    assert(!ev.geofence_ok);
    assert(ev.reason == "GEOFENCE_BREACH");
  }
  // 5. Altitude limit breach
  {
    const auto ev = evaluate_safety(0.0, 0.0, 26.0, 10.0, 0.2, cfg);
    assert(ev.level == "CRITICAL");
    assert(!ev.alt_ok);
    assert(ev.reason == "ALTITUDE_LIMIT");
  }

  std::cout << "test_safety_rules: all 5 cases passed\n";
  return 0;
}

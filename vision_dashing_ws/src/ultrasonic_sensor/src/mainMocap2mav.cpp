// Ultrasonic height node (HC-SR04 on the real drone, the Gazebo ray sensor in sim).
//
// Publishes:
//   UltrasonicSensor/platform (ultrasonic_sensor/UltrasonicMsg): filtered height,
//       vertical speed and is_valid, used by the guidance.
//   UltrasonicSensor/raw (sensor_msgs/Range): every raw measurement, for bench
//       tests and analysis (range = NaN when there was no usable echo).
//
// Robustness (bench-tested behaviour of the HC-SR04):
//   * every GPIO wait in the driver is bounded, so the loop never freezes;
//   * readings outside [min_range_m, max_range_m] (config/ultrasonic*.yaml) or
//     without an echo are invalid and are NOT fed to the filter;
//   * a median of the last 3 valid readings rejects single spikes (e.g. a stray
//     echo or the process being pre-empted mid-measurement);
//   * the filtered height stays valid through short dropouts (kHoldValidS), then
//     is_valid goes false and the guidance falls back to the camera height;
//   * 20 Hz: the HC-SR04 needs ~50-60 ms between pings so a late echo from the
//     previous ping isn't measured as a short distance.

#include <array>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <queue>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "ultrasonic_sensor/msg/ultrasonic_msg.hpp"

#include "MedianFilter.h"
#include "UltrasonicSensor.h"

#define trigger 23  // GPIO pin (BCM): ultrasonic trigger
#define echo    22  // GPIO pin (BCM): ultrasonic echo
#define timeout 150 // unused by the real driver now (its waits are bounded internally)

static constexpr double kRateHz      = 20.0;
static constexpr double kHoldValidS  = 0.25;   // keep is_valid through dropouts shorter than this

// 1-D Kalman filter (random walk), unchanged tuning.
static constexpr double Q = 0.5e-3;   // process noise covariance
static constexpr double R = 2.92e-3;  // measurement noise covariance

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("Basic_kalman_filter_for_ultra_Sensor");

  // Valid range [m] from config/ultrasonic.yaml (real) or ultrasonic_sim.yaml (no defaults).
  const double min_range = node->declare_parameter<double>("min_range_m");
  const double max_range = node->declare_parameter<double>("max_range_m");
  RCLCPP_INFO(node->get_logger(), "ultrasonic valid range %.2f - %.2f m", min_range, max_range);

  auto sonar = std::make_shared<UltrasonicSensor>();
  sonar->setParameters(trigger, echo, timeout);

  auto best_effort_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  auto reliable_qos    = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();

  // Sim only: the Gazebo ray sensor (relayed to Range); unused by the real driver.
  auto sim_sub = node->create_subscription<sensor_msgs::msg::Range>(
    "ultrasonic/sonar", best_effort_qos,
    std::bind(&UltrasonicSensor::setSensorData, sonar, std::placeholders::_1));

  auto pub     = node->create_publisher<ultrasonic_sensor::msg::UltrasonicMsg>("UltrasonicSensor/platform", reliable_qos);
  auto raw_pub = node->create_publisher<sensor_msgs::msg::Range>("UltrasonicSensor/raw", best_effort_qos);

  rclcpp::WallRate loop_rate(kRateHz);
  auto clock = node->get_clock();

  bool   have_estimate = false;
  double xk = 0.0, pk = 0.003;          // Kalman state and covariance
  std::array<double, 3> last3 {};       // last valid raw readings (median of 3)
  int    n_valid = 0;
  rclcpp::Time last_valid_time(0, 0, clock->get_clock_type());

  // Vertical speed: smoothed difference of the filtered height over valid updates.
  std::queue<double> vz_queue;
  bool   vz_init = true;
  double vz_integral = 0.0, prev_height = 0.0;
  MedianFilter<double, 5> vz_median;

  while (rclcpp::ok())
  {
    rclcpp::spin_some(node);   // sim: fresh Range data before reading it

    // 1. Measure.
    const double d     = sonar->getDistance();
    const bool   valid = sonar->GetValidity() && std::isfinite(d) && d >= min_range && d <= max_range;
    const rclcpp::Time now = clock->now();

    sensor_msgs::msg::Range raw;
    raw.header.stamp    = now;
    raw.header.frame_id = "sonar_link";
    raw.radiation_type  = sensor_msgs::msg::Range::ULTRASOUND;
    raw.field_of_view   = 0.26;   // HC-SR04 ~15 deg half-angle
    raw.min_range       = min_range;
    raw.max_range       = max_range;
    raw.range           = valid ? d : NAN;
    raw_pub->publish(raw);

    // 2. Filter valid readings only.
    if (valid) {
      last3[n_valid % 3] = d;
      ++n_valid;
      double z = d;
      if (n_valid >= 3) {
        std::array<double, 3> s = last3;
        std::sort(s.begin(), s.end());
        z = s[1];
      }
      const double dt = have_estimate ? (now - last_valid_time).seconds() : 1.0 / kRateHz;
      if (!have_estimate) {
        xk = z; have_estimate = true;
      } else {
        double xk_new, pk_new;
        KF(xk, pk, z, &xk_new, &pk_new, Q, R);
        xk = xk_new; pk = pk_new;
      }
      double h = xk;
      vz_median.addSample(EstimatedVelocity(&h, &prev_height, &vz_queue, &vz_init,
                                            std::max(dt, 1e-3), &vz_integral, 6));
      last_valid_time = now;
    }

    // 3. Publish: last estimate, valid only if a good reading arrived recently.
    ultrasonic_sensor::msg::UltrasonicMsg out;
    out.z_position = xk;
    out.z_velocity = vz_median.isReady() ? vz_median.getMedian() : 0.0;
    out.is_valid   = have_estimate && (now - last_valid_time).seconds() <= kHoldValidS;
    pub->publish(out);

    if (!out.is_valid && have_estimate)
      RCLCPP_WARN_THROTTLE(node->get_logger(), *clock, 2000, "ultrasonic: no valid echo for %.2f s",
                           (now - last_valid_time).seconds());

    loop_rate.sleep();
  }
  rclcpp::shutdown();
  return 0;
}

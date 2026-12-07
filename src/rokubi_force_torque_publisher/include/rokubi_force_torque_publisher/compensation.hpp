#ifndef ROKUBI_FORCE_TORQUE_COMPENSATION
#define ROKUBI_FORCE_TORQUE_COMPENSATION

// Static gravity and bias compensation of one Rokubi sample, shared by the serial driver and
// the standalone compensator so hardware and simulation use one implementation.

#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Vector3.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

namespace rokubi {

struct Calibration {
  double mass = 0.0;             // everything beyond the sensor, kg
  tf2::Vector3 com{0, 0, 0};     // its centre of mass in the measurement frame, m
  tf2::Vector3 force_bias{0, 0, 0};
  tf2::Vector3 torque_bias{0, 0, 0};
  // Force correction in the measurement frame, true = force_gain * measured (2026-12-07: the sensors' sideways
  // axes read ~20-27 % low; measured per robot with a known mass, scripts/hw/ft_gain_solve.py). Identity = none.
  tf2::Matrix3x3 force_gain = tf2::Matrix3x3::getIdentity();
};

// Raw device axes to the documented measurement frame. Same sensor origin and the same mounting on
// both robots (connector on the gripper's single-finger side; Blue's 180 deg turn about z dropped
// 2026-12-07 after its calibration data fit only this mapping). `blue` is kept for the callers.
inline tf2::Vector3 to_measurement(const tf2::Vector3& v, bool /*blue*/) {
  return tf2::Vector3(-v.x(), v.y(), -v.z());
}

// force_gain_matrix parameter: 9 finite values, row-major; empty = identity.
inline tf2::Matrix3x3 gain_from_values(const std::vector<double>& v) {
  if (v.empty()) return tf2::Matrix3x3::getIdentity();
  if (v.size() != 9) throw std::invalid_argument("force_gain_matrix must contain 9 values (row-major) or none");
  for (double x : v) if (!std::isfinite(x)) throw std::invalid_argument("force_gain_matrix must be finite");
  return tf2::Matrix3x3(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]);
}

// `gravity` is the gravity vector expressed in the measurement frame at the sample time.
inline void compensate(const tf2::Vector3& raw_force, const tf2::Vector3& raw_torque, bool blue,
                       const tf2::Vector3& gravity, const Calibration& c,
                       tf2::Vector3& force, tf2::Vector3& torque) {
  force = c.force_gain * to_measurement(raw_force, blue) - c.mass * gravity - c.force_bias;
  torque = to_measurement(raw_torque, blue) - c.mass * c.com.cross(gravity) - c.torque_bias;
}

}  // namespace rokubi

#endif

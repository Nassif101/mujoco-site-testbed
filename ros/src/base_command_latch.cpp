// The last /cmd_vel as the plant's base command, stamped at its receipt.
#include "site_testbed_ros/base_command_latch.hpp"

#include <cmath>

namespace site_testbed_ros
{
void BaseCommandLatch::receive(double v, double omega, double t_receipt)
{
  // a non-finite command is dropped, the previous one
  // and its stamp stay, so it never reaches MuJoCo
  if (!std::isfinite(v) || !std::isfinite(omega)) return;
  v_ = v;
  omega_ = omega;
  stamp_ = t_receipt;
}

site_testbed::PlantCommand BaseCommandLatch::command() const
{
  site_testbed::PlantCommand c;
  c.stamp = stamp_;
  c.v = v_;
  c.omega = omega_;
  return c;
}
}  // namespace site_testbed_ros

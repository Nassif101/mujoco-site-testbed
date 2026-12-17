// The process-wide link between the bridge's plant and the arm's hardware plugin.
#include "site_testbed_ros/arm_link.hpp"

namespace site_testbed_ros
{
ArmLink & arm_link()
{
  static ArmLink link;
  return link;
}
}  // namespace site_testbed_ros

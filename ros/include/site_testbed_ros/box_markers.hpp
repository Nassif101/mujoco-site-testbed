#pragma once
// The site's boxes and a scenario's obstacles as RViz cubes in the map frame: namespace "site" grey, "known_obstacles"
// (on the robot's map) orange, "unknown_obstacles" (off it) red; ids count from 0 within each namespace.
#include <vector>

#include <visualization_msgs/msg/marker_array.hpp>

#include "site_testbed/scenario.hpp"

namespace site_testbed_ros
{
visualization_msgs::msg::MarkerArray box_markers(const std::vector<site_testbed::SceneBox> & site,
                                                 const std::vector<site_testbed::Obstacle> & obstacles);
}  // namespace site_testbed_ros

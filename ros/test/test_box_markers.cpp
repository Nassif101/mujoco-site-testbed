// The site and the scenario's obstacles as RViz markers in the map frame: the site grey, obstacles on the robot's map
// orange, obstacles off it red.
#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <set>

#include "site_testbed_ros/box_markers.hpp"

namespace str = site_testbed_ros;
namespace tb = site_testbed;

TEST(BoxMarkers, CoverSiteAndScenario)
{
  const std::vector<tb::SceneBox> site{{"wall", {1, 2, 1.5}, {0.2, 4, 3}, 0.5}, {"column", {5, 5, 1.5}, {0.4, 0.4, 3}}};
  tb::Obstacle known, unknown;
  known.box = {"post", {0, 1, 1}, {0.2, 0.2, 2}};
  unknown.box = {"beam", {3, 0, 1.3}, {0.2, 3, 0.2}, 0.3, 0.2, 0.1};
  unknown.known = false;
  const auto array = str::box_markers(site, {known, unknown});
  ASSERT_EQ(array.markers.size(), 4u);
  std::set<std::pair<std::string, int>> ids;
  for (const auto & m : array.markers) {
    EXPECT_EQ(m.header.frame_id, "map");
    EXPECT_EQ(m.type, visualization_msgs::msg::Marker::CUBE);
    EXPECT_EQ(m.action, visualization_msgs::msg::Marker::ADD);
    ids.insert({m.ns, m.id});
  }
  EXPECT_EQ(ids.size(), 4u);  // unique per namespace
  const auto & wall = array.markers[0];
  EXPECT_EQ(wall.ns, "site");
  EXPECT_DOUBLE_EQ(wall.scale.y, 4.0);
  EXPECT_DOUBLE_EQ(wall.pose.position.x, 1.0);
  EXPECT_NEAR(wall.pose.orientation.z, std::sin(0.25), 1e-12);  // yaw 0.5
  EXPECT_FLOAT_EQ(wall.color.r, wall.color.g);  // grey
  EXPECT_EQ(array.markers[2].ns, "known_obstacles");
  EXPECT_GT(array.markers[2].color.r, array.markers[2].color.b);  // orange
  const auto & beam = array.markers[3];
  EXPECT_EQ(beam.ns, "unknown_obstacles");
  EXPECT_GT(beam.color.r, 0.8f);
  EXPECT_LT(beam.color.g, 0.3f);  // red
  // R = Rz(yaw) Ry(pitch) Rx(roll)
  const Eigen::Quaterniond expected = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()) *
                                      Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitY()) *
                                      Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX());
  const Eigen::Quaterniond got(beam.pose.orientation.w, beam.pose.orientation.x, beam.pose.orientation.y, beam.pose.orientation.z);
  EXPECT_NEAR(got.angularDistance(expected), 0.0, 1e-9);
}

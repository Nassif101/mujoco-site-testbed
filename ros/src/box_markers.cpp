#include "site_testbed_ros/box_markers.hpp"

#include <Eigen/Geometry>
#include <map>
#include <string>

namespace site_testbed_ros
{
namespace
{
visualization_msgs::msg::Marker cube(const site_testbed::SceneBox & box, const std::string & ns, int id, float r, float g,
                                     float b)
{
  visualization_msgs::msg::Marker m;
  m.header.frame_id = "map";
  m.ns = ns;
  m.id = id;
  m.type = visualization_msgs::msg::Marker::CUBE;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.position.x = box.center.x();
  m.pose.position.y = box.center.y();
  m.pose.position.z = box.center.z();
  // R = Rz(yaw) Ry(pitch) Rx(roll), as the plant places the box
  const Eigen::Quaterniond q = Eigen::AngleAxisd(box.yaw, Eigen::Vector3d::UnitZ()) *
                               Eigen::AngleAxisd(box.pitch, Eigen::Vector3d::UnitY()) *
                               Eigen::AngleAxisd(box.roll, Eigen::Vector3d::UnitX());
  m.pose.orientation.w = q.w();
  m.pose.orientation.x = q.x();
  m.pose.orientation.y = q.y();
  m.pose.orientation.z = q.z();
  m.scale.x = box.size.x();
  m.scale.y = box.size.y();
  m.scale.z = box.size.z();
  m.color.r = r;
  m.color.g = g;
  m.color.b = b;
  m.color.a = 1.0f;
  return m;
}
}  // namespace

visualization_msgs::msg::MarkerArray box_markers(const std::vector<site_testbed::SceneBox> & site,
                                                 const std::vector<site_testbed::Obstacle> & obstacles)
{
  visualization_msgs::msg::MarkerArray out;
  int id = 0;
  for (const auto & box : site) out.markers.push_back(cube(box, "site", id++, 0.6f, 0.6f, 0.6f));
  int known = 0, unknown = 0;
  for (const auto & o : obstacles) {
    if (o.known) out.markers.push_back(cube(o.box, "known_obstacles", known++, 1.0f, 0.55f, 0.0f));
    else out.markers.push_back(cube(o.box, "unknown_obstacles", unknown++, 0.9f, 0.1f, 0.1f));
  }
  return out;
}
}  // namespace site_testbed_ros

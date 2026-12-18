#pragma once
// The scenario catalog (data/scenarios/catalog.yaml; its header describes the format): a site, and per scenario the
// robot's start, its arm pose, the goals, the obstacles added to the site (each on the robot's map or not) and the
// moving workers. The test bed reads it for its examples and the ROS bridge; planners read it for the goals and the
// known map.
#include <Eigen/Core>
#include <string>
#include <vector>

#include "site_testbed/paths.hpp"
#include "site_testbed/robot_profile.hpp"
#include "site_testbed/types.hpp"

namespace site_testbed
{
struct Obstacle
{
  SceneBox box;       // its centre: the obstacle's bottom z plus half its height
  bool known = true;  // on the robot's map; false: the robot can only learn of it from the lidar
};

struct Scenario
{
  std::string name, description, site;
  std::string site_dir;  // the site's directory: beside the catalog (<dir>/sites/<site> for <dir>/scenarios/x.yaml), else
                         // data_dir()/sites/<site>
  Pose2 start;
  std::string arm_pose;  // a pose of the robot profile's payload.json
  std::vector<Pose2> goals;
  double timeout_s = 120.0;
  std::vector<Eigen::Vector2d> route;  // optional: a reference path from the start to the first goal
  std::vector<Obstacle> obstacles;
  std::vector<MoverSpec> movers;
};

class ScenarioCatalog
{
public:
  // Reads and checks every scenario. Its site is <dir>/sites/<site>/ for a catalog at <dir>/scenarios/<file> (a user's
  // own site and scenarios), else data_dir()/sites/<site>/. Throws std::runtime_error naming the file, the scenario and
  // the key for an unknown key, a missing or malformed entry, a value out of range, two obstacles or movers of one
  // name, or a site found in neither place.
  explicit ScenarioCatalog(const std::string & path = data_dir() + "/scenarios/catalog.yaml");
  std::vector<std::string> names() const;  // in the file's order
  // Throws std::runtime_error naming the scenario and the catalog file for an unknown name.
  Scenario get(const std::string & name) const;
  const std::string & path() const { return path_; }

private:
  std::string path_;
  std::vector<Scenario> scenarios_;
};

// data_dir()/sites/<site>/site.xml
std::string site_model_path(const std::string & site);
// The site's boxes (data_dir()/sites/<site>/boxes.yaml: name, center, size, yaw, and roll and pitch where one leans), in
// the file's order.
std::vector<SceneBox> load_site_boxes(const std::string & site);
// The same for a scenario's site, wherever its catalog found it (Scenario::site_dir; empty, for a scenario built in
// code: data_dir()/sites/<site>).
std::string site_model_path(const Scenario & scenario);
std::vector<SceneBox> load_site_boxes(const Scenario & scenario);
// What the plant adds to the site: every obstacle, on the map or not, and the movers.
ScenarioSetup to_setup(const Scenario & scenario);
// The robot's map: the site's boxes, then the scenario's known obstacles.
std::vector<SceneBox> known_boxes(const Scenario & scenario);
// Writes boxes as a boxes file, as a site's boxes.yaml: the robot's map for a planner in another process. Every number
// reads back exactly. Throws std::runtime_error naming a box that is not finite or a file it cannot write.
void write_boxes(const std::vector<SceneBox> & boxes, const std::string & path);
// The scenario's arm pose in the profile's joint order. Throws std::runtime_error naming an unknown pose.
Vec6 start_joints(const Scenario & scenario, const RobotProfile & profile);
}  // namespace site_testbed

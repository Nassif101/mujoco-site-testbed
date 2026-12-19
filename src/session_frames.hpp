#pragma once
// The frames of a session, as a run log and a live stream carry them.
#include <nlohmann/json.hpp>

#include <string>

#include "site_testbed/lidar.hpp"
#include "site_testbed/plant.hpp"
#include "site_testbed/scenario.hpp"

namespace site_testbed
{
// What a live session's client gets first: the schema, the plant's mode and the scenarios it can choose.
std::string connect_hello(PlantMode mode, const ScenarioCatalog & catalog);

// A run's header: the scenario's world beyond the site, the robot's start and the goals. `options` joins it: what
// reproduces the run besides the controller. `controller`: its name in a run log, an object with "name" and what it says
// of itself in a live session.
nlohmann::json run_header(const Scenario & scenario, const Plant & plant, const Pose2 & start, const nlohmann::json & options,
                          const nlohmann::json & controller);

// A live session's header: the run's, with the site's boxes (`site_boxes`) and the bodies that can be placed mid-run
// (`reserved`), so that a client can draw the world without the site's files.
nlohmann::json session_header(const Scenario & scenario, const Plant & plant, const Pose2 & start,
                              const nlohmann::json & options, const nlohmann::json & controller);

// The plant now. `extra` joins the header. Blocks: the true base x, y, yaw and arm joints; the same as measured; the
// measured v, omega and joint velocities.
std::string state_frame(const Plant & plant, const GroundTruth & truth, const nlohmann::json & extra);

// A lidar scan. Blocks: the points' x, y, z in the map frame (each through the sensor's true pose when it was cast), their
// HitClass, their time from t_start.
std::string scan_frame(const PlantScan & scan);
}  // namespace site_testbed

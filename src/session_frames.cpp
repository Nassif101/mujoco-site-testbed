#include "session_frames.hpp"

#include <cmath>
#include <vector>

#include "site_testbed/frames.hpp"
#include "site_testbed/model_builder.hpp"

namespace site_testbed
{
namespace
{
using nlohmann::json;

std::vector<float> floats(std::initializer_list<double> head, const Vec6 & tail)
{
  std::vector<float> out;
  for (const double v : head) out.push_back(static_cast<float>(v));
  for (int i = 0; i < 6; ++i) out.push_back(static_cast<float>(tail(i)));
  return out;
}

json vector_json(const Eigen::Vector3d & v) { return {v.x(), v.y(), v.z()}; }
json pose_json(const Pose2 & p) { return {p.x, p.y, p.yaw}; }
json box_json(const SceneBox & b)
{
  return {{"name", b.name}, {"center", vector_json(b.center)}, {"size", vector_json(b.size)},
          {"rpy", {b.roll, b.pitch, b.yaw}}};
}

std::string site_checksum(const Plant & plant)
{
  const int id = mj_name2id(plant.model(), mjOBJ_TEXT, "site_checksum");
  return id < 0 ? "" : std::string(plant.model()->text_data + plant.model()->text_adr[id]);
}
}  // namespace

std::string connect_hello(PlantMode mode, const ScenarioCatalog & catalog)
{
  return encode(FrameType::Hello,
                {{"schema", kSchemaVersion}, {"server", "mujoco-site-testbed"},
                 {"mode", mode == PlantMode::Realistic ? "realistic" : "ideal"}, {"catalog", catalog.path()},
                 {"scenarios", catalog.names()}},
                {});
}

json run_header(const Scenario & s, const Plant & plant, const Pose2 & start, const json & options, const json & controller)
{
  json boxes = json::array(), movers = json::array(), goals = json::array();
  for (const Obstacle & o : s.obstacles) {
    boxes.push_back(box_json(o.box));
    boxes.back()["known"] = o.known;
  }
  for (const MoverSpec & m : s.movers) movers.push_back({{"name", m.name}, {"size", vector_json(m.size)}});
  for (const Pose2 & g : s.goals) goals.push_back(pose_json(g));
  json out = {{"schema", kSchemaVersion}, {"scenario", s.name}, {"site", s.site}, {"site_checksum", site_checksum(plant)},
              {"controller", controller}, {"start", pose_json(start)}, {"goals", goals}, {"boxes", boxes},
              {"movers", movers}, {"layout", "true x y yaw q; measured x y yaw q; measured v omega qd"}};
  out.update(options);
  return out;
}

std::string session_hello(const Scenario & s, const Plant & plant, const Pose2 & start, const json & options,
                          const json & controller)
{
  json header = run_header(s, plant, start, options, controller);
  json site = json::array(), reserved = json::array();
  for (const SceneBox & b : load_site_boxes(s)) site.push_back(box_json(b));
  for (int i = 0; i < kReservedBodies; ++i)
    reserved.push_back({{"name", "reserved/" + std::to_string(i)}, {"size", vector_json(kReservedSize)}});
  header["site_boxes"] = std::move(site);
  header["reserved"] = std::move(reserved);
  return encode(FrameType::Hello, header, {});
}

std::string state_frame(const Plant & plant, const GroundTruth & truth, const json & extra)
{
  const PlantState & now = plant.true_state();
  const PlantState & seen = plant.state();
  json movers = json::array(), bodies = json::array();
  for (const auto & [name, p] : plant.mover_positions()) movers.push_back({name, p.x(), p.y()});
  for (const auto & b : plant.reserved_positions()) bodies.push_back({b.name, b.x, b.y, b.yaw});
  json header = {{"t", now.t}, {"contacts", truth.contacts.size()},
                 {"min_clearance_m", std::isfinite(truth.min_clearance_m) ? json(truth.min_clearance_m) : json()},
                 {"movers", movers}};
  if (!bodies.empty()) header["bodies"] = bodies;
  header.update(extra);
  return encode(FrameType::State, header,
                {floats({now.base.x, now.base.y, now.base.yaw}, now.q), floats({seen.base.x, seen.base.y, seen.base.yaw}, seen.q),
                 floats({seen.v, seen.omega}, seen.qd)});
}

std::string scan_frame(const PlantScan & scan)
{
  std::vector<float> points, classes;
  points.reserve(3 * scan.points.size());
  classes.reserve(scan.points.size());
  for (const CastBatch & cast : scan.batches) {
    const Eigen::Matrix3d rotation = cast.sensor_rotation.toRotationMatrix();
    for (int i = cast.first_point; i < cast.first_point + cast.points; ++i) {
      const Eigen::Vector3d p = cast.sensor_position + rotation * scan.points[static_cast<std::size_t>(i)].cast<double>();
      for (int k = 0; k < 3; ++k) points.push_back(static_cast<float>(p(k)));
    }
  }
  for (const HitClass c : scan.cls) classes.push_back(static_cast<float>(c));
  return encode(FrameType::Scan,
                {{"t", scan.t_end}, {"t_start", scan.t_start}, {"scan", scan.scan}, {"rays", scan.rays},
                 {"layout", "x y z (map); hit class; time from t_start"}},
                {points, classes, scan.dt});
}
}  // namespace site_testbed

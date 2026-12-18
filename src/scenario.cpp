#include "site_testbed/scenario.hpp"

#include <yaml-cpp/yaml.h>

#include <charconv>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <stdexcept>

namespace site_testbed
{
namespace
{
namespace fs = std::filesystem;

// Reads one node of the catalog; every error names the file and where in it.
struct Reader
{
  std::string where;  // "file: scenario name" or deeper

  [[noreturn]] void fail(const std::string & key, const std::string & what) const
  {
    throw std::runtime_error(where + ": " + (key.empty() ? "" : key + " ") + what);
  }
  Reader in(const std::string & part) const { return {where + ": " + part}; }

  // Every key of `node` must be one of `allowed`, once (YAML would keep a repeated key, and yaml-cpp read the first).
  void only(const YAML::Node & node, const std::set<std::string> & allowed) const
  {
    if (!node.IsMap()) fail("", "must be a mapping");
    std::set<std::string> seen;
    for (const auto & item : node) {
      const std::string key = item.first.as<std::string>();
      if (!allowed.count(key)) fail(key, "is not a known key");
      if (!seen.insert(key).second) fail(key, "twice");
    }
  }
  YAML::Node at(const YAML::Node & node, const std::string & key) const
  {
    const YAML::Node v = node[key];
    if (!v) fail(key, "is missing");
    return v;
  }
  double number(const YAML::Node & node, const std::string & key) const
  {
    double v = 0.0;
    try {
      v = at(node, key).as<double>();
    } catch (const YAML::Exception &) {
      fail(key, "must be a number");
    }
    if (!std::isfinite(v)) fail(key, "must be finite");
    return v;
  }
  double number_or(const YAML::Node & node, const std::string & key, double fallback) const
  {
    return node[key] ? number(node, key) : fallback;
  }
  double positive(const YAML::Node & node, const std::string & key) const
  {
    const double v = number(node, key);
    if (!(v > 0.0)) fail(key, "must be positive");
    return v;
  }
  std::string text(const YAML::Node & node, const std::string & key) const
  {
    const YAML::Node v = at(node, key);
    if (!v.IsScalar() || v.as<std::string>().empty()) fail(key, "must be a text");
    return v.as<std::string>();
  }
  // A list of `n` finite numbers.
  std::vector<double> numbers(const YAML::Node & v, const std::string & key, size_t n) const
  {
    if (!v.IsSequence() || v.size() != n) fail(key, "must list " + std::to_string(n) + " numbers");
    std::vector<double> out;
    for (size_t i = 0; i < n; ++i) {
      double x = 0.0;
      try {
        x = v[i].as<double>();
      } catch (const YAML::Exception &) {
        fail(key, "must list " + std::to_string(n) + " numbers");
      }
      if (!std::isfinite(x)) fail(key, "must be finite");
      out.push_back(x);
    }
    return out;
  }
  Pose2 pose(const YAML::Node & v, const std::string & key) const
  {
    const auto p = numbers(v, key, 3);
    return {p[0], p[1], p[2]};
  }
};

Obstacle obstacle(const Reader & r, const YAML::Node & o, const std::set<std::string> & site_boxes)
{
  r.only(o, {"name", "x", "y", "z", "size_x", "size_y", "height", "yaw", "roll", "pitch", "known"});
  Obstacle out;
  SceneBox & b = out.box;
  b.name = r.text(o, "name");
  if (site_boxes.count(b.name)) r.fail("name", b.name + " is a box of the site already");
  const double height = r.positive(o, "height");
  const double bottom = r.number_or(o, "z", 0.0);
  if (bottom < 0.0) r.fail("z", "must not be negative (the bottom's height above the ground)");
  b.center = {r.number(o, "x"), r.number(o, "y"), bottom + height / 2.0};
  b.size = {r.positive(o, "size_x"), r.positive(o, "size_y"), height};
  b.yaw = r.number_or(o, "yaw", 0.0);
  b.roll = r.number_or(o, "roll", 0.0);
  b.pitch = r.number_or(o, "pitch", 0.0);
  if (o["known"]) {
    try {
      out.known = o["known"].as<bool>();
    } catch (const YAML::Exception &) {
      r.fail("known", "must be true or false");
    }
  }
  return out;
}

MoverSpec mover(const Reader & r, const YAML::Node & m)
{
  r.only(m, {"name", "start", "end", "size_x", "size_y", "height", "speed_mps", "trigger_distance_m", "crossings",
             "dwell_s"});
  MoverSpec out;
  out.name = r.text(m, "name");
  const auto start = r.numbers(r.at(m, "start"), "start", 2), end = r.numbers(r.at(m, "end"), "end", 2);
  out.start = {start[0], start[1]};
  out.end = {end[0], end[1]};
  out.size = {r.positive(m, "size_x"), r.positive(m, "size_y"), r.positive(m, "height")};
  // the plant's ranges for a mover (MoverMotion)
  if ((out.end - out.start).norm() < 0.1) r.fail("end", "must lie at least 0.1 m from start");
  out.speed_mps = r.positive(m, "speed_mps");
  if (out.speed_mps > 2.0) r.fail("speed_mps", "must be at most 2 m/s");
  out.trigger_distance_m = r.positive(m, "trigger_distance_m");
  if (out.trigger_distance_m > 20.0) r.fail("trigger_distance_m", "must be at most 20 m");
  const double crossings = r.number_or(m, "crossings", 1.0);
  if (!(crossings >= 1.0 && crossings <= 10.0) || crossings != std::floor(crossings))
    r.fail("crossings", "must be a whole number from 1 to 10");
  out.crossings = static_cast<int>(crossings);
  out.dwell_s = r.number_or(m, "dwell_s", 0.0);
  if (!(out.dwell_s >= 0.0 && out.dwell_s <= 600.0)) r.fail("dwell_s", "must lie in [0, 600] s");
  return out;
}

Scenario scenario(const Reader & r, const std::string & name, const std::string & site, const std::string & site_dir,
                  const YAML::Node & s, const std::set<std::string> & site_boxes)
{
  r.only(s, {"description", "start", "arm_pose", "goals", "timeout_s", "route", "obstacles", "movers"});
  Scenario out;
  out.name = name;
  out.site = site;
  out.site_dir = site_dir;
  out.description = r.text(s, "description");
  out.start = r.pose(r.at(s, "start"), "start");
  out.arm_pose = r.text(s, "arm_pose");
  const YAML::Node goals = r.at(s, "goals");
  if (!goals.IsSequence() || goals.size() == 0) r.fail("goals", "must list at least one pose");
  for (size_t i = 0; i < goals.size(); ++i) out.goals.push_back(r.pose(goals[i], "goals[" + std::to_string(i) + "]"));
  out.timeout_s = s["timeout_s"] ? r.positive(s, "timeout_s") : 120.0;
  if (const YAML::Node route = s["route"]) {
    if (!route.IsSequence()) r.fail("route", "must list points");
    for (size_t i = 0; i < route.size(); ++i) {
      const auto p = r.numbers(route[i], "route[" + std::to_string(i) + "]", 2);
      out.route.emplace_back(p[0], p[1]);
    }
  }
  std::set<std::string> names;
  if (const YAML::Node obstacles = s["obstacles"]) {
    if (!obstacles.IsSequence()) r.fail("obstacles", "must be a list");
    for (size_t i = 0; i < obstacles.size(); ++i) {
      out.obstacles.push_back(obstacle(r.in("obstacles[" + std::to_string(i) + "]"), obstacles[i], site_boxes));
      if (!names.insert(out.obstacles.back().box.name).second) r.fail("obstacles", "name " + out.obstacles.back().box.name + " twice");
    }
  }
  names.clear();
  if (const YAML::Node movers = s["movers"]) {
    if (!movers.IsSequence()) r.fail("movers", "must be a list");
    for (size_t i = 0; i < movers.size(); ++i) {
      out.movers.push_back(mover(r.in("movers[" + std::to_string(i) + "]"), movers[i]));
      if (!names.insert(out.movers.back().name).second) r.fail("movers", "name " + out.movers.back().name + " twice");
    }
  }
  return out;
}
}  // namespace

static std::vector<SceneBox> boxes_in(const std::string & path);  // a boxes file's boxes (below)

ScenarioCatalog::ScenarioCatalog(const std::string & path) : path_(path)
{
  const Reader r{path};
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error(path + ": " + e.what());
  }
  r.only(root, {"format", "site", "scenarios"});
  if (r.number(root, "format") != 1.0) r.fail("format", "must be 1 (this version reads format 1)");
  const std::string site = r.text(root, "site");
  // beside the catalog (a user's own site), else the test bed's
  const fs::path catalog_dir = fs::absolute(path).lexically_normal().parent_path();
  const fs::path beside = catalog_dir.parent_path() / "sites" / site;  // <dir>/scenarios/x.yaml -> <dir>/sites/<site>
  const fs::path installed = fs::path(data_dir()) / "sites" / site;
  const std::string site_dir = catalog_dir.filename() == "scenarios" && fs::is_directory(beside) ? beside.string()
                             : fs::is_directory(installed) ? installed.string() : "";
  if (site_dir.empty()) r.fail("site", site + " is in neither " + beside.string() + " nor " + installed.string());
  std::set<std::string> site_boxes;
  for (const auto & box : boxes_in(site_dir + "/boxes.yaml")) site_boxes.insert(box.name);
  const YAML::Node scenarios = r.at(root, "scenarios");
  if (!scenarios.IsMap()) r.fail("scenarios", "must map names to scenarios");
  std::set<std::string> names;
  for (const auto & item : scenarios) {
    const std::string name = item.first.as<std::string>();
    if (!names.insert(name).second) r.fail(name, "twice");
    scenarios_.push_back(scenario(r.in(name), name, site, site_dir, item.second, site_boxes));
  }
}

std::vector<std::string> ScenarioCatalog::names() const
{
  std::vector<std::string> out;
  for (const auto & s : scenarios_) out.push_back(s.name);
  return out;
}

Scenario ScenarioCatalog::get(const std::string & name) const
{
  for (const auto & s : scenarios_)
    if (s.name == name) return s;
  throw std::runtime_error("no scenario " + name + " in " + path_);
}

std::string site_model_path(const std::string & site) { return data_dir() + "/sites/" + site + "/site.xml"; }

std::vector<SceneBox> load_site_boxes(const std::string & site) { return boxes_in(data_dir() + "/sites/" + site + "/boxes.yaml"); }

// a scenario built in code has no site_dir: the test bed's site of its name
static std::string site_dir_of(const Scenario & s) { return s.site_dir.empty() ? data_dir() + "/sites/" + s.site : s.site_dir; }

std::string site_model_path(const Scenario & scenario) { return site_dir_of(scenario) + "/site.xml"; }

std::vector<SceneBox> load_site_boxes(const Scenario & scenario) { return boxes_in(site_dir_of(scenario) + "/boxes.yaml"); }

static std::vector<SceneBox> boxes_in(const std::string & path)
{
  const Reader r{path};
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error(path + ": " + e.what());
  }
  const YAML::Node boxes = r.at(root, "boxes");
  if (!boxes.IsSequence()) r.fail("boxes", "must be a list");
  std::vector<SceneBox> out;
  for (size_t i = 0; i < boxes.size(); ++i) {
    const Reader b = r.in("boxes[" + std::to_string(i) + "]");
    const auto c = b.numbers(b.at(boxes[i], "center"), "center", 3), s = b.numbers(b.at(boxes[i], "size"), "size", 3);
    SceneBox box;
    box.name = b.text(boxes[i], "name");
    box.center = {c[0], c[1], c[2]};
    box.size = {s[0], s[1], s[2]};
    box.yaw = b.number_or(boxes[i], "yaw", 0.0);
    box.roll = b.number_or(boxes[i], "roll", 0.0);
    box.pitch = b.number_or(boxes[i], "pitch", 0.0);
    out.push_back(box);
  }
  return out;
}

ScenarioSetup to_setup(const Scenario & scenario)
{
  ScenarioSetup s;
  s.name = scenario.name;
  for (const auto & o : scenario.obstacles) s.boxes.push_back(o.box);
  s.movers = scenario.movers;
  return s;
}

std::vector<SceneBox> known_boxes(const Scenario & scenario)
{
  std::vector<SceneBox> out = load_site_boxes(scenario);
  for (const auto & o : scenario.obstacles)
    if (o.known) out.push_back(o.box);
  return out;
}

void write_boxes(const std::vector<SceneBox> & boxes, const std::string & path)
{
  for (const SceneBox & b : boxes)
    if (!b.center.allFinite() || !b.size.allFinite() || !std::isfinite(b.yaw + b.roll + b.pitch))
      throw std::runtime_error(path + ": box " + b.name + " is not finite");
  const auto number = [](double value) {  // the shortest text that reads back as `value`, without an exponent
    char text[400];
    return std::string(text, std::to_chars(text, text + sizeof(text), value, std::chars_format::fixed).ptr);
  };
  const auto triple = [&](const Eigen::Vector3d & v) {
    return "[" + number(v.x()) + ", " + number(v.y()) + ", " + number(v.z()) + "]";
  };
  std::ofstream file(path);
  file << "frame_id: map\nboxes:" << (boxes.empty() ? " []\n" : "\n");
  for (const SceneBox & b : boxes) {
    YAML::Emitter name;
    name << YAML::DoubleQuoted << b.name;
    file << "  - {name: " << name.c_str() << ", center: " << triple(b.center) << ", size: " << triple(b.size)
         << ", yaw: " << number(b.yaw);
    if (b.roll != 0.0 || b.pitch != 0.0) file << ", roll: " << number(b.roll) << ", pitch: " << number(b.pitch);
    file << "}\n";
  }
  file.close();
  if (!file) throw std::runtime_error("cannot write " + path);
}

Vec6 start_joints(const Scenario & scenario, const RobotProfile & profile)
{
  const auto it = profile.poses.find(scenario.arm_pose);
  if (it == profile.poses.end())
    throw std::runtime_error("scenario " + scenario.name + ": arm pose " + scenario.arm_pose + " is not a pose of the profile");
  return it->second;
}
}  // namespace site_testbed

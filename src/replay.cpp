#include "site_testbed/replay.hpp"

#include <algorithm>
#include <array>
#include <initializer_list>
#include <optional>
#include <cmath>
#include <map>
#include <stdexcept>

#include "site_testbed/model_builder.hpp"
#include "site_testbed/paths.hpp"
#include "site_testbed/plant.hpp"
#include "site_testbed/scenario.hpp"

namespace site_testbed
{

using nlohmann::json;

namespace
{
// An override's number: finite, else std::invalid_argument naming the parameter.
double param_number(const json & v, const std::string & key)
{
  if (!v.is_number() || !std::isfinite(v.get<double>()))
    throw std::invalid_argument("replay: params." + key + " must be a finite number, not " + v.dump());
  return v.get<double>();
}

std::vector<double> list(const Vec6 & v) { return {v.data(), v.data() + 6}; }

// A named field of the profile: its storage and length (1, 2 or 6 numbers, or a flag).
struct Field
{
  double * values = nullptr;
  int size = 0;
  bool * flag = nullptr;
};

std::map<std::string, Field> fields(RobotProfile & p)
{
  return {{"base_command_delay_s", {&p.base_command_delay_s, 1}},
          {"arm_command_delay_s", {&p.arm_command_delay_s, 1}},
          {"base_state_delay_s", {&p.base_state_delay_s, 1}},
          {"arm_state_delay_s", {&p.arm_state_delay_s, 1}},
          {"jtc_rate_hz", {&p.jtc_rate_hz, 1}},
          {"effective_track_m", {&p.effective_track_m, 1}},
          {"wheel_speed_max", {&p.wheel_speed_max, 1}},
          {"wheel_kv", {&p.wheel_kv, 1}},
          {"contact_mu", {&p.contact_mu, 1}},
          {"contact_impratio", {&p.contact_impratio, 1}},
          {"gain_bandwidth_hz", {&p.gain_rule.bandwidth_hz, 1}},
          {"ff_accel_limit", {p.ff_accel_limit.data(), 6}},
          {"base_lag_s", {p.base_lag_s.data(), 2}},
          {"base_slip", {p.base_slip.data(), 2}},
          {"kp", {p.kp.data(), 6}},
          {"kd", {p.kd.data(), 6}},
          {"armature", {p.armature.data(), 6}},
          {"damping", {p.damping.data(), 6}},
          {"frictionloss", {p.frictionloss.data(), 6}},
          {"base_breakaway", {nullptr, 0, &p.base_breakaway}},
          {"gravity_ff", {nullptr, 0, &p.gravity_ff}},
          {"motion_ff", {nullptr, 0, &p.motion_ff}}};
}
}  // namespace

void apply_overrides(RobotProfile & profile, const json & params)
{
  if (!params.is_object()) throw std::invalid_argument("replay: params must map names to values");
  auto known = fields(profile);
  for (const auto & [key, value] : params.items()) {
    if (profile.base_model != BaseModel::Wheels && (key == "wheel_kv" || key == "contact_mu" || key == "contact_impratio"))
      throw std::invalid_argument("param " + key + " needs the wheels base (the profile's base is planar)");
    if (key == "base_skid") {  // the skid map: {"share": [..], "v": [..], "w": [..], "w_in_place": x}
      try {
        profile.skid_share = value.at("share").get<std::vector<double>>();
        profile.skid_v = value.at("v").get<std::vector<double>>();
        profile.skid_w = value.at("w").get<std::vector<double>>();
        profile.skid_w_in_place = value.value("w_in_place", 1.0);
      } catch (const nlohmann::json::exception & e) {
        throw std::invalid_argument(std::string("replay: base_skid: ") + e.what());
      }
      continue;
    }
    const auto dot = key.find('.');
    const std::string name = key.substr(0, dot);
    if ((name == "kp" || name == "kd") && profile.gain_rule.on)
      throw std::invalid_argument("replay: " + key + ": the profile's gain rule sets the gains (override gain_bandwidth_hz)");
    if (name == "gain_bandwidth_hz" && !profile.gain_rule.on) throw std::invalid_argument("replay: the profile has no gain rule");
    const auto it = known.find(name);
    if (it == known.end()) throw std::invalid_argument("replay: unknown parameter " + key);
    Field & f = it->second;
    if (f.flag) {
      if (dot != std::string::npos) throw std::invalid_argument("replay: " + name + " is a flag, not a list: " + key);
      if (!value.is_boolean()) throw std::invalid_argument("replay: params." + key + " must be true or false");
      *f.flag = value.get<bool>();
    } else if (dot != std::string::npos) {
      const std::string index = key.substr(dot + 1);
      if (index.empty() || index.find_first_not_of("0123456789") != std::string::npos)
        throw std::invalid_argument("replay: bad index in " + key);
      const int i = std::stoi(index);
      if (i < 0 || i >= f.size) throw std::invalid_argument("replay: index out of range in " + key);
      f.values[i] = param_number(value, key);
    } else if (f.size == 1) {
      f.values[0] = param_number(value, key);
    } else {
      if (!value.is_array() || static_cast<int>(value.size()) != f.size)
        throw std::invalid_argument("replay: " + key + " needs " + std::to_string(f.size) + " numbers");
      for (int i = 0; i < f.size; ++i) f.values[i] = param_number(value.at(i), key);
    }
  }
  // what the servo and the queues need (the profile loader's own checks)
  auto bad = [](const std::string & what) { throw std::invalid_argument("replay: " + what); };
  if (!(profile.kp.array() > 0.0).all()) bad("kp must be positive");
  if (!(profile.kd.array() >= 0.0).all()) bad("kd must not be negative");
  if (!(profile.armature.array() >= 0.0).all() || !(profile.damping.array() >= 0.0).all() || !(profile.frictionloss.array() >= 0.0).all())
    bad("armature, damping and frictionloss must not be negative");
  if (profile.base_command_delay_s < 0.0 || profile.arm_command_delay_s < 0.0 || profile.base_state_delay_s < 0.0 ||
      profile.arm_state_delay_s < 0.0)
    bad("delays must not be negative");
  if (!(profile.base_lag_s.array() >= 0.0).all()) bad("base_lag_s must not be negative");
  if (!(profile.jtc_rate_hz > 0.0)) bad("jtc_rate_hz must be positive");
  if (!(profile.effective_track_m > 0.0) || !(profile.wheel_speed_max > 0.0)) bad("effective_track_m and wheel_speed_max must be positive");
  if (profile.base_model == BaseModel::Wheels && (!(profile.wheel_kv > 0.0) || !(profile.contact_mu > 0.0) || !(profile.contact_impratio > 0.0)))
    bad("wheel_kv, contact_mu and contact_impratio must be positive");
  if (profile.gain_rule.on && !(profile.gain_rule.bandwidth_hz > 0.0)) bad("gain_bandwidth_hz must be positive");
  if (!(profile.ff_accel_limit.array() >= 0.0).all()) bad("ff_accel_limit must not be negative");
  if (profile.skid_share.empty() || profile.skid_v.size() != profile.skid_share.size() || profile.skid_w.size() != profile.skid_share.size())
    bad("base_skid: share, v and w need equal, non-zero lengths");
  for (size_t i = 1; i < profile.skid_share.size(); ++i)
    if (!(profile.skid_share[i] > profile.skid_share[i - 1])) bad("base_skid: share knots must ascend");
  auto positive = [](double x) { return std::isfinite(x) && x > 0.0; };
  if (!(profile.skid_share.front() >= 0.0) || !std::all_of(profile.skid_v.begin(), profile.skid_v.end(), positive) ||
      !std::all_of(profile.skid_w.begin(), profile.skid_w.end(), positive) || !positive(profile.skid_w_in_place))
    bad("base_skid: shares non-negative, factors finite and positive");
}

namespace
{
// The input's entries, checked; every error names the entry.
[[noreturn]] void bad_entry(const std::string & where, const std::string & what)
{
  throw std::invalid_argument("replay: " + where + ": " + what);
}

double finite(const json & j, const std::string & where)
{
  if (!j.is_number()) bad_entry(where, "must be a number");
  const double v = j.get<double>();
  if (!std::isfinite(v)) bad_entry(where, "must be finite");
  return v;
}

std::vector<double> finite_list(const json & j, size_t n, const std::string & where)
{
  if (!j.is_array() || j.size() != n) bad_entry(where, "must list " + std::to_string(n) + " numbers");
  std::vector<double> out;
  for (size_t i = 0; i < n; ++i) out.push_back(finite(j[i], where));
  return out;
}

Vec6 finite_vec6(const json & j, const std::string & where)
{
  const auto v = finite_list(j, 6, where);
  return Eigen::Map<const Vec6>(v.data());
}

// Every key of `j` must be one of `allowed`.
void only(const json & j, std::initializer_list<const char *> allowed, const std::string & where)
{
  if (!j.is_object()) bad_entry(where, "must be an object");
  for (const auto & item : j.items()) {
    bool known = false;
    for (const char * key : allowed) known |= item.key() == key;
    if (!known) bad_entry(where + "." + item.key(), "is not a known entry");
  }
}

const json & entry(const json & j, const char * key, const std::string & where)
{
  if (!j.is_object() || !j.contains(key)) bad_entry(where, std::string("needs ") + key);
  return j.at(key);
}
}  // namespace

json replay(const json & input, RobotProfile profile, const std::string & site_mjcf)
{
  if (!input.is_object()) throw std::invalid_argument("replay: the input must be a JSON object");
  for (const auto & [key, value] : input.items())
    if (key != "start" && key != "duration_s" && key != "sample_period_s" && key != "base_commands" &&
        key != "arm_streams" && key != "params" && key != "world" && key != "seed" && key != "scenario" &&
        key != "catalog")
      bad_entry(key, "is not a known entry");
  if (input.contains("params")) apply_overrides(profile, input.at("params"));

  // the world: a scenario of the catalog (its site, obstacles and movers, and by default its start), or a site alone
  ScenarioSetup setup;
  std::string model = site_mjcf;
  std::optional<Scenario> scenario;
  if (input.contains("scenario")) {
    if (!input.at("scenario").is_string()) bad_entry("scenario", "must be a scenario's name");
    if (input.contains("world")) bad_entry("world", "a scenario brings its own site");
    if (input.contains("catalog") && !input.at("catalog").is_string()) bad_entry("catalog", "must be a catalog file's path");
    std::optional<ScenarioCatalog> catalog;
    try {
      catalog = input.contains("catalog") ? ScenarioCatalog(input.at("catalog").get<std::string>()) : ScenarioCatalog();
    } catch (const std::runtime_error & e) {
      bad_entry("catalog", e.what());
    }
    try {
      scenario = catalog->get(input.at("scenario").get<std::string>());
    } catch (const std::runtime_error & e) {
      bad_entry("scenario", e.what());
    }
    setup = to_setup(*scenario);
    model = site_model_path(*scenario);
  } else {
    if (input.contains("catalog")) bad_entry("catalog", "goes with a scenario");
    // "world": "site" (the given site, default) or "ground" (the ground alone: calibration replays)
    const json world = input.value("world", json("site"));
    if (world == "ground") model = data_dir() + "/sites/ground.xml";
    else if (world != "site") bad_entry("world", "must be site or ground, not " + world.dump());
  }
  Pose2 base;
  Vec6 q0;
  if (input.contains("start")) {
    const json & start = input.at("start");
    only(start, {"base", "q"}, "start");
    const auto b = finite_list(entry(start, "base", "start"), 3, "start.base");
    base = {b[0], b[1], b[2]};
    q0 = finite_vec6(entry(start, "q", "start"), "start.q");
  } else if (scenario) {
    base = scenario->start;
    q0 = start_joints(*scenario, profile);
  } else {
    bad_entry("start", "is needed without a scenario");
  }
  const double duration = finite(entry(input, "duration_s", "input"), "duration_s");
  if (!(duration > 0.0)) bad_entry("duration_s", "must be positive");
  const double period = input.contains("sample_period_s") ? finite(input.at("sample_period_s"), "sample_period_s") : 0.02;
  const long every = std::lround(period / kPhysicsStepS);
  if (every < 1 || std::abs(every * kPhysicsStepS - period) > 1e-9)
    throw std::invalid_argument("replay: sample_period_s must be a multiple of 2 ms");

  // the base commands: [t, v, omega] at strictly increasing times
  std::vector<std::array<double, 3>> commands;
  const json base_commands = input.value("base_commands", json::array());
  if (!base_commands.is_array()) bad_entry("base_commands", "must be a list");
  for (size_t i = 0; i < base_commands.size(); ++i) {
    const std::string where = "base_commands[" + std::to_string(i) + "]";
    const auto c = finite_list(base_commands[i], 3, where);
    if (c[0] < 0.0) bad_entry(where, "its time must not be negative");
    if (!commands.empty() && !(c[0] > commands.back()[0])) bad_entry(where, "its time must come after the one before");
    commands.push_back({c[0], c[1], c[2]});
  }

  // the recorded arm streams, by receipt time; one without "start" (an unstamped trajectory) starts on receipt, after
  // the arm's delay, as the closed loop's do
  std::vector<std::pair<double, ArmReference>> streams;
  const json arm_streams = input.value("arm_streams", json::array());
  if (!arm_streams.is_array()) bad_entry("arm_streams", "must be a list");
  for (size_t i = 0; i < arm_streams.size(); ++i) {
    const std::string where = "arm_streams[" + std::to_string(i) + "]";
    const json & s = arm_streams[i];
    only(s, {"t", "start", "points"}, where);
    ArmReference r;
    const double receipt = finite(entry(s, "t", where), where + ".t");
    if (receipt < 0.0) bad_entry(where + ".t", "must not be negative");
    r.start_time = s.contains("start") && !s.at("start").is_null() ? finite(s.at("start"), where + ".start") : receipt;
    const json & points = entry(s, "points", where);
    if (!points.is_array()) bad_entry(where + ".points", "must be a list");
    for (size_t k = 0; k < points.size(); ++k) {
      const std::string at = where + ".points[" + std::to_string(k) + "]";
      only(points[k], {"t", "q", "v"}, at);
      const double t = finite(entry(points[k], "t", at), at + ".t");
      if (!r.points.empty() && !(t > r.points.back().t)) bad_entry(at, "its time must come after the one before");
      r.points.push_back({t, finite_vec6(entry(points[k], "q", at), at), finite_vec6(entry(points[k], "v", at), at)});
    }
    streams.emplace_back(receipt, std::move(r));
  }
  std::stable_sort(streams.begin(), streams.end(), [](const auto & a, const auto & b) { return a.first < b.first; });

  const json seed = input.value("seed", json(1));
  if (!seed.is_number_unsigned() && !(seed.is_number_integer() && seed.get<long long>() >= 0))
    bad_entry("seed", "must be a whole number from 0");
  Plant plant(profile, model, PlantMode::Realistic);
  plant.reset(setup, base, q0, seed.get<uint64_t>());
  json out = {{"t", json::array()},  {"base", json::array()}, {"twist", json::array()},
              {"q", json::array()},  {"qd", json::array()},   {"q_ref", json::array()}};
  auto record = [&](const PlantState & s) {
    out["t"].push_back(s.t);
    out["base"].push_back({s.base.x, s.base.y, s.base.yaw});
    out["twist"].push_back({s.v, s.omega});
    out["q"].push_back(list(s.q));
    out["qd"].push_back(list(s.qd));
    out["q_ref"].push_back(list(s.q_ref));
  };
  record(plant.state());
  size_t next_command = 0, next_stream = 0;
  PlantCommand c;
  bool changed = true;
  const long steps = std::lround(duration / kPhysicsStepS);
  for (long k = 0; k < steps; ++k) {
    const double t = k * kPhysicsStepS;
    while (next_command < commands.size() && commands[next_command][0] <= t + 1e-9) {
      c.v = commands[next_command][1];
      c.omega = commands[next_command][2];
      ++next_command;
      changed = true;
    }
    while (next_stream < streams.size() && streams[next_stream].first <= t + 1e-9) {
      c.arm = streams[next_stream].second;
      ++next_stream;
      changed = true;
    }
    if (changed) c.stamp = t;  // a new command arrives now (the plant's command delay follows)
    changed = false;
    plant.step(c, kPhysicsStepS);
    if ((k + 1) % every == 0) record(plant.state());
  }
  out["contacts"] = plant.substep_contacts();
  out["movers"] = json::array();
  for (const auto & m : plant.mover_status())
    out["movers"].push_back({{"name", m.name}, {"x", m.position.x()}, {"y", m.position.y()}, {"walked_m", m.walked},
                             {"blocked_s", m.blocked_s}, {"triggered", m.triggered}, {"finished", m.finished}});
  auto & p = out["params"];
  p["base_command_delay_s"] = profile.base_command_delay_s;
  p["arm_command_delay_s"] = profile.arm_command_delay_s;
  p["base_state_delay_s"] = profile.base_state_delay_s;
  p["arm_state_delay_s"] = profile.arm_state_delay_s;
  p["base_lag_s"] = {profile.base_lag_s(0), profile.base_lag_s(1)};
  p["base_slip"] = {profile.base_slip(0), profile.base_slip(1)};
  p["kp"] = list(plant.profile().kp);  // resolved: under a gain rule, at reset
  p["kd"] = list(plant.profile().kd);
  p["base_model"] = profile.base_model == BaseModel::Wheels ? "wheels" : "planar";
  p["effective_track_m"] = profile.effective_track_m;
  p["wheel_speed_max"] = profile.wheel_speed_max;
  p["wheel_kv"] = profile.wheel_kv;
  p["contact_mu"] = profile.contact_mu;
  p["contact_impratio"] = profile.contact_impratio;
  if (profile.gain_rule.on) p["gain_bandwidth_hz"] = profile.gain_rule.bandwidth_hz;
  p["jtc_rate_hz"] = profile.jtc_rate_hz;
  p["ff_accel_limit"] = list(profile.ff_accel_limit);
  p["armature"] = list(profile.armature);
  p["damping"] = list(profile.damping);
  p["frictionloss"] = list(profile.frictionloss);
  p["base_breakaway"] = profile.base_breakaway;
  p["base_skid"] = {{"share", profile.skid_share}, {"v", profile.skid_v}, {"w", profile.skid_w}, {"w_in_place", profile.skid_w_in_place}};
  p["gravity_ff"] = profile.gravity_ff;
  p["motion_ff"] = profile.motion_ff;
  return out;
}
}  // namespace site_testbed

// The run's ground truth from the plant.
#include "site_testbed_ros/truth_recorder.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <utility>

namespace site_testbed_ros
{
namespace
{
nlohmann::json finite_or_null(double v) { return std::isfinite(v) ? nlohmann::json(v) : nlohmann::json(nullptr); }
}  // namespace

TruthRecorder::TruthRecorder(std::string path, nlohmann::json header) : path_(std::move(path)), header_(std::move(header))
{
  // an earlier run's record in the same directory is not this run's
  std::filesystem::remove(path_);
  std::filesystem::remove(path_ + ".partial");
}

TruthRecorder::~TruthRecorder()
{
  if (finished_) return;
  try {
    write();
  } catch (...) {  // a destructor must not throw; the file is then missing, which the runner reports
  }
}

void TruthRecorder::tick(const site_testbed::GroundTruth & g, double t)
{
  if (!g.contacts.empty()) {
    ++contact_ticks_;
    if (!first_contact_t_) first_contact_t_ = t;
  }
  if (g.min_clearance_m < min_clearance_) {
    min_clearance_ = g.min_clearance_m;
    min_clearance_t_ = t;
  }
  min_self_clearance_ = std::min(min_self_clearance_, g.min_self_clearance_m);
}

void TruthRecorder::finish(long substep_contacts, nlohmann::json extra)
{
  substep_contacts_ = substep_contacts;
  timing_ = std::move(extra);
  finished_ = true;
  write();
}

nlohmann::json TruthRecorder::record() const
{
  nlohmann::json r = header_;
  r["plant_contacts"] = contact_ticks_;
  r["plant_substep_contacts"] = substep_contacts_ ? nlohmann::json(*substep_contacts_) : nlohmann::json(nullptr);
  r["plant_min_clearance_m"] = finite_or_null(min_clearance_);
  r["plant_min_self_clearance_m"] = finite_or_null(min_self_clearance_);
  r["first_contact_t"] = first_contact_t_ ? nlohmann::json(*first_contact_t_) : nlohmann::json(nullptr);
  r["plant_min_clearance_t"] = min_clearance_t_ ? nlohmann::json(*min_clearance_t_) : nlohmann::json(nullptr);
  for (const auto & [key, value] : timing_.items()) r[key] = value;
  r["finished"] = finished_;
  return r;
}

void TruthRecorder::write() const
{
  {  // through a .partial and a rename: the record is whole or absent
    std::ofstream out(path_ + ".partial");
    out << record().dump(2) << "\n";
    if (!out.flush()) throw std::runtime_error("cannot write " + path_ + ".partial");
  }
  std::filesystem::rename(path_ + ".partial", path_);
}
}  // namespace site_testbed_ros

#include "site_testbed/lidar.hpp"

#include <deque>
#include <map>
#include <stdexcept>
#include <string>

#include "mid360/lidar.hpp"
#include "mid360/pattern.hpp"

namespace site_testbed
{
namespace
{
bool starts_with(const char * name, const char * prefix) { return name && std::string(name).rfind(prefix, 0) == 0; }

HitClass class_of(const char * name)
{
  if (!name) return HitClass::Other;
  const std::string n(name);
  if (n == "ground") return HitClass::Ground;
  if (n == "robot/panel") return HitClass::Panel;
  if (starts_with(name, "robot/")) return HitClass::Robot;
  if (starts_with(name, "site/")) return HitClass::Site;
  if (starts_with(name, "scenario/")) return HitClass::Scenario;
  if (starts_with(name, "mover/") || starts_with(name, "reserved/")) return HitClass::Mover;  // both move mid-run
  return HitClass::Other;
}

mid360::LidarParams to_mid360(const LidarParams & p, ScanMode mode, int site)
{
  mid360::LidarParams q;
  q.site = site;
  q.rate_hz = p.rate_hz;
  q.points_per_scan = p.points_per_scan;
  q.min_range_m = p.min_range_m;
  q.max_range_m = p.max_range_m;
  q.sigma_m = p.sigma_m;
  q.dropout = p.dropout;
  q.mode = mode == ScanMode::Instant ? mid360::ScanMode::Instant : mid360::ScanMode::Sweep;
  q.tree = p.static_bvh ? mid360::TreeUse::Auto : mid360::TreeUse::Off;
  q.exclude_body = -1;  // the robot sees itself
  return q;
}
}  // namespace

struct Lidar::Impl
{
  LidarParams params;
  std::shared_ptr<const mid360::ScanPattern> pattern;
  std::unique_ptr<mid360::Lidar> lidar;  // built at attach (it needs the site's id)
  std::vector<HitClass> classes;
  // the configuration each advance call was given, by its time, until the scans cast then are out
  std::map<double, AcquisitionState> robots;
  std::deque<PlantScan> done;
};

Lidar::Lidar(const LidarParams & params, const std::string & pattern_path, ScanMode mode)
: impl_(std::make_unique<Impl>()), mode_(mode)
{
  impl_->params = params;
  impl_->pattern = std::make_shared<const mid360::ScanPattern>(mid360::load_pattern(pattern_path));
  mid360::Lidar check(to_mid360(params, mode, -1), impl_->pattern);  // the parameters, checked now
}

Lidar::~Lidar() = default;

void Lidar::attach(const mjModel * m, const mjData * d, uint64_t seed, double t)
{
  const int site = mj_name2id(m, mjOBJ_SITE, impl_->params.site.c_str());
  if (site < 0) throw std::runtime_error("Lidar: the model has no site " + impl_->params.site);
  auto lidar = std::make_unique<mid360::Lidar>(to_mid360(impl_->params, mode_, site), impl_->pattern);
  lidar->attach(m, d, seed, t);
  impl_->lidar = std::move(lidar);
  impl_->classes.assign(m->ngeom, HitClass::Other);
  for (int g = 0; g < m->ngeom; ++g) impl_->classes[g] = class_of(mj_id2name(m, mjOBJ_GEOM, g));
  impl_->robots.clear();
  impl_->done.clear();
}

void Lidar::advance(const mjModel * m, mjData * d, double t, const AcquisitionState & robot)
{
  if (!impl_->lidar) throw std::logic_error("Lidar: advance before attach");
  impl_->robots.try_emplace(t, robot);  // only the first call at a time can cast at it
  impl_->lidar->advance(m, d, t);
  while (auto scan = impl_->lidar->take_scan()) {
    PlantScan out;
    out.scan = scan->scan;
    out.t_start = scan->t_start;
    out.t_end = scan->t_end;
    out.rays = scan->rays;
    out.cast_s = scan->cast_s;
    out.points = std::move(scan->points);
    out.dt = std::move(scan->dt);
    out.ray = std::move(scan->ray);
    out.geom = std::move(scan->geom);
    out.cls.reserve(out.geom.size());
    for (const int g : out.geom) out.cls.push_back(impl_->classes[g]);
    out.batches.reserve(scan->batches.size());
    for (const auto & b : scan->batches) {
      const auto r = impl_->robots.find(b.t);  // a batch is cast at its advance call's time
      out.batches.push_back({b.t, b.first_point, b.points, b.first_ray, b.rays, b.sensor_position, b.sensor_rotation,
                             r == impl_->robots.end() ? AcquisitionState{} : r->second});
    }
    // the next scan's casts come after this one's end (a call that ends a scan may also start the next: keep t_end)
    impl_->robots.erase(impl_->robots.begin(), impl_->robots.lower_bound(out.t_end));
    impl_->done.push_back(std::move(out));
  }
}

std::optional<PlantScan> Lidar::take_scan()
{
  if (impl_->done.empty()) return std::nullopt;
  PlantScan out = std::move(impl_->done.front());
  impl_->done.pop_front();
  return out;
}
}  // namespace site_testbed

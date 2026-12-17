#include "site_testbed/movers.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>

namespace site_testbed
{
MoverMotion::MoverMotion(const MoverSpec & spec) : spec_(spec), length_((spec.end - spec.start).norm()), position_(spec.start)
{
  if (!spec.start.allFinite() || !spec.end.allFinite()) throw std::out_of_range(spec.name + ": mover end points must be finite");
  if (!(spec.speed_mps > 0.0 && spec.speed_mps <= 2.0)) throw std::out_of_range(spec.name + ": mover speed must be in (0, 2] m/s");
  if (!(spec.trigger_distance_m > 0.0 && spec.trigger_distance_m <= 20.0))
    throw std::out_of_range(spec.name + ": trigger distance must be in (0, 20] m");
  if (spec.crossings < 1 || spec.crossings > 10) throw std::out_of_range(spec.name + ": crossings must be 1 to 10");
  if (!(length_ >= 0.1)) throw std::out_of_range(spec.name + ": mover segment must be at least 0.1 m long");
  if (!(spec.dwell_s >= 0.0 && spec.dwell_s <= 600.0)) throw std::out_of_range(spec.name + ": dwell must be in [0, 600] s");
}

double MoverMotion::owed_dwell(double walked, double dwelled) const
{
  if (spec_.dwell_s <= 0.0) return 0.0;
  const int done = std::min(spec_.crossings, static_cast<int>(std::floor(walked / length_ + 1e-9)));
  // `done` already counts an end reached within rounding (the same test as advance()'s): no second tolerance here
  if (done < 1 || done >= spec_.crossings) return 0.0;
  return std::max(0.0, done * spec_.dwell_s - dwelled);
}

std::pair<double, double> MoverMotion::advance(double walked, double dwelled, double step) const
{
  const double total = spec_.crossings * length_;
  if (spec_.dwell_s <= 0.0) return {std::min(walked + spec_.speed_mps * step, total), dwelled};  // as before 5C
  double left = std::max(0.0, step);
  while (left > 1e-12 && walked < total) {
    const double owed = owed_dwell(walked, dwelled);
    if (owed > 1e-12) {
      const double d = std::min(owed, left);
      dwelled += d;
      left -= d;
      continue;
    }
    const int done = std::min(spec_.crossings, static_cast<int>(std::floor(walked / length_ + 1e-9)));
    const double boundary = std::min(total, (done + 1) * length_);
    const double walk = std::min(boundary - walked, spec_.speed_mps * left);
    if (walk >= boundary - walked) {
      left -= (boundary - walked) / spec_.speed_mps;
      walked = boundary;
    } else {
      walked += walk;
      left = 0.0;
    }
  }
  return {walked, dwelled};
}

Eigen::Vector2d MoverMotion::next(double t, const Eigen::Vector2d & robot)
{
  if (!trigger_time_) {
    if ((robot - 0.5 * (spec_.start + spec_.end)).norm() > spec_.trigger_distance_m) {
      previous_time_ = t;
      return position_;
    }
    trigger_time_ = t;
    previous_time_ = t;
  }
  const double step = previous_time_ ? std::max(0.0, t - *previous_time_) : 0.0;
  return position_at(advance(walked_, dwelled_, step).first);
}

void MoverMotion::commit(double t, const Eigen::Vector2d & p)
{
  if (trigger_time_ && previous_time_)
    std::tie(walked_, dwelled_) = advance(walked_, dwelled_, std::max(0.0, t - *previous_time_));
  previous_time_ = t;
  position_ = p;
}

void MoverMotion::hold(double t)
{
  if (trigger_time_ && previous_time_ && !finished()) {
    const double step = std::max(0.0, t - *previous_time_);
    const double standing = std::min(step, owed_dwell(walked_, dwelled_));  // 0 without a dwell
    if (standing > 0.0) {
      dwelled_ += standing;
      blocked_s_ += step - standing;
    } else {
      blocked_s_ += step;
    }
  }
  previous_time_ = t;
}

Eigen::Vector2d MoverMotion::position_at(double distance) const
{
  const double clamped = std::clamp(distance, 0.0, spec_.crossings * length_);
  const int leg = std::min(static_cast<int>(std::floor(clamped / length_)), spec_.crossings - 1);
  double along = (clamped - leg * length_) / length_;
  if (leg % 2 == 1) along = 1.0 - along;  // return leg: end -> start
  return spec_.start + along * (spec_.end - spec_.start);
}
}  // namespace site_testbed

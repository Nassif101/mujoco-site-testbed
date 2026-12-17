#include "site_testbed/pacer.hpp"

#include <algorithm>
#include <utility>

namespace site_testbed
{
Pacer::Pacer(double real_time_factor, std::function<double()> wall_now, std::function<void(double)> sleep_until)
: factor_(real_time_factor), wall_now_(std::move(wall_now)), sleep_until_(std::move(sleep_until)), origin_(wall_now_()), start_(origin_)
{
}

void Pacer::wait_for(double sim_t)
{
  ++steps_;
  const double due = start_ + sim_t / factor_;
  const double now = wall_now_();
  if (now < due) {
    sleep_until_(due);
    return;
  }
  const double lag = now - due;
  max_lag_s_ = std::max(max_lag_s_, lag);
  if (lag > kLateS) ++late_steps_;
  if (lag > kStallS) {
    ++stalls_;
    start_ += lag;  // the schedule restarts from now
  }
}

double Pacer::achieved_factor(double sim_t) const
{
  const double wall = wall_now_() - origin_;
  return wall > 0.0 ? sim_t / wall : 0.0;
}
}  // namespace site_testbed

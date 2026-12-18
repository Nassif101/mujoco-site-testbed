#include "realtime.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace site_testbed
{
namespace
{
constexpr double kStepS = 0.002;  // the physics step: the simulator steps one at a time, paced
constexpr double kCycleS = 0.02;  // a controller's cycle: a snapshot every 10 steps
constexpr int kStepsPerCycle = 10;
}  // namespace

RealtimeClock steady_realtime_clock()
{
  using Clock = std::chrono::steady_clock;
  return {[] { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); },
          [](double until) {
            std::this_thread::sleep_until(
              Clock::time_point(std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(until))));
          }};
}

RealtimePlant::RealtimePlant(Plant & plant, RealtimeClock clock, std::function<void()> observer)
: plant_(plant), clock_(std::move(clock)), observer_(std::move(observer))
{
  if (plant_.mode() != PlantMode::Realistic) throw std::invalid_argument("real time: the realistic mode only");
  if (!clock_.wall_now || !clock_.sleep_until) throw std::invalid_argument("real time: a clock is needed");
  now_.store(plant_.data()->time, std::memory_order_release);
  held_ = take_snapshot();
}

RealtimePlant::~RealtimePlant() { stop(); }

void RealtimePlant::stop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    quit_ = true;
  }
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
}

RealtimeStats RealtimePlant::stats() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}

std::exception_ptr RealtimePlant::error() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return error_;
}

std::optional<PlantScan> RealtimePlant::scan()
{
  if (scans_.empty()) return std::nullopt;
  PlantScan s = std::move(scans_.front());
  scans_.pop_front();
  return s;
}

void RealtimePlant::step(const PlantCommand & command, double dt)
{
  if (std::abs(dt - kCycleS) > 1e-9) throw std::invalid_argument("real time: a step is the 20 ms cycle");
  const double t = held_.state.t, handed = now();
  Snapshot newest;
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (error_) std::rethrow_exception(error_);
    if (quit_) throw std::logic_error("real time: the simulator was stopped");
    command_ = command;
    ++stats_.cycles;
    stats_.hand_over_latency_s.push_back(handed - t);
    // the cycle's end had passed (or was reached): the command acted on none of the cycle's steps
    if (handed >= t + dt - 1e-9) ++stats_.late_cycles;
    if (!started_) {  // the first cycle starts the simulator, its command set: its clock and the wall's begin together
      pacer_.emplace(1.0, clock_.wall_now, clock_.sleep_until);
      thread_ = std::thread([this] { run(); });
      started_ = true;  // after the thread exists: a start that threw is tried again at the next step
    }
    cv_.wait(lock, [&] { return quit_ || (!snapshots_.empty() && snapshots_.back().state.t >= t + dt - 1e-9); });
    if (error_) std::rethrow_exception(error_);
    if (snapshots_.empty() || snapshots_.back().state.t < t + dt - 1e-9)
      throw std::logic_error("real time: the simulator was stopped");
    newest = std::move(snapshots_.back());  // a late controller works from the newest state
    snapshots_.clear();
    while (!scan_queue_.empty()) {  // every scan up to the newest snapshot (none later is queued yet)
      scans_.push_back(std::move(scan_queue_.front()));
      scan_queue_.pop_front();
    }
    advanced_ = std::max(1L, std::lround((newest.state.t - t) / dt));
    if (advanced_ > 1) stats_.skipped_cycles += advanced_ - 1;
  }
  held_ = std::move(newest);
}

RealtimePlant::Snapshot RealtimePlant::take_snapshot() const
{
  return {plant_.state(), plant_.true_state(), plant_.base_at_rest()};
}

void RealtimePlant::run()
{
  try {
    simulate();
  } catch (...) {  // the simulator stops on any exception; the controller hears it at its step()
    {
      std::lock_guard<std::mutex> lock(mutex_);
      error_ = std::current_exception();
      quit_ = true;
    }
    cv_.notify_all();
  }
}

void RealtimePlant::simulate()
{
  Pacer & pacer = *pacer_;  // made at the first step(): the simulator's time t0 is the wall clock then
  const double t0 = plant_.data()->time;
  long n = 0;
  for (;;) {
    pacer.wait_for(static_cast<double>(n + 1) * kStepS);  // the step's end is not reached before its wall time
    PlantCommand command;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (quit_) return;
      command = command_;
    }
    plant_.step(command, kStepS);
    ++n;
    now_.store(t0 + static_cast<double>(n) * kStepS, std::memory_order_release);
    if (n % kStepsPerCycle != 0) {
      std::lock_guard<std::mutex> lock(mutex_);  // the pacing's counts at every step (a stall between snapshots too)
      stats_.steps = pacer.steps();
      stats_.late_steps = pacer.late_steps();
      stats_.stalls = pacer.stalls();
      stats_.max_step_lag_s = pacer.max_lag_s();
      continue;
    }
    if (observer_) observer_();
    Snapshot s = take_snapshot();
    std::deque<PlantScan> scans;
    while (auto scan = plant_.scan()) scans.push_back(std::move(*scan));
    {
      std::lock_guard<std::mutex> lock(mutex_);
      snapshots_.push_back(std::move(s));
      for (auto & scan : scans) scan_queue_.push_back(std::move(scan));
      stats_.steps = pacer.steps();
      stats_.late_steps = pacer.late_steps();
      stats_.stalls = pacer.stalls();
      stats_.max_step_lag_s = pacer.max_lag_s();
      stats_.achieved_factor = pacer.achieved_factor(static_cast<double>(n) * kStepS);
    }
    cv_.notify_all();
  }
}
}  // namespace site_testbed

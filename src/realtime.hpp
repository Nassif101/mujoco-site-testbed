#pragma once
// The plant on a thread of its own, paced at real time, so the world never waits for the controller. The simulator
// thread steps 2 ms at a time under the latest command handed over; every 20 ms of simulated time it takes a snapshot
// of what a controller reads and calls the observer. step() hands a command over and returns once the snapshot at the
// next cycle boundary exists, or at once with the newest snapshot when the controller is late (the cycles between are
// skipped: cycles_advanced). The controller's thread reads snapshots only, never the live plant. Realistic mode only.
#include <atomic>
#include <condition_variable>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include "site_testbed/pacer.hpp"
#include "site_testbed/plant.hpp"

namespace site_testbed
{
// The wall clock the simulator is paced by: now (s), and a sleep until a wall time.
struct RealtimeClock
{
  std::function<double()> wall_now;
  std::function<void(double)> sleep_until;
};
RealtimeClock steady_realtime_clock();

struct RealtimeStats
{
  // the simulator's 2 ms steps (the Pacer's counts): late by more than Pacer::kLateS, stalls more than kStallS behind
  long steps = 0, late_steps = 0, stalls = 0;
  double max_step_lag_s = 0.0, achieved_factor = 0.0;
  // the controller: its cycles, those whose command came at or after the cycle's end, and the cycles skipped (it took
  // a snapshot newer than the next one)
  long cycles = 0, late_cycles = 0, skipped_cycles = 0;
  std::vector<double> hand_over_latency_s;  // per cycle: the hand-over (the simulator's clock) minus the cycle's time
};

class RealtimePlant
{
public:
  // `plant`: reset and ready, the lidar switched on or not; it is the simulator thread's from the first step() until
  // stop(). `observer`: called on the simulator thread after every 20 ms cycle, the skipped ones too, with the plant
  // at the cycle's end. std::invalid_argument for the ideal mode or a clock with a part missing.
  explicit RealtimePlant(Plant & plant, RealtimeClock clock = steady_realtime_clock(),
                         std::function<void()> observer = {});
  ~RealtimePlant();  // stop()
  RealtimePlant(const RealtimePlant &) = delete;
  RealtimePlant & operator=(const RealtimePlant &) = delete;

  // The simulator's clock (any thread): the time of the last step it ran.
  double now() const { return now_.load(std::memory_order_acquire); }
  // Ends the simulator (the run's end, or an error): the snapshot stays as step() last adopted it, and the plant is
  // the caller's again. Idempotent. Waits for the simulator's current sleep to end (one 2 ms step with the steady
  // clock; a test's clock must move or close).
  void stop();
  // What the simulator thread threw (the plant, or the observer); null: nothing. step() throws it too, so after stop()
  // this tells of an error that came after the controller's last step.
  std::exception_ptr error() const;
  RealtimeStats stats() const;

  // The controller's side: the newest snapshot it holds.
  const PlantState & state() const { return held_.state; }
  const PlantState & true_state() const { return held_.true_state; }
  bool base_at_rest() const { return held_.base_at_rest; }
  std::optional<PlantScan> scan();  // the scans finished up to the snapshot, oldest first
  long cycles_advanced() const { return advanced_; }
  // Hands `command` over and waits for the snapshot at state().t + dt; later ones are taken with it when they exist
  // already. dt is the 20 ms cycle (std::invalid_argument otherwise). What the simulator threw is thrown again here;
  // std::logic_error after stop().
  void step(const PlantCommand & command, double dt);

private:
  struct Snapshot
  {
    PlantState state, true_state;
    bool base_at_rest = true;
  };
  void run();  // the simulator thread: simulate(), any exception kept for step()
  void simulate();
  Snapshot take_snapshot() const;

  Plant & plant_;
  RealtimeClock clock_;
  std::function<void()> observer_;
  // the controller's side
  Snapshot held_;
  long advanced_ = 1;
  std::deque<PlantScan> scans_;
  // shared with the simulator thread (mutex_)
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  PlantCommand command_;            // the latest handed over
  std::deque<Snapshot> snapshots_;  // taken, not yet adopted by the controller
  std::deque<PlantScan> scan_queue_;
  RealtimeStats stats_;
  bool started_ = false, quit_ = false;
  std::exception_ptr error_;     // what the simulator thread threw
  std::optional<Pacer> pacer_;   // made at the first step(), then the simulator thread's
  std::atomic<double> now_{0.0};
  std::thread thread_;
};
}  // namespace site_testbed

#pragma once
// Open-loop replay of recorded commands through the realistic plant (for calibration against recordings and for
// examples): JSON in, JSON out, no ROS. Input:
//   {"scenario": NAME,                                            // optional: a catalog scenario (its site, obstacles,
//                                                                 // movers and, without "start", its start)
//    "catalog": PATH,                                             // optional: another catalog than the test bed's
//                                                                 // (a relative path: from the working directory)
//    "start": {"base": [x, y, yaw], "q": [6]}, "duration_s": D, "sample_period_s": 0.02,
//    "base_commands": [[t, v, omega], ...],                       // as the base received them, t from the start,
//                                                                 // strictly increasing
//    "arm_streams": [{"t": receipt, "start": jtc_start, "points": [{"t": .., "q": [6], "v": [6]}, ..]}, ..],
//                                                                 // "start" only for a stamped stream; absent: on
//                                                                 // receipt (its output crosses arm_command_delay_s)
//    "params": {"arm_command_delay_s": .., "kp": [6], ..},        // optional profile overrides (apply_overrides)
//    "world": "site" | "ground",                                  // without a scenario: `site_mjcf` (default) or
//                                                                 // data_dir()/sites/ground.xml
//    "seed": 1}                                                   // the plant's seed (default 1)
// A base command holds until the next one; with none for longer than the profile's stale_s the base brakes to a stop
// (a recording's commands come every few tens of milliseconds).
// Output: {"t": [..] (the times the states are reported), "base": [[x, y, yaw]], "twist": [[v, omega]] (as measured
// base_state_delay before t), "q": [[6]], "qd": [[6]] (as measured arm_state_delay before t), "q_ref": [[6]] (the JTC's
// reference at t), "contacts": the physics substeps with a robot contact, "movers": [{"name", "x", "y", "walked_m",
// "blocked_s", "triggered", "finished"}] at the end, "params": {..}}.
#include <nlohmann/json.hpp>
#include <string>

#include "site_testbed/robot_profile.hpp"

namespace site_testbed
{
// Overrides profile fields by name: scalars base_command_delay_s, arm_command_delay_s, base_state_delay_s,
// arm_state_delay_s, jtc_rate_hz, effective_track_m, wheel_speed_max, and for a wheels base wheel_kv, contact_mu,
// contact_impratio, for a gain rule gain_bandwidth_hz; the object base_skid; flags base_breakaway, gravity_ff,
// motion_ff; two-vectors base_lag_s, base_slip; six-vectors kp, kd (without a gain rule), armature, damping,
// frictionloss, ff_accel_limit; "name.i" sets one element (e.g. "kp.2"). Throws std::invalid_argument for an unknown
// name, a bad index or a value the plant cannot run with (kp <= 0, a negative delay, ...).
void apply_overrides(RobotProfile & profile, const nlohmann::json & params);

// Throws std::invalid_argument naming the entry for an unknown entry, a missing, mistyped or non-finite value, base
// command times that do not increase, an unknown scenario or world, or a bad override.
nlohmann::json replay(const nlohmann::json & input, RobotProfile profile, const std::string & site_mjcf);
}  // namespace site_testbed

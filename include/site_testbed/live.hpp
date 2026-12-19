#pragma once
// A live session: a controller on a scenario behind a TCP stream (PROTOCOL.md). One client at a time chooses the scenario,
// runs it at a speed, pauses it, steps it, places a body in the robot's way, and sees every cycle. A controller can add
// to the stream what it knows itself, and take commands of its own.
#include <nlohmann/json.hpp>

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "site_testbed/runner.hpp"
#include "site_testbed/types.hpp"

namespace site_testbed
{
// What a Controller may also be, to take part in a live session beyond driving the robot: a class that derives from both.
// The session makes every call on its own thread, between Controller::start and Controller::end, but for take_frames: once
// more after the end.
class LiveController
{
public:
  virtual ~LiveController() = default;
  // What it is and can do, into the session's Hello ("controller", beside its name), after Controller::start.
  virtual nlohmann::json describe() const { return nlohmann::json::object(); }
  // How it stands after the cycle, into the State frame ("controller").
  virtual nlohmann::json status() const { return nlohmann::json::object(); }
  // A command the session does not know. Returns the answer, an Event's header, or nothing for a command it does not know
  // either (the client gets an error event, as for an exception).
  virtual std::optional<nlohmann::json> command(const nlohmann::json & /*control*/, SimRobot & /*robot*/) { return std::nullopt; }
  // Its frames (encode) since the last call, in order: after every cycle and every command.
  virtual std::vector<std::string> take_frames() { return {}; }
  // What a client that connects in the middle of a run needs of what went before.
  virtual std::vector<std::string> resync_frames() const { return {}; }
};

struct LiveOptions
{
  int port = 7700;           // 0: any free one
  bool any_address = false;  // listen on every interface, not only on this machine's loopback: the stream has no password
  std::string catalog;       // empty: the test bed's (data_dir())
  PlantMode mode = PlantMode::Realistic;
  bool lidar = true;
  // A run log of what is streamed; empty: none. Every run gets a file: run.mmlog, run-2.mmlog, ..., replacing one that is
  // there.
  std::string log;
};

// The simulation and the controller take turns on one thread, whatever the speed, so the same commands at the same
// cycles give the same run. The controller is started at every reset and ended before the next, when it fails and when
// serve() returns; it must outlive the session. It finds the newest 10 scans it has not read (SimRobot::scan).
class LiveSession
{
public:
  // Throws std::runtime_error for a bad catalog or a port it cannot listen on.
  LiveSession(const LiveOptions & options, Controller & controller);
  ~LiveSession();
  LiveSession(const LiveSession &) = delete;
  LiveSession & operator=(const LiveSession &) = delete;
  int port() const;
  // Serves one client after the other until `stop`. A client that leaves pauses the run; the next one finds it as it was.
  // Throws std::runtime_error at the end when a log could not be completed.
  void serve(const std::atomic<bool> & stop);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace site_testbed

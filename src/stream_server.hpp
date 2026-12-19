#pragma once
// The live stream's transport: a TCP listener with one client at a time (a second one waits until the first has left),
// frames (frames.hpp) out, the client's commands in. Nothing here blocks beyond poll()'s timeout.
#include <nlohmann/json.hpp>

#include <cstddef>
#include <string>
#include <vector>

namespace site_testbed
{
class StreamServer
{
public:
  // Listens on `port` (0: any free one) of the loopback interface, or of every interface with `any_address`: the stream
  // has no authentication, so open it only to a network you trust. Throws std::runtime_error naming a port it cannot
  // listen on.
  explicit StreamServer(int port, std::size_t backlog_cap = 4u << 20, bool any_address = false);
  ~StreamServer();
  StreamServer(const StreamServer &) = delete;
  StreamServer & operator=(const StreamServer &) = delete;

  int port() const { return port_; }
  // Takes a waiting client when none is connected, reads what the client sent and sends what it can of the backlog,
  // waiting at most `timeout_ms`. True: a client connected during this call.
  bool poll(int timeout_ms);
  bool connected() const { return client_ >= 0; }
  // The client's commands (a Control frame's JSON, not necessarily an object) since the last call. A malformed frame, or
  // one that announces more than 64 KiB, disconnects the client. So does closing its sending side: it has left, and
  // commands not yet taken are discarded.
  std::vector<nlohmann::json> take_controls();
  // Queues a frame for the client. A slow client's backlog is bounded: above `backlog_cap` bytes State, Scan, Plans and
  // Prediction frames are dropped and counted, the others still queue; a client far behind on those too is
  // disconnected. Without a client the frame goes nowhere.
  void send(const std::string & frame);
  // Sends what the socket takes at once, then closes the client.
  void disconnect();
  long dropped() const { return dropped_; }  // frames dropped since the start

private:
  void flush();
  void drop_client();

  int listen_ = -1, client_ = -1, port_ = 0;
  std::size_t cap_;
  std::string in_, out_;
  std::vector<nlohmann::json> controls_;
  long dropped_ = 0;
};
}  // namespace site_testbed

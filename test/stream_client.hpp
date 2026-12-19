#pragma once
// A blocking client of a stream, for the tests.
#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <functional>
#include <string>
#include <vector>

#include "site_testbed/frames.hpp"

namespace test_support
{
struct Frame
{
  site_testbed::FrameType type{};
  nlohmann::json header;
  std::vector<std::vector<float>> blocks;
};

class StreamClient
{
public:
  // `receive_buffer`: the socket's receive buffer in bytes (0: the system's); a small one lets a test fill it.
  explicit StreamClient(int port, int receive_buffer = 0)
  {
    fd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (receive_buffer > 0) setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &receive_buffer, sizeof receive_buffer);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<uint16_t>(port));
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    connected = connect(fd_, reinterpret_cast<sockaddr *>(&a), sizeof a) == 0;
  }
  ~StreamClient() { leave(); }
  StreamClient(const StreamClient &) = delete;
  StreamClient & operator=(const StreamClient &) = delete;

  void leave()
  {
    if (fd_ >= 0) close(fd_);
    fd_ = -1;
  }
  void send_bytes(const std::string & bytes)
  {
    ASSERT_EQ(::send(fd_, bytes.data(), bytes.size(), MSG_NOSIGNAL), static_cast<ssize_t>(bytes.size()));
  }
  void control(const nlohmann::json & command)
  {
    send_bytes(site_testbed::encode(site_testbed::FrameType::Control, command, {}));
  }
  // The next frame within `timeout_s`. False: none came, or the server closed the connection (`closed`).
  bool next(Frame & frame, double timeout_s = 10.0)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    for (;;) {
      size_t consumed = 0;
      if (site_testbed::decode(buffer_, frame.type, frame.header, frame.blocks, consumed)) {
        buffer_.erase(0, consumed);
        return true;
      }
      if (closed) return false;
      const double left = std::chrono::duration<double>(end - std::chrono::steady_clock::now()).count();
      pollfd p{fd_, POLLIN, 0};
      if (::poll(&p, 1, static_cast<int>(1000.0 * std::clamp(left, 0.0, 1.0))) <= 0) {  // at least one look, also with no time
        if (left <= 0.0) return false;
        continue;
      }
      char chunk[65536];
      const ssize_t n = recv(fd_, chunk, sizeof chunk, 0);
      if (n <= 0) closed = true;
      else buffer_.append(chunk, static_cast<size_t>(n));
    }
  }
  // The next frame for which `wanted` holds, the others skipped (and counted in `skipped`).
  bool next_where(const std::function<bool(const Frame &)> & wanted, Frame & frame, double timeout_s = 10.0)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    for (;;) {
      const double left = std::chrono::duration<double>(end - std::chrono::steady_clock::now()).count();
      if (!next(frame, std::max(left, 0.0))) return false;
      if (wanted(frame)) return true;
      ++skipped;
    }
  }
  bool next_of(site_testbed::FrameType type, Frame & frame, double timeout_s = 10.0)
  {
    return next_where([&](const Frame & f) { return f.type == type; }, frame, timeout_s);
  }
  bool next_event(const std::string & event, Frame & frame, double timeout_s = 10.0)
  {
    return next_where([&](const Frame & f) {
      return f.type == site_testbed::FrameType::Event && f.header.value("event", "") == event;
    }, frame, timeout_s);
  }

  bool connected = false, closed = false;
  long skipped = 0;

private:
  int fd_ = -1;
  std::string buffer_;
};
}  // namespace test_support

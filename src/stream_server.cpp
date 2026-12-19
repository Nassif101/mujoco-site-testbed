#include "stream_server.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "site_testbed/frames.hpp"

namespace site_testbed
{
namespace
{
constexpr std::size_t kMaxControlBytes = 64u << 10;  // a command is a small JSON header
constexpr std::size_t kMaxReadBytes = 1u << 20;      // per poll: a client that never stops sending does not hold it
constexpr std::size_t kKeptBacklogFactor = 16;       // a client this many caps behind on kept frames is disconnected

void set(int fd, int level, int option, int value) { setsockopt(fd, level, option, &value, sizeof value); }

// Not blocking, closed in a child process, and no SIGPIPE from a client that has left (Linux: send's MSG_NOSIGNAL).
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif
void prepare(int fd)
{
  fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
  fcntl(fd, F_SETFD, FD_CLOEXEC);
#ifdef SO_NOSIGPIPE
  set(fd, SOL_SOCKET, SO_NOSIGPIPE, 1);
#endif
}

uint32_t u32_at(std::string_view bytes)
{
  uint32_t v = 0;
  for (int i = 3; i >= 0; --i) v = (v << 8) | static_cast<unsigned char>(bytes[static_cast<std::size_t>(i)]);
  return v;
}

// A client can do without one of a series (the next one replaces it), never without a header, an outcome, a goal or a
// route.
bool droppable(const std::string & frame)
{
  const unsigned type = static_cast<unsigned char>(frame[4]) | (static_cast<unsigned>(static_cast<unsigned char>(frame[5])) << 8);
  switch (static_cast<FrameType>(type)) {
    case FrameType::State:
    case FrameType::Plans:
    case FrameType::Scan:
    case FrameType::Prediction: return true;
    default: return false;
  }
}
}  // namespace

StreamServer::StreamServer(int port, std::size_t backlog_cap, bool any_address) : cap_(backlog_cap)
{
  listen_ = socket(AF_INET, SOCK_STREAM, 0);
  if (listen_ < 0) throw std::runtime_error(std::string("StreamServer: no socket: ") + std::strerror(errno));
  prepare(listen_);
  set(listen_, SOL_SOCKET, SO_REUSEADDR, 1);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(static_cast<uint16_t>(port));
  a.sin_addr.s_addr = htonl(any_address ? INADDR_ANY : INADDR_LOOPBACK);
  if (port < 0 || port > 65535 || bind(listen_, reinterpret_cast<sockaddr *>(&a), sizeof a) < 0 || listen(listen_, 1) < 0) {
    const std::string why = port < 0 || port > 65535 ? "not a port" : std::strerror(errno);
    close(listen_);
    throw std::runtime_error("StreamServer: cannot listen on port " + std::to_string(port) + ": " + why);
  }
  socklen_t length = sizeof a;
  getsockname(listen_, reinterpret_cast<sockaddr *>(&a), &length);
  port_ = ntohs(a.sin_port);
}

StreamServer::~StreamServer()
{
  drop_client();
  close(listen_);
}

bool StreamServer::poll(int timeout_ms)
{
  pollfd fd{};
  if (client_ < 0) fd = {listen_, POLLIN, 0};
  else fd = {client_, static_cast<short>(out_.empty() ? POLLIN : POLLIN | POLLOUT), 0};
  if (::poll(&fd, 1, timeout_ms) <= 0) return false;
  if (client_ < 0) {
    client_ = accept(listen_, nullptr, nullptr);
    if (client_ < 0) return false;
    prepare(client_);
    set(client_, IPPROTO_TCP, TCP_NODELAY, 1);
    // a client whose machine or network is gone makes room within half a minute, whether or not frames wait for it
#ifdef TCP_USER_TIMEOUT
    set(client_, IPPROTO_TCP, TCP_USER_TIMEOUT, 30000);
#endif
    set(client_, SOL_SOCKET, SO_KEEPALIVE, 1);
#ifdef TCP_KEEPIDLE
    set(client_, IPPROTO_TCP, TCP_KEEPIDLE, 5);
#else
    set(client_, IPPROTO_TCP, TCP_KEEPALIVE, 5);
#endif
    set(client_, IPPROTO_TCP, TCP_KEEPINTVL, 5);
    set(client_, IPPROTO_TCP, TCP_KEEPCNT, 3);
    return true;
  }
  if (fd.revents & (POLLIN | POLLHUP | POLLERR)) {
    char chunk[65536];
    std::size_t read = 0;
    while (read < kMaxReadBytes) {
      const ssize_t got = recv(client_, chunk, sizeof chunk, 0);
      if (got < 0 && errno == EINTR) continue;
      if (got < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
      if (got <= 0) {  // it left
        drop_client();
        return false;
      }
      in_.append(chunk, static_cast<std::size_t>(got));
      read += static_cast<std::size_t>(got);
    }
    try {
      FrameType type{};
      nlohmann::json header;
      std::vector<std::vector<float>> blocks;
      std::string_view rest(in_);
      for (;;) {
        if (rest.size() >= 4 && u32_at(rest) > kMaxControlBytes) throw std::runtime_error("a frame over 64 KiB");
        std::size_t consumed = 0;
        if (!decode(rest, type, header, blocks, consumed)) break;
        rest.remove_prefix(consumed);
        if (type == FrameType::Control) controls_.push_back(std::move(header));
      }
      in_.erase(0, in_.size() - rest.size());
    } catch (const std::runtime_error &) {
      drop_client();
      return false;
    }
  }
  flush();
  return false;
}

std::vector<nlohmann::json> StreamServer::take_controls() { return std::exchange(controls_, {}); }

void StreamServer::send(const std::string & frame)
{
  if (client_ < 0 || frame.size() < 6) return;
  if (out_.size() + frame.size() > cap_ && droppable(frame)) {
    ++dropped_;
    return;
  }
  if (out_.size() + frame.size() > kKeptBacklogFactor * cap_) {
    disconnect();
    return;
  }
  out_ += frame;
  flush();
}

void StreamServer::flush()
{
  std::size_t sent = 0;
  while (client_ >= 0 && sent < out_.size()) {
    const ssize_t n = ::send(client_, out_.data() + sent, out_.size() - sent, MSG_NOSIGNAL);
    if (n < 0 && errno == EINTR) continue;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
    if (n <= 0) {
      drop_client();
      return;
    }
    sent += static_cast<std::size_t>(n);
  }
  out_.erase(0, sent);
}

void StreamServer::disconnect()
{
  flush();
  drop_client();
}

void StreamServer::drop_client()
{
  if (client_ >= 0) close(client_);
  client_ = -1;
  in_.clear();
  out_.clear();
  controls_.clear();
}
}  // namespace site_testbed

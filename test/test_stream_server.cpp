// The stream's transport: one client at a time, small commands in, frames out behind a bounded backlog.
#include <gtest/gtest.h>

#include <ifaddrs.h>
#include <net/if.h>

#include <stdexcept>
#include <string>

#include "stream_server.hpp"

#include "stream_client.hpp"

namespace tb = site_testbed;
using nlohmann::json;
using test_support::Frame;
using test_support::StreamClient;

namespace
{
std::string state(int i, size_t floats) { return tb::encode(tb::FrameType::State, {{"i", i}}, {std::vector<float>(floats, 1.0f)}); }

// Polls the server until `done`, at most about 2 s.
template <class Done>
bool poll_until(tb::StreamServer & server, Done done)
{
  for (int k = 0; k < 400 && !done(); ++k) server.poll(5);
  return done();
}

// An address of this machine that is not the loopback's (network byte order); 0: it has none.
in_addr_t other_address()
{
  ifaddrs * all = nullptr;
  in_addr_t out = 0;
  if (getifaddrs(&all) != 0) return 0;
  for (const ifaddrs * i = all; i && !out; i = i->ifa_next)
    if (i->ifa_addr && i->ifa_addr->sa_family == AF_INET && (i->ifa_flags & IFF_UP) && !(i->ifa_flags & IFF_LOOPBACK))
      out = reinterpret_cast<const sockaddr_in *>(i->ifa_addr)->sin_addr.s_addr;
  freeifaddrs(all);
  return out;
}

bool connects(in_addr_t address, int port)
{
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(static_cast<uint16_t>(port));
  a.sin_addr.s_addr = address;
  const bool ok = connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof a) == 0;
  close(fd);
  return ok;
}
}  // namespace

TEST(StreamServer, ListensOnLoopbackOnly)
{
  const in_addr_t other = other_address();
  if (!other) GTEST_SKIP() << "this machine has only the loopback address";
  tb::StreamServer local(0), open(0, 4u << 20, true);
  EXPECT_TRUE(connects(htonl(INADDR_LOOPBACK), local.port()));
  EXPECT_FALSE(connects(other, local.port()));
  EXPECT_TRUE(connects(other, open.port())) << "any_address: every interface";
}

TEST(StreamServer, APortInUseIsNamed)
{
  tb::StreamServer first(0);
  try {
    tb::StreamServer second(first.port());
    FAIL() << "two servers on one port";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find(std::to_string(first.port())), std::string::npos) << e.what();
  }
}

TEST(StreamServer, CarriesCommandsInAndFramesOut)
{
  tb::StreamServer server(0);
  EXPECT_FALSE(server.connected());
  StreamClient client(server.port());
  ASSERT_TRUE(client.connected);
  EXPECT_TRUE(server.poll(1000)) << "a client connected";
  EXPECT_TRUE(server.connected());
  client.control({{"cmd", "a"}});
  client.control({{"cmd", "b"}, {"n", 2}});
  std::vector<json> got;
  ASSERT_TRUE(poll_until(server, [&] {
    for (auto & c : server.take_controls()) got.push_back(c);
    return got.size() >= 2;
  }));
  EXPECT_EQ(got[0], (json{{"cmd", "a"}}));
  EXPECT_EQ(got[1], (json{{"cmd", "b"}, {"n", 2}}));
  EXPECT_TRUE(server.take_controls().empty()) << "taken once";
  server.send(state(7, 3));
  Frame f;
  ASSERT_TRUE(client.next(f));
  EXPECT_EQ(f.header.at("i"), 7);
  EXPECT_EQ(f.blocks.at(0).size(), 3u);
}

TEST(StreamServer, ASecondClientWaitsForTheFirst)
{
  tb::StreamServer server(0);
  auto first = std::make_unique<StreamClient>(server.port());
  ASSERT_TRUE(server.poll(1000));
  StreamClient second(server.port());
  ASSERT_TRUE(second.connected);
  EXPECT_FALSE(server.poll(50));
  server.send(state(1, 1));
  Frame f;
  ASSERT_TRUE(first->next(f));
  EXPECT_FALSE(second.next(f, 0.2)) << "the stream is the first client's";
  EXPECT_FALSE(second.closed);
  first.reset();
  ASSERT_TRUE(poll_until(server, [&] { return !server.connected(); }));
  ASSERT_TRUE(server.poll(1000)) << "now the second";
  server.send(state(2, 1));
  ASSERT_TRUE(second.next(f));
  EXPECT_EQ(f.header.at("i"), 2);
}

TEST(StreamServer, KeepsGoalAndEventFramesWhenTheBacklogIsFull)
{
  tb::StreamServer server(0, 1u << 20);
  StreamClient client(server.port(), 8192);
  ASSERT_TRUE(server.poll(1000));
  for (int i = 0; i < 64; ++i) server.send(state(i, 64 * 1024));  // 16 MiB of states to a client that does not read
  const long dropped = server.dropped();
  EXPECT_GT(dropped, 0);
  EXPECT_LT(dropped, 64);
  for (const auto type : {tb::FrameType::Goal, tb::FrameType::Event, tb::FrameType::Route, tb::FrameType::Hello})
    server.send(tb::encode(type, {{"kept", true}}, {std::vector<float>(64 * 1024, 2.0f)}));  // as large as a state
  for (const auto type : {tb::FrameType::Scan, tb::FrameType::Plans, tb::FrameType::Prediction})
    server.send(tb::encode(type, {{"big", true}}, {std::vector<float>(1 << 18, 0.0f)}));
  EXPECT_EQ(server.dropped(), dropped + 3) << "scans, plans and predictions go over the cap";
  // the client reads at last: every state that was not dropped, then the kept frames
  int states = 0;
  std::vector<tb::FrameType> kept;
  Frame f;
  for (int k = 0; k < 20000 && kept.size() < 4 && !client.closed; ++k) {
    server.poll(0);
    while (client.next(f, 0.0)) {
      if (f.type == tb::FrameType::State) ++states;
      else kept.push_back(f.type);
    }
  }
  EXPECT_EQ(states, 64 - dropped);
  EXPECT_EQ(kept, (std::vector<tb::FrameType>{tb::FrameType::Goal, tb::FrameType::Event, tb::FrameType::Route,
                                              tb::FrameType::Hello}));
}

TEST(StreamServer, AClientThatNeverReadsIsCutOff)
{
  tb::StreamServer server(0, 1u << 16);
  StreamClient client(server.port(), 8192);
  ASSERT_TRUE(server.poll(1000));
  const std::string event = tb::encode(tb::FrameType::Event, {{"text", std::string(60000, 'x')}}, {});
  for (int i = 0; i < 400 && server.connected(); ++i) server.send(event);  // kept frames do not pile up without end
  EXPECT_FALSE(server.connected());
}

TEST(StreamServer, AControlOver64KiBDisconnects)
{
  tb::StreamServer server(0);
  StreamClient client(server.port());
  ASSERT_TRUE(server.poll(1000));
  client.send_bytes(std::string("\x00\x00\x02\x00\x02\x00", 6));  // a frame that announces 128 KiB: never buffered
  EXPECT_TRUE(poll_until(server, [&] { return !server.connected(); }));
  EXPECT_TRUE(server.take_controls().empty());
}

TEST(StreamServer, GarbageDisconnectsAndTheNextClientIsServed)
{
  tb::StreamServer server(0);
  {
    StreamClient client(server.port());
    ASSERT_TRUE(server.poll(1000));
    client.send_bytes(std::string("\x0a\x00\x00\x00", 4) + "not a frame at all");
    ASSERT_TRUE(poll_until(server, [&] { return !server.connected(); }));
    Frame f;
    EXPECT_FALSE(client.next(f, 1.0));
    EXPECT_TRUE(client.closed);
  }
  StreamClient next(server.port());
  ASSERT_TRUE(server.poll(1000));
  next.control({{"cmd", "hello"}});
  std::vector<json> got;
  EXPECT_TRUE(poll_until(server, [&] {
    for (auto & c : server.take_controls()) got.push_back(c);
    return !got.empty();
  }));
}

TEST(StreamServer, FramesThatAreNotCommandsAreIgnored)
{
  tb::StreamServer server(0);
  StreamClient client(server.port());
  ASSERT_TRUE(server.poll(1000));
  client.send_bytes(state(1, 4));
  client.control({{"cmd", "a"}});
  std::vector<json> got;
  ASSERT_TRUE(poll_until(server, [&] {
    for (auto & c : server.take_controls()) got.push_back(c);
    return !got.empty();
  }));
  EXPECT_EQ(got.size(), 1u);
  EXPECT_TRUE(server.connected());
}

TEST(StreamServer, AFrameWithoutAClientGoesNowhere)
{
  tb::StreamServer server(0);
  server.send(state(1, 1));
  EXPECT_EQ(server.dropped(), 0) << "nobody missed it";
  StreamClient client(server.port());
  ASSERT_TRUE(server.poll(1000));
  Frame f;
  EXPECT_FALSE(client.next(f, 0.1));
}

TEST(StreamServer, SendingToAClientThatHasLeftIsHarmless)
{
  tb::StreamServer server(0);
  {
    StreamClient client(server.port());
    ASSERT_TRUE(server.poll(1000));
  }
  for (int i = 0; i < 100; ++i) server.send(state(i, 1000));  // the first send after the reset would raise SIGPIPE
  EXPECT_FALSE(server.connected());
}

TEST(StreamServer, TheNextClientGetsNothingOfTheOneBefore)
{
  tb::StreamServer server(0, 1u << 20);
  {
    StreamClient client(server.port(), 8192);
    ASSERT_TRUE(server.poll(1000));
    for (int i = 0; i < 20; ++i) server.send(state(i, 64 * 1024));  // a backlog that ends inside a frame
    client.control({{"cmd", "old"}});
    server.poll(1000);  // read, and not taken
  }
  ASSERT_TRUE(poll_until(server, [&] { return !server.connected(); }));
  StreamClient next(server.port());
  ASSERT_TRUE(server.poll(1000));
  EXPECT_TRUE(server.take_controls().empty());
  server.send(state(77, 1));
  Frame f;
  ASSERT_TRUE(next.next(f));
  EXPECT_EQ(f.header.at("i"), 77);
}

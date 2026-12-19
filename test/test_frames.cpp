// Frames (one schema for a live stream and the run log) and the run log.
#include <gtest/gtest.h>

#include <cstring>
#include <fstream>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>

#include "site_testbed/frames.hpp"
#include "site_testbed/run_log.hpp"

namespace tb = site_testbed;
using json = nlohmann::json;

namespace
{
std::string temp(const std::string & name) { return (std::filesystem::temp_directory_path() / name).string(); }
std::string bytes_of(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(in), {});
}
}  // namespace

TEST(Frames, TextThatIsNotUtf8IsMended)
{
  tb::FrameType type{};
  json h;
  std::vector<std::vector<float>> b;
  size_t consumed = 0;
  ASSERT_TRUE(tb::decode(tb::encode(tb::FrameType::Event, {{"reason", "bad \xff text"}}, {}), type, h, b, consumed));
  EXPECT_EQ(h.at("reason"), "bad \xEF\xBF\xBD text");
}

TEST(Frames, RoundTrip)
{
  const json header = {{"t", 1.5}, {"name", "door_105"}, {"nested", {{"a", {1, 2}}}}};
  const std::vector<std::vector<float>> blocks{{1.0f, 2.0f, 3.0f}, {}, {4.5f}};
  const std::string frame = tb::encode(tb::FrameType::State, header, blocks);
  tb::FrameType type{};
  json h;
  std::vector<std::vector<float>> b;
  size_t consumed = 0;
  ASSERT_TRUE(tb::decode(frame, type, h, b, consumed));
  EXPECT_EQ(type, tb::FrameType::State);
  EXPECT_EQ(h, header);
  EXPECT_EQ(b, blocks);
  EXPECT_EQ(consumed, frame.size());
}

TEST(Frames, DecodesAStreamFrameByFrame)
{
  const std::string stream = tb::encode(tb::FrameType::Hello, {{"schema", tb::kSchemaVersion}}, {}) +
                             tb::encode(tb::FrameType::Event, {{"event", "goal_reached"}}, {{0.5f}});
  tb::FrameType type{};
  json h;
  std::vector<std::vector<float>> b;
  size_t consumed = 0;
  ASSERT_TRUE(tb::decode(stream, type, h, b, consumed));
  EXPECT_EQ(type, tb::FrameType::Hello);
  EXPECT_EQ(h.at("schema"), tb::kSchemaVersion);
  ASSERT_TRUE(tb::decode(std::string_view(stream).substr(consumed), type, h, b, consumed));
  EXPECT_EQ(type, tb::FrameType::Event);
  EXPECT_EQ(h.at("event"), "goal_reached");
}

TEST(Frames, RejectsTruncated)
{
  const std::string frame = tb::encode(tb::FrameType::Scan, {{"scan", 3}}, {{1.0f, 2.0f}, {3.0f}});
  for (size_t n = 0; n < frame.size(); ++n) {
    tb::FrameType type{};
    json h;
    std::vector<std::vector<float>> b;
    size_t consumed = 7;
    EXPECT_FALSE(tb::decode(std::string_view(frame).substr(0, n), type, h, b, consumed)) << n;
    EXPECT_EQ(consumed, 7u);  // untouched: wait for more bytes
  }
}

TEST(Frames, RejectsMalformed)
{
  std::string frame = tb::encode(tb::FrameType::State, {{"t", 1.0}}, {{1.0f}});
  frame[10] = '}';  // inside the JSON
  tb::FrameType type{};
  json h;
  std::vector<std::vector<float>> b;
  size_t consumed = 0;
  EXPECT_THROW(tb::decode(frame, type, h, b, consumed), std::runtime_error);
}

TEST(RunLog, RoundTripAndHeader)
{
  const std::string path = temp("test_run_log.mmlog");
  const json header = {{"schema", tb::kSchemaVersion}, {"scenario", "v2_door_105_nav"}, {"seed", 7}};
  std::vector<std::string> frames;
  for (int k = 0; k < 3000; ++k)  // more than one 1 MiB chunk
    frames.push_back(tb::encode(tb::FrameType::State, {{"t", 0.02 * k}}, {std::vector<float>(100, static_cast<float>(k))}));
  {
    tb::RunLogWriter w(path, header);
    for (const auto & f : frames) w.write(f);
    w.close();
  }
  tb::RunLogReader r(path);
  EXPECT_EQ(r.header(), header);
  std::string frame;
  size_t n = 0;
  while (r.next(frame)) {
    ASSERT_LT(n, frames.size());
    EXPECT_EQ(frame, frames[n]);
    ++n;
  }
  EXPECT_EQ(n, frames.size());
  std::filesystem::remove(path);
}

TEST(RunLog, SameFramesSameBytes)
{
  // the same run writes the same file
  const std::string a = temp("test_run_log_a.mmlog"), b = temp("test_run_log_b.mmlog");
  for (const std::string & path : {a, b}) {
    tb::RunLogWriter w(path, {{"seed", 1}});
    for (int k = 0; k < 500; ++k) w.write(tb::encode(tb::FrameType::State, {{"t", 0.02 * k}}, {{static_cast<float>(k)}}));
    w.close();
  }
  EXPECT_EQ(bytes_of(a), bytes_of(b));
  std::filesystem::remove(a);
  std::filesystem::remove(b);
}

TEST(RunLog, RejectsAFileThatIsNotALog)
{
  const std::string path = temp("test_not_a_log.mmlog");
  std::ofstream(path) << "hello";
  EXPECT_THROW(tb::RunLogReader{path}, std::runtime_error);
  std::filesystem::remove(path);
}

TEST(Frames, RejectsAnAbsurdLength)
{
  // a peer announcing a 4 GiB frame: an error at once, not a wait for bytes that never come
  std::string bytes(8, '\0');
  const uint32_t length = 0xFFFFFFF0u;
  std::memcpy(bytes.data(), &length, 4);
  tb::FrameType type{};
  json header;
  std::vector<std::vector<float>> blocks;
  size_t used = 0;
  EXPECT_THROW(tb::decode(bytes, type, header, blocks, used), std::runtime_error);
}

TEST(RunLog, ATruncatedLogIsAnError)
{
  const std::string path = temp("test_truncated.mmlog");
  {
    tb::RunLogWriter w(path, {{"schema", tb::kSchemaVersion}});
    for (int k = 0; k < 10; ++k) w.write(tb::encode(tb::FrameType::State, {{"t", 0.02 * k}}, {}));
    w.close();
  }
  std::filesystem::resize_file(path, std::filesystem::file_size(path) - 5);  // the writer died mid-chunk
  EXPECT_THROW(
    {
      tb::RunLogReader r(path);
      std::string frame;
      while (r.next(frame)) {
      }
    },
    std::runtime_error);
  std::filesystem::remove(path);
}

TEST(RunLog, ACorruptChunkLengthIsAnError)
{
  const std::string path = temp("test_corrupt.mmlog");
  {
    tb::RunLogWriter w(path, {{"schema", tb::kSchemaVersion}});
    w.close();
  }
  {  // the first chunk's raw length: 4 GiB (the reader must not allocate it)
    std::fstream f(path, std::ios::in | std::ios::out | std::ios::binary);
    f.seekp(8);
    const uint32_t huge = 0xFFFFFFF0u;
    f.write(reinterpret_cast<const char *>(&huge), 4);
  }
  EXPECT_THROW(tb::RunLogReader r(path), std::runtime_error);
  std::filesystem::remove(path);
}

TEST(RunLog, AnUnwritablePathIsAnError)
{
  EXPECT_THROW(tb::RunLogWriter w("/nonexistent-directory/x.mmlog", {{"schema", tb::kSchemaVersion}}), std::runtime_error);
}

// A write the file system refuses is an error, never a silent
// truncation: a full disk must not leave a short log beside a summary that marks the run done. /dev/full refuses every
// write (Linux). Mutant caught: flush or close not checking the stream.
TEST(RunLog, AWriteTheDiskRefusesIsAnError)
{
  if (!std::filesystem::exists("/dev/full")) GTEST_SKIP() << "no /dev/full on this system";
  site_testbed::RunLogWriter log("/dev/full", nlohmann::json{{"run", "full"}});
  EXPECT_THROW(log.flush(), std::runtime_error);
  site_testbed::RunLogWriter closing("/dev/full", nlohmann::json{{"run", "full"}});
  EXPECT_THROW(closing.close(), std::runtime_error);
  // the destructor of a writer that failed does not throw
  {
    site_testbed::RunLogWriter dropped("/dev/full", nlohmann::json{{"run", "full"}});
  }
  // many frames: the chunk written on the way fails too
  site_testbed::RunLogWriter big("/dev/full", nlohmann::json{{"run", "full"}});
  const std::string frame = site_testbed::encode(site_testbed::FrameType::Event,
                                                             nlohmann::json{{"pad", std::string(4096, 'x')}}, {});
  EXPECT_THROW({ for (int k = 0; k < 2000; ++k) big.write(frame); }, std::runtime_error);
}

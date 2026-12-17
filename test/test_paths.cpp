// Where the test bed finds its data and the scan pattern: $SITE_TESTBED_DATA, an installed share directory beside the
// library, or the source tree.
#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <iterator>
#include <string>

#include <unistd.h>

#include "site_testbed/paths.hpp"
#include "site_testbed/robot_profile.hpp"

namespace fs = std::filesystem;
namespace tb = site_testbed;

namespace
{
// A fresh directory under the system's temp directory (per process: test runs may overlap), removed with the object.
struct TempDir
{
  fs::path path;
  explicit TempDir(const std::string & name)
  : path(fs::temp_directory_path() / ("site_testbed_" + name + "_" + std::to_string(getpid())))
  {
    fs::remove_all(path);
    fs::create_directories(path);
  }
  ~TempDir() { fs::remove_all(path); }
};

// Sets an environment variable for one test and restores it after.
struct ScopedEnv
{
  std::string name;
  bool had = false;
  std::string old;
  ScopedEnv(const std::string & n, const std::string & value) : name(n)
  {
    if (const char * v = std::getenv(name.c_str())) {
      had = true;
      old = v;
    }
    setenv(name.c_str(), value.c_str(), 1);
  }
  ~ScopedEnv()
  {
    if (had) setenv(name.c_str(), old.c_str(), 1);
    else unsetenv(name.c_str());
  }
};
}  // namespace

TEST(Paths, DataDirFromTheEnvironment)
{
  TempDir dir("env");
  ScopedEnv env("SITE_TESTBED_DATA", dir.path.string());
  EXPECT_EQ(fs::path(tb::data_dir()), dir.path);
}

TEST(Paths, DataDirRejectsAMissingEnvironmentPath)
{
  ScopedEnv env("SITE_TESTBED_DATA", "/nonexistent/site_testbed_data");
  try {
    tb::data_dir();
    FAIL() << "no exception";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("/nonexistent/site_testbed_data"), std::string::npos) << e.what();
  }
}

TEST(Paths, PrefersTheInstalledDataOverTheSource)
{
  TempDir installed("installed");
  EXPECT_EQ(tb::detail::resolve_data_dir(nullptr, installed.path.string(), SOURCE_DATA), installed.path.string());
}

TEST(Paths, AnEmptyEnvironmentValueIsUnset)
{
  EXPECT_EQ(tb::detail::resolve_data_dir("", "/nonexistent/share/mujoco_site_testbed", SOURCE_DATA), std::string(SOURCE_DATA));
}

TEST(Paths, InstalledDataIsBesideTheLibrarysPrefix)
{
  // the configure-time relative path from the library directory to the data: a wrong one would find nothing installed
  const std::string library = std::string("/opt/testbed/") + INSTALL_LIBDIR + "/libsite_testbed.so";
  EXPECT_EQ(tb::detail::installed_data_dir(library), std::string("/opt/testbed/") + INSTALL_DATADIR + "/mujoco_site_testbed");
}

TEST(Paths, FallsBackToTheSourceData)
{
  EXPECT_EQ(tb::detail::resolve_data_dir(nullptr, "/nonexistent/share/mujoco_site_testbed", SOURCE_DATA),
            std::string(SOURCE_DATA));
}

// The data directory holds the source tree's data: the source tree itself (a build tree's library) or an installed
// copy (an installed library, e.g. a colcon test environment).
TEST(Paths, TheDataDirectoryHoldsTheSourceData)
{
  if (std::getenv("SITE_TESTBED_DATA")) GTEST_SKIP() << "SITE_TESTBED_DATA is set";
  const fs::path dir = tb::data_dir();
  for (const char * file : {"robot/profile.yaml", "sites/construction_site_v2/site.xml", "scenarios/catalog.yaml"}) {
    std::ifstream a(dir / file), b(fs::path(SOURCE_DATA) / file);
    ASSERT_TRUE(a.good()) << dir / file;
    EXPECT_EQ(std::string(std::istreambuf_iterator<char>(a), {}), std::string(std::istreambuf_iterator<char>(b), {})) << file;
  }
}

TEST(Paths, PatternFromTheDataDirectoryWhenItHasOne)
{
  TempDir dir("pattern");
  fs::create_directories(dir.path / "lidar");
  std::ofstream(dir.path / "lidar" / "mid360.bin") << "x";
  ScopedEnv env("SITE_TESTBED_DATA", dir.path.string());
  EXPECT_EQ(fs::path(tb::pattern_path()), dir.path / "lidar" / "mid360.bin");
}

TEST(Paths, PatternFromTheInstallOrTheBuildOtherwise)
{
  // a data directory without lidar/: the installed pattern beside the library, or the build's (the same bytes)
  TempDir dir("no_pattern");
  ScopedEnv env("SITE_TESTBED_DATA", dir.path.string());
  std::ifstream found(tb::pattern_path(), std::ios::binary), built(BUILD_PATTERN, std::ios::binary);
  ASSERT_TRUE(found.good()) << tb::pattern_path();
  EXPECT_EQ(std::string(std::istreambuf_iterator<char>(found), {}), std::string(std::istreambuf_iterator<char>(built), {}));
}

TEST(Paths, PatternFromTheInstallWhenTheDataDirectoryHasNone)
{
  // SITE_TESTBED_DATA pointing at a copy of the source data (no lidar/) keeps the installed pattern
  TempDir data("data_no_lidar"), installed("installed_lidar");
  fs::create_directories(installed.path / "lidar");
  std::ofstream(installed.path / "lidar" / "mid360.bin") << "x";
  EXPECT_EQ(fs::path(tb::detail::resolve_pattern(data.path.string(), installed.path.string(), "/nonexistent/mid360.bin")),
            installed.path / "lidar" / "mid360.bin");
}

TEST(Paths, AMissingPatternNamesWhereItLooked)
{
  TempDir data("data_none");
  try {
    tb::detail::resolve_pattern(data.path.string(), "/nonexistent/installed", "/nonexistent/build/mid360.bin");
    FAIL() << "no exception";
  } catch (const std::runtime_error & e) {
    const std::string what = e.what();
    EXPECT_NE(what.find(data.path.string()), std::string::npos) << what;
    EXPECT_NE(what.find("/nonexistent/installed"), std::string::npos) << what;
    EXPECT_NE(what.find("/nonexistent/build/mid360.bin"), std::string::npos) << what;
  }
}

TEST(Paths, ProfilePathsAreRelativeToTheProfile)
{
  TempDir dir("profile");
  fs::copy(fs::path(SOURCE_DATA) / "robot", dir.path, fs::copy_options::recursive);
  const tb::RobotProfile p = tb::load_profile((dir.path / "profile.yaml").string());
  EXPECT_EQ(fs::path(p.urdf_path).parent_path(), dir.path);
  EXPECT_EQ(fs::path(p.payload_json_path).parent_path(), dir.path);
  EXPECT_EQ(fs::path(p.model_path), dir.path / "robot.xml");
  EXPECT_EQ(fs::path(p.model_wheels_path), dir.path / "robot_wheels.xml");
}

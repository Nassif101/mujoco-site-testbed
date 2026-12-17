#include "site_testbed/paths.hpp"

#include <dlfcn.h>

#include <cstdlib>
#include <filesystem>
#include <stdexcept>

namespace site_testbed
{
namespace fs = std::filesystem;

namespace detail
{
std::string resolve_data_dir(const char * env, const std::string & installed, const std::string & source)
{
  if (env) {
    if (!fs::is_directory(env)) throw std::runtime_error(std::string("SITE_TESTBED_DATA is not a directory: ") + env);
    return env;
  }
  if (!installed.empty() && fs::is_directory(installed)) return installed;
  return source;
}
}  // namespace detail

namespace
{
// The installed data directory's candidate: SITE_TESTBED_LIB_TO_DATA from the directory holding this library.
std::string installed_candidate()
{
  Dl_info info{};
  if (dladdr(reinterpret_cast<void *>(&installed_candidate), &info) == 0 || !info.dli_fname) return "";
  return (fs::path(info.dli_fname).parent_path() / SITE_TESTBED_LIB_TO_DATA).lexically_normal().string();
}
}  // namespace

std::string data_dir()
{
  return detail::resolve_data_dir(std::getenv("SITE_TESTBED_DATA"), installed_candidate(), SITE_TESTBED_SOURCE_DATA);
}

std::string pattern_path()
{
  const fs::path installed = fs::path(data_dir()) / "lidar" / "mid360.bin";
  return fs::exists(installed) ? installed.string() : std::string(SITE_TESTBED_BUILD_PATTERN);
}
}  // namespace site_testbed

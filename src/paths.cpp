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
  if (env && *env) {
    if (!fs::is_directory(env)) throw std::runtime_error(std::string("SITE_TESTBED_DATA is not a directory: ") + env);
    return env;
  }
  if (!installed.empty() && fs::is_directory(installed)) return installed;
  return source;
}

std::string installed_data_dir(const std::string & library_path)
{
  return (fs::path(library_path).parent_path() / SITE_TESTBED_LIB_TO_DATA).lexically_normal().string();
}

std::string resolve_pattern(const std::string & data, const std::string & installed, const std::string & build)
{
  const fs::path in_data = fs::path(data) / "lidar" / "mid360.bin", in_install = fs::path(installed) / "lidar" / "mid360.bin";
  if (fs::exists(in_data)) return in_data.string();
  if (!installed.empty() && fs::exists(in_install)) return in_install.string();
  if (fs::exists(build)) return build;
  throw std::runtime_error("no Mid-360 scan pattern at " + in_data.string() + ", " + in_install.string() + " or " + build);
}
}  // namespace detail

namespace
{
// The installed data directory's candidate for the library holding this code.
std::string installed_candidate()
{
  Dl_info info{};
  if (dladdr(reinterpret_cast<void *>(&installed_candidate), &info) == 0 || !info.dli_fname) return "";
  return detail::installed_data_dir(info.dli_fname);
}
}  // namespace

std::string data_dir()
{
  return detail::resolve_data_dir(std::getenv("SITE_TESTBED_DATA"), installed_candidate(), SITE_TESTBED_SOURCE_DATA);
}

std::string pattern_path() { return detail::resolve_pattern(data_dir(), installed_candidate(), SITE_TESTBED_BUILD_PATTERN); }
}  // namespace site_testbed

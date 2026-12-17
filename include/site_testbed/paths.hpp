#pragma once
// Where the test bed's data lives: robot/ (profile, URDF, models), sites/, scenarios/ and, in an installed package,
// lidar/ (the scan pattern).
#include <string>

namespace site_testbed
{
// $SITE_TESTBED_DATA when set and not empty (it must be a directory, else std::runtime_error naming it); else the
// installed share
// directory beside this library (share/mujoco_site_testbed, found relative to the library, so a moved install works);
// else the source tree's data/ (a build tree).
std::string data_dir();

// The Livox Mid-360 scan pattern: data_dir()/lidar/mid360.bin, else the installed share directory's lidar/mid360.bin
// (beside this library), else the one built with this library; std::runtime_error naming the three when none exists.
std::string pattern_path();

namespace detail
{
// data_dir()'s rule with its inputs given: `env` the variable's value (nullptr or empty: unset), `installed` the
// installed data directory's candidate, `source` the source tree's data directory.
std::string resolve_data_dir(const char * env, const std::string & installed, const std::string & source);
// The installed data directory's candidate for this library at `library_path`: share/mujoco_site_testbed of its prefix.
std::string installed_data_dir(const std::string & library_path);
// pattern_path()'s rule with its inputs given: the data directory, the installed data directory, the built pattern.
std::string resolve_pattern(const std::string & data, const std::string & installed, const std::string & build);
}  // namespace detail
}  // namespace site_testbed

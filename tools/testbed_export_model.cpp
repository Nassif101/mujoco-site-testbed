// testbed_export_model: a scenario's composed model (the site, the robot as the profile sets it up, the scenario's
// obstacles and movers, a keyframe "start" at the scenario's start) as one MJCF file, to open in MuJoCo's simulate.
//   testbed_export_model SCENARIO OUT.xml [--profile PROFILE.yaml] [--planar]
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "site_testbed/model_builder.hpp"
#include "site_testbed/scenario.hpp"

int main(int argc, char ** argv)
{
  try {
    std::string scenario, output, profile_path = site_testbed::data_dir() + "/robot/profile.yaml";
    bool planar = false;
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--profile") {
        if (i + 1 >= argc) throw std::invalid_argument("--profile needs a value");
        profile_path = argv[++i];
      } else if (a == "--planar") {
        planar = true;
      } else if (!a.empty() && a[0] == '-') {
        throw std::invalid_argument("unknown option " + a);
      } else if (scenario.empty()) {
        scenario = a;
      } else if (output.empty()) {
        output = a;
      } else {
        throw std::invalid_argument("one scenario and one output only, got " + a);
      }
    }
    if (scenario.empty() || output.empty())
      throw std::invalid_argument("usage: testbed_export_model SCENARIO OUT.xml [--profile PROFILE.yaml] [--planar]");
    const auto profile = site_testbed::load_profile(profile_path);
    const site_testbed::Scenario s = site_testbed::ScenarioCatalog().get(scenario);
    // the base on its wheels when the profile runs it so, unless --planar
    const bool wheels = !planar && profile.base_model == site_testbed::BaseModel::Wheels;
    // with a keyframe "start" at the scenario's start (MuJoCo's simulate: Load key)
    const site_testbed::StartState start{s.start, site_testbed::start_joints(s, profile)};
    const std::string xml =
      site_testbed::model_xml(profile, site_testbed::site_model_path(s.site), site_testbed::to_setup(s), wheels, start);
    std::ofstream out(output);
    out << xml;
    out.close();
    if (!out) throw std::runtime_error("cannot write " + output);
    std::cout << scenario << " -> " << output << "\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "testbed_export_model: " << e.what() << "\n";
    return 1;
  }
}

// testbed_replay: recorded or scripted commands replayed open loop through the realistic plant (site_testbed/replay.hpp
// describes the input and output).
//   testbed_replay IN.json OUT.json [--profile PROFILE.yaml] [--param key=value ...]
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "site_testbed/paths.hpp"
#include "site_testbed/replay.hpp"

int main(int argc, char ** argv)
{
  try {
    std::string input, output, profile_path = site_testbed::data_dir() + "/robot/profile.yaml";
    nlohmann::json params = nlohmann::json::object();
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      auto next = [&]() -> std::string {
        if (i + 1 >= argc) throw std::invalid_argument(a + " needs a value");
        return argv[++i];
      };
      if (a == "--profile") profile_path = next();
      else if (a == "--param") {
        const std::string kv = next();
        const auto eq = kv.find('=');
        if (eq == std::string::npos) throw std::invalid_argument("--param needs key=value, got " + kv);
        try {
          params[kv.substr(0, eq)] = nlohmann::json::parse(kv.substr(eq + 1));
        } catch (const nlohmann::json::parse_error &) {
          throw std::invalid_argument("--param " + kv.substr(0, eq) + ": the value is not JSON: " + kv.substr(eq + 1));
        }
      } else if (!a.empty() && a[0] == '-') {
        throw std::invalid_argument("unknown option " + a);
      } else if (input.empty()) {
        input = a;
      } else if (output.empty()) {
        output = a;
      } else {
        throw std::invalid_argument("one input and one output only, got " + a);
      }
    }
    if (input.empty() || output.empty())
      throw std::invalid_argument("usage: testbed_replay IN.json OUT.json [--profile PROFILE.yaml] [--param key=value ...]");
    std::ifstream in_file(input);
    if (!in_file) throw std::runtime_error("cannot read " + input);
    nlohmann::json in;
    try {
      in = nlohmann::json::parse(in_file);
    } catch (const nlohmann::json::exception & e) {  // malformed, or a number out of range
      throw std::runtime_error(input + ": " + e.what());
    }
    for (const auto & [k, v] : params.items()) in["params"][k] = v;  // the command line wins
    const auto profile = site_testbed::load_profile(profile_path);
    const auto out = site_testbed::replay(in, profile, site_testbed::data_dir() + "/sites/construction_site_v2/site.xml");
    std::ofstream out_file(output);
    out_file << out.dump() << "\n";
    out_file.close();
    if (!out_file) throw std::runtime_error("cannot write " + output);
    std::cout << out.at("t").size() << " samples -> " << output << "\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "testbed_replay: " << e.what() << "\n";
    return 1;
  }
}

#include "site_testbed/plant.hpp"
#include "site_testbed/scenario.hpp"

namespace tb = site_testbed;

int main()
{
  const tb::RobotProfile profile = tb::load_profile(tb::data_dir() + "/robot/profile.yaml");
  const tb::Scenario scenario = tb::ScenarioCatalog().get("v2_worker_crossing_nav");
  tb::Plant plant(profile, tb::site_model_path(scenario.site), tb::PlantMode::Realistic);
  plant.reset(tb::to_setup(scenario), scenario.start, tb::start_joints(scenario, profile), /*seed=*/1);
  plant.enable_lidar();
  tb::PlantCommand command;
  command.v = 0.5;  // m/s forward; omega for the yaw rate; command.arm for the arm
  for (int k = 0; k < 300; ++k) {  // 6 s in steps of 20 ms
    command.stamp = plant.state().t;  // when it was sent: the plant applies its command delay
    const tb::PlantState & state = plant.step(command, 0.02);
    while (auto scan = plant.scan()) { /* scan->points, scan->cls: one Mid-360 scan */ }
    (void)state;
  }
  const tb::GroundTruth truth = plant.ground_truth();  // clearance, contacts
  return truth.contacts.empty() ? 0 : 1;
}

// A site generated from a user's own boxes file (test/data/two_boxes.yaml, by tools/generate_site_model.py): the plant
// loads it and the lidar sees its boxes, labelled as the site.
#include <gtest/gtest.h>

#include <set>
#include <string>

#include "site_testbed/paths.hpp"
#include "site_testbed/plant.hpp"

namespace tb = site_testbed;

TEST(Site, GeneratedFromAUserBoxFile)
{
  const auto p = tb::load_profile(PROFILE_YAML);
  tb::Plant plant(p, TWO_BOXES_SITE, tb::PlantMode::Ideal);
  plant.reset({}, {0.0, 0.0, 0.0}, p.poses.at("carry"), 1);
  plant.enable_lidar();
  tb::PlantCommand still;
  still.arm.joint_velocity = tb::Vec6::Zero();  // the ideal mode takes joint velocities
  for (int k = 0; k < 60; ++k) plant.step(still, 0.002);  // past the first scan (10 Hz)
  const auto scan = plant.scan();
  ASSERT_TRUE(scan.has_value());
  std::set<std::string> seen;
  for (size_t i = 0; i < scan->geom.size(); ++i)
    if (scan->cls[i] == tb::HitClass::Site) seen.insert(mj_id2name(plant.model(), mjOBJ_GEOM, scan->geom[i]));
  EXPECT_EQ(seen, (std::set<std::string>{"site/crate", "site/wall"}));
}

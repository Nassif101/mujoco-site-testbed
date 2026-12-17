// The site model, compiled by MuJoCo, has every box of the site's boxes file at its centre, half size and yaw, and
// carries the boxes file's checksum. The site's map holds its boxes at a base's height.
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>

namespace
{
std::string custom_text(const mjModel * m, const std::string & name)
{
  const int id = mj_name2id(m, mjOBJ_TEXT, name.c_str());
  if (id < 0) return "";
  return std::string(m->text_data + m->text_adr[id], m->text_size[id] - 1);
}
}  // namespace

TEST(SiteModel, CompiledGeomsMatchExport)
{
  char error[1000] = "";
  mjModel * m = mj_loadXML(SITE_MODEL, nullptr, error, sizeof(error));
  ASSERT_NE(m, nullptr) << error;
  const YAML::Node boxes = YAML::LoadFile(BOXES_YAML)["boxes"];
  ASSERT_EQ(boxes.size(), 604u);
  int site_geoms = 0;
  for (int g = 0; g < m->ngeom; ++g) {
    const char * name = mj_id2name(m, mjOBJ_GEOM, g);
    if (name && std::string(name).rfind("site/", 0) == 0) ++site_geoms;
  }
  EXPECT_EQ(site_geoms, 604);
  for (const auto & box : boxes) {
    const std::string name = "site/" + box["name"].as<std::string>();
    const int g = mj_name2id(m, mjOBJ_GEOM, name.c_str());
    ASSERT_GE(g, 0) << name;
    EXPECT_EQ(m->geom_type[g], mjGEOM_BOX) << name;
    for (int i = 0; i < 3; ++i) {
      EXPECT_NEAR(m->geom_pos[3 * g + i], box["center"][i].as<double>(), 1e-6) << name;
      EXPECT_NEAR(m->geom_size[3 * g + i], box["size"][i].as<double>() / 2.0, 1e-6) << name;
    }
    const double yaw = box["yaw"].as<double>();
    // q and -q are the same rotation: |q . q_expected| = 1
    const double * q = m->geom_quat + 4 * g;
    const double dot = q[0] * std::cos(yaw / 2.0) + q[3] * std::sin(yaw / 2.0);
    EXPECT_NEAR(std::abs(dot), 1.0, 1e-9) << name;
    EXPECT_NEAR(q[1], 0.0, 1e-9) << name;
    EXPECT_NEAR(q[2], 0.0, 1e-9) << name;
  }
  EXPECT_EQ(custom_text(m, "site_checksum"), std::string("sha256:") + BOXES_SHA256);
  EXPECT_EQ(custom_text(m, "generator"), "generate_site_model 1");
  mj_deleteModel(m);
}

TEST(SiteMap, HoldsTheBoxesAtABasesHeight)
{
  // map.yaml beside site.xml: a trinary PGM at 0.05 m of the boxes between 0.02 and 0.60 m above the floor
  const std::string dir = std::filesystem::path(SITE_MODEL).parent_path().string();
  const YAML::Node map = YAML::LoadFile(dir + "/map.yaml");
  ASSERT_EQ(map["image"].as<std::string>(), "map.pgm");
  const double res = map["resolution"].as<double>(), ox = map["origin"][0].as<double>(), oy = map["origin"][1].as<double>();
  EXPECT_DOUBLE_EQ(res, 0.05);
  std::ifstream in(dir + "/map.pgm", std::ios::binary);
  std::string magic;
  int w = 0, h = 0, max = 0;
  in >> magic >> w >> h >> max;
  in.get();
  ASSERT_EQ(magic, "P5");
  std::vector<unsigned char> pixels(static_cast<std::size_t>(w) * h);
  in.read(reinterpret_cast<char *>(pixels.data()), static_cast<std::streamsize>(pixels.size()));
  ASSERT_TRUE(in);
  const auto value = [&](double x, double y) {  // the PGM's first row is the map's top
    const int i = static_cast<int>(std::floor((x - ox) / res)), j = static_cast<int>(std::floor((y - oy) / res));
    return pixels[static_cast<std::size_t>(h - 1 - j) * w + i];
  };
  int in_band = 0;
  bool header_seen = false;
  for (const auto & b : YAML::LoadFile(BOXES_YAML)["boxes"]) {
    const double x = b["center"][0].as<double>(), y = b["center"][1].as<double>(), z = b["center"][2].as<double>();
    const double height = b["size"][2].as<double>();
    const bool tilted = (b["roll"] && b["roll"].as<double>() != 0.0) || (b["pitch"] && b["pitch"].as<double>() != 0.0);
    if (tilted || x < ox || y < oy || x >= ox + w * res || y >= oy + h * res) continue;
    if (z - height / 2 < 0.60 && z + height / 2 > 0.02) {
      EXPECT_EQ(value(x, y), 0) << b["name"].as<std::string>() << " is not occupied";
      ++in_band;
    }
    if (b["name"].as<std::string>().find("DoorFrame105/proxy_2") != std::string::npos) {
      EXPECT_EQ(value(x, y), 254) << "door B's header leaves the door open";
      header_seen = true;
    }
  }
  EXPECT_GT(in_band, 400);
  EXPECT_TRUE(header_seen);
}

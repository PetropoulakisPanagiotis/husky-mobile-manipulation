#include <memory>
#include <string>

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>
#include <tinyxml2.h>

namespace
{
// Copy contact settings from the real configurations into a minimal model,
// with one floor and one wheel (no meshes, renderer or overlapping floors).
const tinyxml2::XMLElement *find_geom(const tinyxml2::XMLElement *node, const char *name)
{
  if (!node) {
    return nullptr;
  }
  if (std::string(node->Name()) == "geom" && node->Attribute("name", name)) {
    return node;
  }
  for (auto *child = node->FirstChildElement(); child; child = child->NextSiblingElement()) {
    if (const auto *geom = find_geom(child, name)) {
      return geom;
    }
  }
  return nullptr;
}

std::string contact_attributes(const tinyxml2::XMLElement &geom)
{
  std::string attributes;
  for (const char *key : {"priority", "condim", "friction"}) {
    attributes += std::string(" ") + key + "=\"" + geom.Attribute(key) + "\"";
  }
  return attributes;
}

void expect_contact(mjModel *model, mjData *data, int floor, int tire, double friction)
{
  mj_forward(model, data);
  ASSERT_GT(data->ncon, 0);
  for (int i = 0; i < data->ncon; ++i) {
    const auto &contact = data->contact[i];
    EXPECT_TRUE((contact.geom[0] == floor && contact.geom[1] == tire) ||
      (contact.geom[0] == tire && contact.geom[1] == floor));
    EXPECT_EQ(contact.dim, 3);
    EXPECT_NEAR(contact.friction[0], friction, 1e-9);
    EXPECT_NEAR(contact.friction[1], friction, 1e-9);
  }
}

TEST(TerrainFriction, TerrainPriorityControlsSliding)
{
  const std::string root = HSKY_MUJOCO_SOURCE_DIR;
  tinyxml2::XMLDocument tire_xml;
  ASSERT_EQ(tire_xml.LoadFile((root + "/config/tire_contact.xml").c_str()), tinyxml2::XML_SUCCESS);
  const auto *defaults = tire_xml.RootElement()->FirstChildElement("default");
  ASSERT_NE(defaults, nullptr);
  const auto *tire_settings = defaults->FirstChildElement("geom");
  ASSERT_NE(tire_settings, nullptr);
  ASSERT_STREQ(tire_settings->Attribute("priority"), "0");
  ASSERT_STREQ(tire_settings->Attribute("condim"), "3");
  ASSERT_NE(tire_settings->Attribute("friction"), nullptr);

  const struct { const char *file; const char *geom; } surfaces[] = {
    {"ground.xml", "floor"},
    {"cafe.xml", "outdoor_ground"},
    {"cafe_assets/building.xml", "main_floor_collision"},
  };
  for (const auto &surface : surfaces) {
    SCOPED_TRACE(surface.file);
    tinyxml2::XMLDocument terrain_xml;
    ASSERT_EQ(terrain_xml.LoadFile((root + "/worlds/" + surface.file).c_str()), tinyxml2::XML_SUCCESS);
    const auto *terrain = find_geom(terrain_xml.RootElement(), surface.geom);
    ASSERT_NE(terrain, nullptr);
    ASSERT_STREQ(terrain->Attribute("priority"), "1");
    ASSERT_STREQ(terrain->Attribute("condim"), "3");
    ASSERT_NE(terrain->Attribute("friction"), nullptr);

    const std::string xml = std::string("<mujoco><worldbody>") +
      "<geom name=\"floor\" type=\"plane\" size=\"0 0 .1\"" + contact_attributes(*terrain) + "/>" +
      "<body pos=\"0 0 .16\"><freejoint/>" +
      "<geom name=\"tire\" type=\"cylinder\" size=\".1651 .05715\" "
      "quat=\".7071067811865476 .7071067811865476 0 0\"" + contact_attributes(*tire_settings) + "/>" +
      "</body></worldbody></mujoco>";
    char error[1024]{};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(xml.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
    ASSERT_NE(spec, nullptr) << error;
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_compile(spec.get(), nullptr), mj_deleteModel);
    ASSERT_NE(model, nullptr) << mjs_getError(spec.get());
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    ASSERT_NE(data, nullptr);
    const int floor = mj_name2id(model.get(), mjOBJ_GEOM, "floor");
    const int tire = mj_name2id(model.get(), mjOBJ_GEOM, "tire");
    ASSERT_GE(floor, 0);
    ASSERT_GE(tire, 0);
    ASSERT_DOUBLE_EQ(model->geom_friction[3 * tire], 1.0);

    for (double sliding : {0.1, 1.0}) {
      model->geom_friction[3 * floor] = sliding;
      expect_contact(model.get(), data.get(), floor, tire, sliding);
    }
    // Negative control: reproduce the old equal-priority mixing behavior.
    model->geom_priority[floor] = 0;
    model->geom_friction[3 * floor] = 0.1;
    expect_contact(model.get(), data.get(), floor, tire, 1.0);
  }
}
}  // namespace

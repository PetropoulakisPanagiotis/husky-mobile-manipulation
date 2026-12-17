#include <ament_index_cpp/get_package_share_directory.hpp>
#include <assimp/Exporter.hpp>
#include <assimp/Importer.hpp>
#include <assimp/config.h>
#include <assimp/material.h>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <mujoco/mujoco.h>
#include <tinyxml2.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

static_assert(mjVERSION_HEADER / 1000000 == 4, "hsky_mujoco requires MuJoCo 4 headers");

namespace
{
namespace fs = std::filesystem;
using tinyxml2::XMLElement;

struct MeshAsset
{
  fs::path file;
  std::optional<aiColor4D> diffuse_color;
};

fs::path mesh_path(const std::string &filename, const fs::path &directory)
{
  constexpr std::string_view package_uri = "package://";
  constexpr std::string_view file_uri = "file://";
  if (filename.compare(0, package_uri.size(), package_uri) == 0) {
    const auto slash = filename.find('/', package_uri.size());
    if (slash == std::string::npos || slash == package_uri.size()) {
      throw std::runtime_error("Invalid package mesh URI: " + filename);
    }
    const auto package = filename.substr(package_uri.size(), slash - package_uri.size());
    return fs::canonical(
      fs::path(ament_index_cpp::get_package_share_directory(package)) / filename.substr(slash + 1));
  }
  if (filename.compare(0, file_uri.size(), file_uri) == 0) {
    return fs::canonical(filename.substr(file_uri.size()));
  }
  return fs::canonical(directory / filename);
}

std::optional<aiColor4D> convert_collada(const fs::path &source, const fs::path &target)
{
  Assimp::Importer importer;
  // Keep the vertex axes authored for the ROS visual; bake the Collada node transforms.
  importer.SetPropertyBool(AI_CONFIG_IMPORT_COLLADA_IGNORE_UP_DIRECTION, true);
  // STL stores only triangles. A few vendor DAE files also contain line primitives.
  importer.SetPropertyInteger(AI_CONFIG_PP_SBP_REMOVE, aiPrimitiveType_POINT | aiPrimitiveType_LINE);
  const auto *scene = importer.ReadFile(
    source.string(), aiProcess_Triangulate | aiProcess_SortByPType | aiProcess_PreTransformVertices);
  if (scene == nullptr || !scene->HasMeshes()) {
    throw std::runtime_error("Cannot load " + source.string() + ": " + importer.GetErrorString());
  }
  Assimp::Exporter exporter;
  if (exporter.Export(scene, "stlb", target.string()) != AI_SUCCESS) {
    throw std::runtime_error("Cannot export " + target.string() + ": " + exporter.GetErrorString());
  }

  // STL drops materials. Preserve a single untextured diffuse color as a URDF visual material.
  const auto material_index = scene->mMeshes[0]->mMaterialIndex;
  const bool single_material = std::all_of(
    scene->mMeshes, scene->mMeshes + scene->mNumMeshes, [material_index](const aiMesh *mesh) {
      return mesh->mMaterialIndex == material_index;
    });
  if (!single_material || material_index >= scene->mNumMaterials) {
    return std::nullopt;
  }
  const auto &material = *scene->mMaterials[material_index];
  aiColor4D color;
  if (material.GetTextureCount(aiTextureType_DIFFUSE) ||
    material.Get(AI_MATKEY_COLOR_DIFFUSE, color) != AI_SUCCESS)
  {
    return std::nullopt;
  }
  return color;
}

void prepare_meshes(XMLElement &robot, const fs::path &input_dir, const fs::path &output_dir)
{
  std::map<fs::path, MeshAsset> assets;
  for (auto *link = robot.FirstChildElement("link"); link; link = link->NextSiblingElement("link")) {
    for (auto *element = link->FirstChildElement(); element; element = element->NextSiblingElement()) {
      const bool visual = std::string_view(element->Name()) == "visual";
      if (!visual && std::string_view(element->Name()) != "collision") {
        continue;
      }
      auto *geometry = element->FirstChildElement("geometry");
      auto *mesh = geometry ? geometry->FirstChildElement("mesh") : nullptr;
      if (!mesh || !mesh->Attribute("filename")) {
        continue;
      }
      const auto source = mesh_path(mesh->Attribute("filename"), input_dir);
      const auto [entry, inserted] = assets.try_emplace(source);
      auto &asset = entry->second;
      if (inserted) {
        std::string extension = source.extension().string();
        std::transform(extension.begin(), extension.end(), extension.begin(), [](unsigned char ch) {
          return std::tolower(ch);
        });
        const auto filename = std::to_string(assets.size()) + '_' + source.stem().string();
        asset.file = fs::path("assets") / (filename + (extension == ".dae" ? ".stl" : extension));
        const auto target = output_dir / asset.file;
        fs::create_directories(target.parent_path());
        if (extension == ".dae") {
          asset.diffuse_color = convert_collada(source, target);
        } else {
          fs::copy_file(source, target, fs::copy_options::overwrite_existing);
        }
      }
      mesh->SetAttribute("filename", asset.file.generic_string().c_str());
      if (visual && asset.diffuse_color && !element->FirstChildElement("material")) {
        auto *material = element->InsertNewChildElement("material");
        const auto name = "mesh_color_" + asset.file.stem().string();
        material->SetAttribute("name", name.c_str());
        const auto &color = *asset.diffuse_color;
        const auto rgba = std::to_string(color.r) + ' ' + std::to_string(color.g) + ' ' +
          std::to_string(color.b) + ' ' + std::to_string(color.a);
        material->InsertNewChildElement("color")->SetAttribute("rgba", rgba.c_str());
      }
    }
  }
}

void set_name(mjsElement *element, const std::string &name)
{
  if (mjs_setName(element, name.c_str()) != 0) {
    throw std::runtime_error("Cannot name MuJoCo element " + name);
  }
}

std::optional<double> parameter(const XMLElement &element, const char *name)
{
  for (auto *param = element.FirstChildElement("param"); param;
    param = param->NextSiblingElement("param"))
  {
    const auto *key = param->Attribute("name");
    if (key && std::string_view(key) == name) {
      double value;
      if (param->QueryDoubleText(&value) != tinyxml2::XML_SUCCESS) {
        throw std::runtime_error(std::string("Invalid joint parameter: ") + name);
      }
      return value;
    }
  }
  return std::nullopt;
}

void add_actuators(const XMLElement &robot, mjSpec &spec, bool precise_arm)
{
  const auto *control = robot.FirstChildElement("ros2_control");
  const auto *hardware = control ? control->FirstChildElement("hardware") : nullptr;
  const auto *plugin = hardware ? hardware->FirstChildElement("plugin") : nullptr;
  if (!plugin || !plugin->GetText() ||
    std::string_view(plugin->GetText()) != "mujoco_ros2_control/MujocoSystemInterface" ||
    control->NextSiblingElement("ros2_control"))
  {
    throw std::runtime_error("Expected a single MuJoCo ros2_control hardware system in the robot URDF");
  }

  for (auto *element = control->FirstChildElement("joint"); element;
    element = element->NextSiblingElement("joint"))
  {
    const auto *command = element->FirstChildElement("command_interface");
    if (!command) {
      continue;
    }
    const auto *name = element->Attribute("name");
    const auto *interface = command->Attribute("name");
    if (!name || !interface || command->NextSiblingElement("command_interface")) {
      throw std::runtime_error("Each controlled joint must have a name and a single command interface");
    }
    auto *joint_element = mjs_findElement(&spec, mjOBJ_JOINT, name);
    if (!joint_element) {
      throw std::runtime_error(std::string("Controlled joint is missing from the URDF model: ") + name);
    }
    auto *joint = mjs_asJoint(joint_element);
    auto *actuator = mjs_addActuator(&spec, nullptr);
    set_name(actuator->element, name);
    mjs_setString(actuator->target, name);
    actuator->trntype = mjTRN_JOINT;

    const bool gripper = std::string_view(name) == "gripper_finger_joint";
    const char *error;
    if (std::string_view(interface) == "velocity") {
      error = mjs_setToVelocity(actuator, 80.0);
      actuator->ctrlrange[0] = parameter(*command, "min").value_or(-10.0);
      actuator->ctrlrange[1] = parameter(*command, "max").value_or(10.0);
    } else if (std::string_view(interface) == "position") {
      // The arm uses the damping and friction loaded from its URDF dynamics profile.
      if (gripper) {
        joint->damping[0] = 0.1;
        joint->frictionloss = 0.0;
      }
      // The precision arm profile tightens Cartesian tracking against gravity.
      const auto joint_name = std::string_view(name);
      const bool gravity_axis = precise_arm && (joint_name == "arm_joint2" || joint_name == "arm_joint3");
      double kp = gravity_axis ? 10000.0 : 3000.0;
      double kv = gravity_axis ? 100.0 : 60.0;
      if (gripper) {
        kp = 50.0;
        kv = 3.0;
      } else if (joint_name == "arm_joint6") {
        // The low-inertia wrist alternates between its torque limits at 2 ms with the other arm gains.
        kp = 200.0;
        kv = 1.0;
      }
      error = mjs_setToPosition(actuator, kp, &kv, nullptr, nullptr, 0.0);
      actuator->ctrlrange[0] = parameter(*command, "min").value_or(joint->range[0]);
      actuator->ctrlrange[1] = parameter(*command, "max").value_or(joint->range[1]);
    } else {
      throw std::runtime_error(std::string("Unsupported MuJoCo command interface: ") + interface);
    }
    if (error && *error) {
      throw std::runtime_error(std::string("Cannot configure actuator ") + name + ": " + error);
    }
    actuator->ctrllimited = mjLIMITED_TRUE;
    actuator->forcelimited = mjLIMITED_TRUE;
    const double limit = gripper ? 40.0 :
      (joint->actfrclimited == mjLIMITED_TRUE ? joint->actfrcrange[1] : 40.0);
    actuator->forcerange[0] = -limit;
    actuator->forcerange[1] = limit;
  }
}

using SpawnPose = std::array<double, 4>;  // world x, y, z [m], yaw [rad]
constexpr SpawnPose default_spawn{0.0, 0.0, 0.145, 0.0};

void prepare_robot(mjSpec &spec, const SpawnPose &spawn)
{
  auto *base = mjs_findBody(&spec, "base_forward_link");
  if (!base) {
    throw std::runtime_error("Husky base_forward_link is missing from the model");
  }
  // base_forward_link is the root body; these are absolute world coordinates,
  // not a displacement from base_footprint or an additional ground clearance.
  std::copy_n(spawn.begin(), 3, base->pos);
  base->quat[0] = std::cos(spawn[3] / 2.0);
  base->quat[1] = base->quat[2] = 0.0;
  base->quat[3] = std::sin(spawn[3] / 2.0);
  set_name(mjs_addFreeJoint(base)->element, "floating_base_joint");

  if (auto *arm = mjs_findBody(&spec, "arm_link_base")) {
    // Preserve the arm reference frame when MuJoCo fuses fixed links.
    auto *reference = mjs_addSite(arm, nullptr);
    set_name(reference->element, "pick_reference");
    reference->rgba[3] = 0.0F;
  }

  // Preserve the wrist-camera reference frame even when its fixed chain fuses
  // into the root body. This site is geometry-free (not a simulated camera).
  if (auto *camera = mjs_findBody(&spec, "wrist_camera_sensor_link")) {
    auto *site = mjs_addSite(camera, nullptr);
    set_name(site->element, "wrist_camera_sensor_link");
    site->rgba[3] = 0.0F;
  }

  // The lidar extension excludes its own body. Fuse the Hokuyo and its
  // surrounding mount together, leaving the rest of the robot visible to it.
  for (const auto &[frame, housing] : {std::pair{"os_lidar", "ouster_link"},
                                       std::pair{"front_hokuyo_link", "hokuyo_pad_link"}}) {
    auto *mount = mjs_findBody(&spec, frame);
    auto *body = mjs_findBody(&spec, housing);
    if (mount && body) {
      body->fuse = 0;
      auto *site = mjs_addSite(mount, nullptr);
      set_name(site->element, frame);
      site->rgba[3] = 0.0F;
    }
  }

  auto *world = mjs_findBody(&spec, "world");
  for (auto *element = mjs_firstChild(world, mjOBJ_GEOM, 1); element;
    element = mjs_nextChild(world, element, 1))
  {
    // The URDF already specifies link inertials. Geometry is for contact and rendering.
    auto *geom = mjs_asGeom(element);
    geom->mass = 0.0;
    if (geom->contype || geom->conaffinity) {
      geom->group = 3;
      geom->rgba[3] = 0.0F;
      // Neighboring gripper parts overlap through their coupled CAD motion.
      // Gripper geoms still contact the ground, objects and the rest of the robot.
      auto *body = mjs_getParent(element);
      const auto body_name = std::string_view(mjs_getString(mjs_getName(body->element)));
      if (body_name.compare(0, 8, "gripper_") == 0) {
        geom->contype = 2;
      }
      if (body_name == "gripper_left_inner_finger_pad" || body_name == "gripper_right_inner_finger_pad")
      {
        set_name(element, std::string(body_name) + "_collision");
      }
    }
  }

  spec.option.timestep = 0.002;
  // Solve the position servo and finger mimic constraints together to keep the light links stable.
  spec.option.integrator = mjINT_DISCRETE;
}

void apply_tire_contact(mjSpec &spec)
{
  const auto config = fs::path(ament_index_cpp::get_package_share_directory("hsky_mujoco")) /
    "config/tire_contact.xml";
  std::array<char, 2048> error{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> tire(
    mj_parseXML(config.c_str(), nullptr, error.data(), error.size()), mj_deleteSpec);
  if (!tire) {
    throw std::runtime_error("Cannot read tire contact settings from " + config.string() + ": " + error.data());
  }
  const auto *settings = mjs_getSpecDefault(tire.get())->geom;
  for (const char *name : {"front_left_wheel_collision", "front_right_wheel_collision",
                          "rear_left_wheel_collision", "rear_right_wheel_collision"}) {
    if (auto *element = mjs_findElement(&spec, mjOBJ_GEOM, name)) {
      auto *wheel = mjs_asGeom(element);
      std::copy_n(settings->friction, 3, wheel->friction);
      wheel->condim = settings->condim;
      wheel->priority = settings->priority;
    }
  }
}

void generate_robot(const fs::path &input, const fs::path &output, bool precise_arm, const SpawnPose &spawn)
{
  if (mj_version() / 1000000 != 4) {
    throw std::runtime_error("hsky_mujoco requires a MuJoCo 4 runtime library");
  }
  tinyxml2::XMLDocument urdf;
  if (urdf.LoadFile(input.c_str()) != tinyxml2::XML_SUCCESS) {
    throw std::runtime_error("Cannot read robot URDF " + input.string() + ": " + urdf.ErrorStr());
  }
  auto *robot = urdf.RootElement();
  if (!robot || std::string_view(robot->Name()) != "robot") {
    throw std::runtime_error("Expected a URDF robot in " + input.string());
  }
  auto *mujoco = robot->FirstChildElement("mujoco");
  if (!mujoco) {
    mujoco = robot->InsertNewChildElement("mujoco");
  }
  auto *compiler = mujoco->FirstChildElement("compiler");
  if (!compiler) {
    compiler = mujoco->InsertNewChildElement("compiler");
  }
  compiler->SetAttribute("discardvisual", false);
  compiler->SetAttribute("strippath", false);
  compiler->SetAttribute("fusestatic", true);
  compiler->SetAttribute("balanceinertia", true);

  const auto output_dir = output.parent_path();
  fs::create_directories(output_dir);
  prepare_meshes(*robot, input.parent_path(), output_dir);

  tinyxml2::XMLPrinter printer;
  urdf.Print(&printer);
  std::array<char, 2048> error{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
    mj_parseXMLString(printer.CStr(), nullptr, error.data(), error.size()), mj_deleteSpec);
  if (!spec) {
    throw std::runtime_error(std::string("MuJoCo could not parse Husky URDF: ") + error.data());
  }
  mjs_setString(spec->modelfiledir, (output_dir.string() + '/').c_str());
  add_actuators(*robot, *spec, precise_arm);
  prepare_robot(*spec, spawn);
  apply_tire_contact(*spec);

  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_compile(spec.get(), nullptr), mj_deleteModel);
  if (!model) {
    throw std::runtime_error(std::string("MuJoCo could not compile Husky scene: ") + mjs_getError(spec.get()));
  }
  if (mj_saveXML(spec.get(), output.c_str(), error.data(), error.size()) != 0) {
    throw std::runtime_error(std::string("Cannot save MuJoCo scene: ") + error.data());
  }
}
}  // namespace

int main(int argc, char **argv)
{
  if (argc < 3) {
    std::cerr << "Usage: generate_scene input.urdf robot.xml [--spawn x y z yaw] [--precise-arm]\n";
    return 2;
  }
  try {
    bool precise_arm = false;
    bool has_spawn = false;
    SpawnPose spawn = default_spawn;
    for (int i = 3; i < argc; ++i) {
      const std::string_view option(argv[i]);
      if (option == "--precise-arm" && !precise_arm) {
        precise_arm = true;
      } else if (option == "--spawn" && !has_spawn && i + 4 < argc) {
        has_spawn = true;
        for (auto &value : spawn) {
          const std::string arg(argv[++i]);
          std::size_t parsed = 0;
          value = std::stod(arg, &parsed);
          if (parsed != arg.size() || !std::isfinite(value)) {
            throw std::invalid_argument("Spawn x/y/z/yaw must be finite numbers");
          }
        }
      } else {
        throw std::invalid_argument("Expected [--spawn x y z yaw] [--precise-arm]");
      }
    }
    generate_robot(fs::absolute(argv[1]), fs::absolute(argv[2]), precise_arm, spawn);
  } catch (const std::exception &error) {
    std::cerr << "hsky_mujoco: " << error.what() << '\n';
    return 1;
  }
  return 0;
}

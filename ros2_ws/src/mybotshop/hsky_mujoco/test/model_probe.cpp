// Inspect the actual MuJoCo-compiled robot subtree, including fused inertials.
// This executable is test-only; it never changes the production model.
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace
{
using Vec = std::array<double, 3>;
using Mat = std::array<double, 9>;

bool descendant(const mjModel &m, int child, int root)
{
  for (; child > 0; child = m.body_parentid[child]) {
    if (child == root) { return true; }
  }
  return false;
}

Vec relative_position(const mjData &d, int base, const mjtNum *p)
{
  Vec result{};
  const auto *R = d.xmat + 9 * base;
  const auto *origin = d.xpos + 3 * base;
  for (int i = 0; i < 3; ++i) {
    for (int k = 0; k < 3; ++k) { result[i] += R[3*k+i] * (p[k] - origin[k]); }
  }
  return result;
}

Mat relative_rotation(const mjData &d, int base, const mjtNum *R)
{
  Mat result{};
  const auto *B = d.xmat + 9 * base;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      for (int k = 0; k < 3; ++k) { result[3*i+j] += B[3*k+i] * R[3*k+j]; }
    }
  }
  return result;
}

template<typename Values>
void emit(const Values &values)
{
  for (const auto v : values) { std::cout << ' ' << v; }
}

void emit_sites(const mjModel &m, const mjData &d, int base, const char *label)
{
  for (const char *name : {"os_lidar", "front_hokuyo_link", "pick_reference", "wrist_camera_sensor_link"}) {
    const int id = mj_name2id(&m, mjOBJ_SITE, name);
    if (id >= 0) {
      std::cout << label << ' ' << name;
      emit(relative_position(d, base, d.site_xpos + 3*id));
      emit(relative_rotation(d, base, d.site_xmat + 9*id));
      std::cout << '\n';
    }
  }
}

std::string joint_name(const mjModel &m, int id)
{
  const char *name = mj_id2name(&m, mjOBJ_JOINT, id);
  return name ? name : "";
}

bool manipulator(const std::string &name)
{
  return name.rfind("arm_", 0) == 0 || name.rfind("gripper_", 0) == 0;
}

void stability(const mjModel &m, mjData &d, int base, double duration)
{
  // Hold the commanded configuration with the actual generated servo gains.
  // Wheels are velocity controlled; all other controlled joints are position servos.
  for (int a = 0; a < m.nu; ++a) {
    if (m.actuator_trntype[a] != mjTRN_JOINT) {
      throw std::runtime_error("Unexpected non-joint actuator in Husky model");
    }
    const int j = m.actuator_trnid[2*a];
    d.ctrl[a] = manipulator(joint_name(m, j)) ? d.qpos[m.jnt_qposadr[j]] : 0.0;
  }
  std::map<int, double> initial;
  for (int j = 0; j < m.njnt; ++j) {
    if (manipulator(joint_name(m, j))) { initial[j] = d.qpos[m.jnt_qposadr[j]]; }
  }
  const double start_x = d.xpos[3*base], start_y = d.xpos[3*base+1];
  double max_joint_error = 0.0, max_joint_speed = 0.0, max_xy = 0.0;
  bool finite = true;
  const int steps = static_cast<int>(std::ceil(duration / m.opt.timestep));
  for (int i = 0; i < steps; ++i) {
    mj_step(&m, &d);
    finite = std::isfinite(d.time) &&
      std::all_of(d.qpos, d.qpos+m.nq, [](double v){return std::isfinite(v);}) &&
      std::all_of(d.qvel, d.qvel+m.nv, [](double v){return std::isfinite(v);});
    if (!finite) { break; }
    // qpos and qvel are the state after integration; derived poses are evaluated below.
    for (const auto &[j, q] : initial) {
      max_joint_error = std::max(max_joint_error, std::abs(d.qpos[m.jnt_qposadr[j]]-q));
      max_joint_speed = std::max(max_joint_speed, std::abs(d.qvel[m.jnt_dofadr[j]]));
    }
    max_xy = std::max(max_xy, std::hypot(d.xpos[3*base]-start_x, d.xpos[3*base+1]-start_y));
  }
  mj_forward(&m, &d);
  const int bad = d.warning[mjWARN_BADQPOS].number + d.warning[mjWARN_BADQVEL].number +
                  d.warning[mjWARN_BADQACC].number + d.warning[mjWARN_BADCTRL].number;
  std::cout << "stability " << finite << ' ' << d.time << ' ' << bad << ' '
            << max_joint_error << ' ' << max_joint_speed << ' ' << max_xy << '\n';
  emit_sites(m, d, base, "after_site");
}
}  // namespace

int main(int argc, char **argv)
{
  try {
    if (argc < 2) { throw std::runtime_error("Usage: model_probe model.xml [joint=value ...] [--step=2]"); }
    char error[4096]{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
    if (!m) { throw std::runtime_error(error); }
    std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
    if (!d) { throw std::runtime_error("mj_makeData failed"); }
    const int base = mj_name2id(m.get(), mjOBJ_BODY, "base_forward_link");
    if (base < 1) { throw std::runtime_error("Missing robot root body"); }
    double duration = 0.0;
    for (int i = 2; i < argc; ++i) {
      const std::string arg(argv[i]);
      const auto sep = arg.find('=');
      if (sep == std::string::npos) { throw std::runtime_error("Expected name=value"); }
      const auto name = arg.substr(0, sep);
      const double value = std::stod(arg.substr(sep+1));
      if (!std::isfinite(value)) { throw std::runtime_error("Nonfinite joint position"); }
      if (name == "--step") {
        if (value <= 0.0 || value > 10.0) { throw std::runtime_error("Invalid test duration"); }
        duration = value;
        continue;
      }
      const int j = mj_name2id(m.get(), mjOBJ_JOINT, name.c_str());
      if (j < 0 || m->jnt_type[j] != mjJNT_HINGE || !descendant(*m, m->jnt_bodyid[j], base)) {
        throw std::runtime_error("Missing/non-hinge robot joint: " + name);
      }
      d->qpos[m->jnt_qposadr[j]] = value;
    }
    mj_forward(m.get(), d.get());
    std::cout << std::setprecision(17);
    std::cout << "mass " << m->body_subtreemass[base] << ' ' << m->body_subtreemass[0] << '\n';
    std::cout << "com";
    emit(relative_position(*d, base, d->subtree_com + 3*base));
    std::cout << '\n';
    for (int i = 1; i < m->nbody; ++i) {
      if (!descendant(*m, i, base)) { continue; }
      std::cout << "body " << i << ' ' << m->body_mass[i];
      emit(relative_position(*d, base, d->xipos + 3*i));
      emit(relative_rotation(*d, base, d->ximat + 9*i));
      emit(Vec{m->body_inertia[3*i], m->body_inertia[3*i+1], m->body_inertia[3*i+2]});
      std::cout << '\n';
    }
    for (int j = 0; j < m->njnt; ++j) {
      if (descendant(*m, m->jnt_bodyid[j], base)) {
        std::cout << "joint " << joint_name(*m, j) << '\n';
      }
    }
    for (int a = 0; a < m->nu; ++a) {
      const char *name = mj_id2name(m.get(), mjOBJ_ACTUATOR, a);
      std::cout << "actuator " << (name ? name : "unnamed") << '\n';
    }
    emit_sites(*m, *d, base, "site");
    if (duration > 0.0) { stability(*m, *d, base, duration); }
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "model_probe: " << error.what() << '\n';
    return 1;
  }
}

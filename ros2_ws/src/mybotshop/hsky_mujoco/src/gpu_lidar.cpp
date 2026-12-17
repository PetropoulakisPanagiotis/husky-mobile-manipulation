#include "gpu_lidar_config.hpp"

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GL/gl.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdint>
#include <iterator>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace
{
using hsky_mujoco::gpu_lidar::config;

std::array<int, 2> resolution(const mjModel *model, int instance)
{
  auto size = config<int, 2>(model, instance, "resolution");
  if (size[0] < 1 || size[1] < 1 || size[0] > 65536 || size[1] > 65536 ||
    static_cast<int64_t>(size[0]) * size[1] > 4000000)
  {
    throw std::runtime_error("invalid lidar resolution");
  }
  return size;
}

using Vec = std::array<mjtNum, 3>;
struct Face
{
  Vec forward, up;
};
constexpr std::array<Face, 6> faces{{
  {{1, 0, 0}, {0, 0, 1}}, {{-1, 0, 0}, {0, 0, 1}},
  {{0, 1, 0}, {0, 0, 1}}, {{0, -1, 0}, {0, 0, 1}},
  {{0, 0, 1}, {1, 0, 0}}, {{0, 0, -1}, {1, 0, 0}}
}};

struct Pixel
{
  int face, x, y;
  double radial_scale;
};

// Sample only the rows of each cube face covered by the scanner. All horizontal
// Hokuyo beams land on the centre row, so it only renders one row per face.
struct Scan
{
  int sensor, site, width, height{};
  std::array<int, 6> first_row, last_row, atlas_row;
  std::array<mjtByte, mjNGROUP> geom_groups{};
  std::vector<Pixel> pixels;
  double min_range, max_range, rate;

  Scan(const mjModel *model, int instance)
  {
    sensor = -1;
    for (int i = 0; i < model->nsensor; ++i) {
      if (model->sensor_plugin[i] == instance && model->sensor_type[i] == mjSENS_PLUGIN) {
        if (sensor != -1 || model->sensor_objtype[i] != mjOBJ_SITE) {
          throw std::runtime_error("each lidar instance needs exactly one sensor attached to a site");
        }
        sensor = i;
      }
    }
    if (sensor == -1) {
      throw std::runtime_error("lidar instance has no sensor");
    }
    site = model->sensor_objid[sensor];
    const auto size = resolution(model, instance);
    const auto az = config<double, 2>(model, instance, "azimuth_range");
    const auto el = config<double, 2>(model, instance, "elevation_range");
    min_range = config<double, 1>(model, instance, "min_range")[0];
    max_range = config<double, 1>(model, instance, "max_range")[0];
    rate = config<double, 1>(model, instance, "update_rate")[0];
    const char *groups = mj_getPluginConfig(model, instance, "geom_group");
    if (groups && *groups) {
      std::istringstream input(groups);
      int group;
      while (!(input >> std::ws).eof()) {
        if (!(input >> group) || group < 0 || group >= mjNGROUP) {
          throw std::runtime_error("invalid lidar geom_group");
        }
        geom_groups[group] = 1;
      }
    } else {
      geom_groups.fill(1);
    }
    if (rate <= 0 || min_range < 0 || max_range <= min_range ||
      (size[0] > 1 && az[1] <= az[0]) || (size[1] > 1 && el[1] <= el[0]))
    {
      throw std::runtime_error("invalid lidar scan limits or rate");
    }
    const double da = size[0] > 1 ? (az[1] - az[0]) / (size[0] - 1) : 0;
    const double de = size[1] > 1 ? (el[1] - el[0]) / (size[1] - 1) : 0;
    const double step = std::min(da > 0 ? da : 1., de > 0 ? de : 1.);
    // Two pixels per beam interval limit slanted-surface error. An odd face
    // width puts the horizon exactly on a pixel centre.
    if (step < 2. / 4095.) {
      throw std::runtime_error("angular spacing exceeds the GPU lidar framebuffer resolution");
    }
    width = 2 * static_cast<int>(std::ceil(2. / step)) + 1;
    first_row.fill(width);
    last_row.fill(-1);
    pixels.reserve(size[0] * size[1]);
    for (int row = 0; row < size[1]; ++row) {
      const double elevation = el[0] + row * de;
      for (int col = 0; col < size[0]; ++col) {
        const double azimuth = az[0] + col * da;
        const Vec ray{std::cos(elevation) * std::cos(azimuth),
          std::cos(elevation) * std::sin(azimuth), std::sin(elevation)};
        const auto axis = std::max_element(ray.begin(), ray.end(),
          [](double a, double b) {return std::abs(a) < std::abs(b);}) - ray.begin();
        const int face = static_cast<int>(2 * axis + (ray[axis] < 0));
        const double scale = 1. / std::abs(ray[axis]);
        Vec right{};
        mju_cross(right.data(), faces[face].forward.data(), faces[face].up.data());
        const auto pixel = [&](const Vec &basis) {
          const double coordinate = mju_dot3(ray.data(), basis.data()) * scale;
          return std::clamp(static_cast<int>((coordinate + 1) * width / 2.), 0, width - 1);
        };
        const int y = pixel(faces[face].up);
        pixels.push_back({face, pixel(right), y, scale});
        first_row[face] = std::min(first_row[face], y);
        last_row[face] = std::max(last_row[face], y);
      }
    }
    for (size_t face = 0; face < faces.size(); ++face) {
      atlas_row[face] = height;
      height += std::max(0, last_row[face] - first_row[face] + 1);
    }
  }
};

EGLDisplay lidar_display()
{
  auto query = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(eglGetProcAddress("eglQueryDevicesEXT"));
  auto platform = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
    eglGetProcAddress("eglGetPlatformDisplayEXT"));
  auto info = reinterpret_cast<PFNEGLQUERYDEVICESTRINGEXTPROC>(eglGetProcAddress("eglQueryDeviceStringEXT"));
  EGLDeviceEXT devices[32];
  EGLint count = 0;
  if (!query || !platform || !info || !query(std::size(devices), devices, &count)) {
    throw std::runtime_error("cannot enumerate EGL devices");
  }
  // WSL exposes GPU-backed D3D12 through Mesa's software device. Try native
  // devices first and check the actual GL renderer after binding the context.
  std::stable_partition(devices, devices + count, [info](EGLDeviceEXT device) {
    const char *extensions = info(device, EGL_EXTENSIONS);
    return extensions && std::string_view(extensions).find("EGL_MESA_device_software") == std::string_view::npos;
  });
  for (int i = 0; i < count; ++i) {
    auto display = platform(EGL_PLATFORM_DEVICE_EXT, devices[i], nullptr);
    if (display != EGL_NO_DISPLAY && eglInitialize(display, nullptr, nullptr)) {
      return display;
    }
  }
  throw std::runtime_error("no hardware EGL device available");
}

class RenderContext
{
public:
  ~RenderContext()
  {
    if (context_ != EGL_NO_CONTEXT) {
      if (eglGetCurrentContext() == context_) {
        mjr_freeContext(&context);
        eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
      }
      eglDestroyContext(display_, context_);
    }
    eglReleaseThread();
    mjv_freeScene(&scene);
  }

  void open(const mjModel *model, const Scan &scan)
  {
    // EGL displays can also be held by the viewer and other sensors. Each
    // worker owns its surfaceless context, the display is process-wide.
    static const EGLDisplay display = lidar_display();
    display_ = display;
    const EGLint attr[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT,
      EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_NONE};
    EGLConfig cfg;
    EGLint count = 0;
    if (!eglBindAPI(EGL_OPENGL_API)) {
      throw egl_error("eglBindAPI");
    }
    if (!eglChooseConfig(display_, attr, &cfg, 1, &count) || !count) {
      throw egl_error("eglChooseConfig");
    }
    context_ = eglCreateContext(display_, cfg, EGL_NO_CONTEXT, nullptr);
    if (context_ == EGL_NO_CONTEXT) {
      throw egl_error("eglCreateContext");
    }
    if (!eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, context_)) {
      throw egl_error("eglMakeCurrent");
    }
    const auto *renderer = reinterpret_cast<const char *>(glGetString(GL_RENDERER));
    const std::string_view name = renderer ? renderer : "";
    if (name.empty() || name.find("llvmpipe") != std::string_view::npos ||
      name.find("softpipe") != std::string_view::npos ||
      name.find("Microsoft Basic Render Driver") != std::string_view::npos)
    {
      throw std::runtime_error("EGL supplied a software renderer");
    }
    GLint limit = 0;
    glGetIntegerv(GL_MAX_RENDERBUFFER_SIZE, &limit);
    if (scan.width > limit || scan.height > limit) {
      throw std::runtime_error("lidar scan exceeds this GPU's maximum framebuffer dimensions");
    }
    // mjr_makeContext only reads these values; keep the physics/viewer model intact.
    mjModel depth_model = *model;
    depth_model.ntex = 0;
    depth_model.vis.quality.offsamples = 0;
    depth_model.vis.quality.shadowsize = 0;
    depth_model.vis.global.offwidth = scan.width;
    depth_model.vis.global.offheight = scan.height;
    mjr_defaultContext(&context);
    mjr_makeContext(&depth_model, &context, mjFONTSCALE_100);
    mjr_setBuffer(mjFB_OFFSCREEN, &context);
    context.readDepthMap = mjDEPTH_ZEROFAR;
    mjv_makeScene(model, &scene, static_cast<int>(model->ngeom) + 32);
    std::fill(std::begin(scene.flags), std::end(scene.flags), 0);
    scene.flags[mjRND_SEGMENT] = scene.flags[mjRND_IDCOLOR] = 1;
    mjv_defaultOption(&options);
    std::fill(std::begin(options.sitegroup), std::end(options.sitegroup), 0);
    std::copy(scan.geom_groups.begin(), scan.geom_groups.end(), options.geomgroup);
    std::fill(std::begin(options.flags), std::end(options.flags), 0);
    options.flags[mjVIS_STATIC] = 1;
    depth.resize(static_cast<size_t>(scan.width) * scan.height);
    std::fprintf(stderr, "[hsky_gpu_lidar] %s: %s (%d x %d depth atlas)\n",
      mj_id2name(model, mjOBJ_SENSOR, scan.sensor), renderer, scan.width, scan.height);
  }

  void measure(const mjModel *model, mjData *data, const Scan &scan)
  {
    scene.ngeom = 0;
    mjv_addGeoms(model, data, &options, nullptr, mjCAT_STATIC | mjCAT_DYNAMIC, &scene);
    auto end = std::remove_if(scene.geoms, scene.geoms + scene.ngeom, [&](const mjvGeom &geom) {
      return geom.objtype != mjOBJ_GEOM || model->geom_bodyid[geom.objid] == model->site_bodyid[scan.site];
    });
    scene.ngeom = static_cast<int>(end - scene.geoms);
    for (int i = 0; i < scene.ngeom; ++i) {
      scene.geoms[i].rgba[3] = 1;
      scene.geoms[i].texid = scene.geoms[i].matid = -1;
    }
    // Keep near-field obstacles in the depth buffer: a hit below min_range
    // must mark a beam invalid instead of exposing an object behind it.
    const double near = std::min(0.005, scan.max_range * 0.001), far = scan.max_range;
    for (size_t face = 0; face < faces.size(); ++face) {
      const int rows = scan.last_row[face] - scan.first_row[face] + 1;
      if (rows <= 0) {
        continue;
      }
      auto &camera = scene.camera[0];
      const auto *rotation = data->site_xmat + 9 * scan.site;
      Vec forward{}, up{};
      mju_mulMatVec3(forward.data(), rotation, faces[face].forward.data());
      mju_mulMatVec3(up.data(), rotation, faces[face].up.data());
      for (int axis = 0; axis < 3; ++axis) {
        camera.pos[axis] = data->site_xpos[3 * scan.site + axis];
        camera.forward[axis] = forward[axis];
        camera.up[axis] = up[axis];
      }
      camera.frustum_near = near;
      camera.frustum_far = far;
      camera.frustum_bottom = near * (2. * scan.first_row[face] / scan.width - 1.);
      camera.frustum_top = near * (2. * (scan.last_row[face] + 1) / scan.width - 1.);
      scene.camera[1] = camera;
      mjr_render({0, scan.atlas_row[face], scan.width, rows}, &scene, &context);
    }
    mjr_readPixels(nullptr, depth.data(), {0, 0, scan.width, scan.height}, &context);
    auto *distances = data->sensordata + model->sensor_adr[scan.sensor];
    for (const auto &pixel : scan.pixels) {
      const int y = scan.atlas_row[pixel.face] + pixel.y - scan.first_row[pixel.face];
      const float z = depth[static_cast<size_t>(y) * scan.width + pixel.x];
      // Invert the reversed-Z projection and convert axial depth to beam range.
      const double range = near * far * pixel.radial_scale / (near + z * (far - near));
      *distances++ = z > 0 && range >= scan.min_range && range < scan.max_range ? range : -1.;
    }
  }

private:
  static std::runtime_error egl_error(const char *operation)
  {
    const auto code = eglGetError();
    std::ostringstream error;
    error << operation << " failed (EGL 0x" << std::hex << code << ")";
    return std::runtime_error(error.str());
  }

  EGLDisplay display_ = EGL_NO_DISPLAY;
  EGLContext context_ = EGL_NO_CONTEXT;
  mjrContext context{};
  mjvScene scene{};
  mjvOption options{};
  std::vector<float> depth;
};

// Physics waits for the current scan. A dedicated thread owns EGL throughout
// its lifetime, so GUI single-stepping or changing the physics thread never
// replaces a caller's OpenGL context. Snapshot-only mjData never starts a worker.
class Lidar
{
public:
  Lidar(const mjModel *model, int instance) : model_(model), scan_(model, instance) {}

  ~Lidar()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    ready_.notify_one();
    if (worker_.joinable()) {
      worker_.join();
    }
  }

  void compute(mjData *data, mjtNum &stamp)
  {
    const auto tick = [&](double time) {return std::floor(time * scan_.rate + 1.e-9);};
    if (stamp >= 0 && data->time >= stamp && tick(data->time) == tick(stamp)) {
      return;
    }
    std::unique_lock<std::mutex> lock(mutex_);
    if (!worker_.joinable()) {
      worker_ = std::thread([this] {run();});
    }
    pending_ = data;
    ready_.notify_one();
    done_.wait(lock, [&] {return !pending_ || !error_.empty();});
    if (!error_.empty()) {
      throw std::runtime_error(error_);
    }
    stamp = data->time;
  }

private:
  void run()
  {
    try {
      RenderContext renderer;
      renderer.open(model_, scan_);
      std::unique_lock<std::mutex> lock(mutex_);
      while (true) {
        ready_.wait(lock, [&] {return pending_ || stop_;});
        if (stop_) {
          return;
        }
        renderer.measure(model_, pending_, scan_);
        pending_ = nullptr;
        done_.notify_one();
      }
    } catch (const std::exception &error) {
      std::lock_guard<std::mutex> lock(mutex_);
      error_ = error.what();
      done_.notify_one();
    }
  }

  const mjModel *model_;
  Scan scan_;
  std::mutex mutex_;
  std::condition_variable ready_, done_;
  mjData *pending_ = nullptr;
  bool stop_ = false;
  std::string error_;
  std::thread worker_;
};

mjPLUGIN_LIB_INIT(hsky_gpu_lidar)
{
  mjpPlugin plugin;
  mjp_defaultPlugin(&plugin);
  plugin.name = hsky_mujoco::gpu_lidar::plugin_name;
  plugin.capabilityflags = mjPLUGIN_SENSOR;
  plugin.needstage = mjSTAGE_POS;
  static const char *attributes[] = {"resolution", "azimuth_range", "elevation_range",
    "min_range", "max_range", "update_rate", "geom_group"};
  plugin.nattribute = std::size(attributes);
  plugin.attributes = attributes;
  plugin.nstate = [](const mjModel *, int) {return 1;};
  plugin.nsensordata = [](const mjModel *model, int instance, int) {
    try {
      auto size = resolution(model, instance);
      return size[0] * size[1];
    } catch (const std::exception &error) {
      mju_warning("GPU lidar: %s", error.what());
      return 0;
    }
  };
  plugin.init = [](const mjModel *model, mjData *data, int instance) {
    try {
      data->plugin_data[instance] = reinterpret_cast<uintptr_t>(new Lidar(model, instance));
      return 0;
    } catch (const std::exception &error) {
      mju_warning("GPU lidar: %s", error.what());
      return -1;
    }
  };
  plugin.destroy = [](mjData *data, int instance) {
    delete reinterpret_cast<Lidar *>(data->plugin_data[instance]);
    data->plugin_data[instance] = 0;
  };
  plugin.reset = [](const mjModel *, mjtNum *state, void *, int) {state[0] = -1.;};
  plugin.compute = [](const mjModel *model, mjData *data, int instance, int) {
    try {
      auto *lidar = reinterpret_cast<Lidar *>(data->plugin_data[instance]);
      lidar->compute(data, data->plugin_state[model->plugin_stateadr[instance]]);
    } catch (const std::exception &error) {
      mju_error("GPU lidar: %s. Use lidar_backend:=cpu to run without GPU scanning.", error.what());
    }
  };
  mjp_registerPlugin(&plugin);
}
}  // namespace

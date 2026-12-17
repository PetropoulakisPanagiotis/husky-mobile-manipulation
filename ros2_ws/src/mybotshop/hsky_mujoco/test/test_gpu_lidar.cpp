#include <cmath>
#include <memory>

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

namespace
{
constexpr char kScene[] = R"(
<mujoco>
  <extension><plugin plugin="hsky.sensor.gpu_lidar"/></extension>
  <worldbody>
    <body name="scanner" mocap="true" pos="0 0 1">
      <geom name="housing" type="sphere" size=".25"/>
      <site name="optical_center" pos=".1 0 0"/>
    </body>
    <geom name="ground" type="plane" size="0 0 .1"/>
    <geom name="east" type="box" pos="4.1 0 3" size=".1 10 3"/>
    <geom name="north" type="box" pos="0 3.1 3" size="10 .1 3"/>
    <geom name="south" type="box" pos="0 -5.1 3" size="10 .1 3"/>
    <geom name="beyond_max_range" type="box" pos="-10.1 0 3" size=".1 10 3"/>
    <geom name="near_occluder" type="box" pos=".1 -.04 1" size=".015 .005 .015"/>
  </worldbody>
  <sensor>
    <plugin name="lidar" plugin="hsky.sensor.gpu_lidar" objtype="site" objname="optical_center">
      <config key="resolution" value="360 91"/>
      <config key="azimuth_range" value="-3.141592653589793 3.12413936106985"/>
      <config key="elevation_range" value="-.7853981633974483 .7853981633974483"/>
      <config key="min_range" value=".06"/>
      <config key="max_range" value="8"/>
      <config key="update_rate" value="20"/>
    </plugin>
  </sensor>
</mujoco>)";

class GpuLidarTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    mj_loadPluginLibrary(HSKY_GPU_LIDAR_LIBRARY);
    ASSERT_NE(mjp_getPlugin("hsky.sensor.gpu_lidar", nullptr), nullptr);
  }

  void SetUp() override
  {
    char error[1024]{};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(kScene, nullptr, error, sizeof(error)), mj_deleteSpec);
    ASSERT_NE(spec, nullptr) << error;
    model.reset(mj_compile(spec.get(), nullptr));
    ASSERT_NE(model, nullptr) << mjs_getError(spec.get());
    data.reset(mj_makeData(model.get()));
    ASSERT_NE(data, nullptr);
    ASSERT_EQ(model->nsensor, 1);
    ASSERT_EQ(model->sensor_dim[0], 360 * 91);
  }

  void sample(double time)
  {
    data->time = time;
    mj_forward(model.get(), data.get());
  }

  double range(int azimuth_deg, int elevation_deg = 0) const
  {
    // Full circle uses unique columns at one degree per beam; elevation is inclusive.
    const int column = (azimuth_deg + 180) % 360;
    const int row = elevation_deg + 45;
    return data->sensordata[model->sensor_adr[0] + row * 360 + column];
  }

  double scan_stamp() const
  {
    return data->plugin_state[model->plugin_stateadr[model->sensor_plugin[0]]];
  }

  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData};
};

TEST_F(GpuLidarTest, MeasuresRadialDistanceFromTheSite)
{
  sample(.10);
  // The housing encloses the origin. A scan that sees its own body misses these walls.
  EXPECT_NEAR(range(0), 3.9, .02);
  EXPECT_NEAR(range(90), 3., .02);
  EXPECT_NEAR(range(45), 3. * std::sqrt(2.), .06);
  EXPECT_NEAR(range(0, 30), 3.9 / std::cos(mjPI / 6.), .04);
  EXPECT_NEAR(range(180, -45), std::sqrt(2.), .03);

  EXPECT_EQ(range(180), -1.);  // West wall lies outside max_range.
  EXPECT_EQ(range(179), -1.);  // Last unique column also sees the distant west wall.
  EXPECT_NEAR(range(179, -45), std::sqrt(2.), .03);
  EXPECT_EQ(range(-90), -1.);  // Below-min return blocks the valid south wall.
  EXPECT_NEAR(range(-60), 5. / std::sin(60 * mjPI / 180.), .04);
}

TEST_F(GpuLidarTest, AppliesSitePoseAndPublishesOnlyNewScans)
{
  sample(.10);
  ASSERT_NEAR(range(0), 3.9, .02);
  EXPECT_DOUBLE_EQ(scan_stamp(), .10);

  // Translate the scanner and rotate by +90 degrees about world Z. Its
  // offset optical centre is now at (.7, .35, 1), pointing towards +Y.
  data->mocap_pos[0] = .7;
  data->mocap_pos[1] = .25;
  const mjtNum z_axis[3] = {0, 0, 1};
  mju_axisAngle2Quat(data->mocap_quat, z_axis, mjPI / 2.);
  sample(.12);
  EXPECT_DOUBLE_EQ(scan_stamp(), .10);
  EXPECT_NEAR(range(0), 3.9, .02);

  sample(.15);
  EXPECT_DOUBLE_EQ(scan_stamp(), .15);
  EXPECT_NEAR(range(0), 2.65, .02);
  EXPECT_NEAR(range(-90), 3.3, .02);
  EXPECT_NEAR(range(180), 5.35, .02);
  EXPECT_EQ(range(90), -1.);

  mj_resetData(model.get(), data.get());
  sample(.01);
  EXPECT_DOUBLE_EQ(scan_stamp(), .01);
  EXPECT_NEAR(range(0), 3.9, .02);
}
}  // namespace

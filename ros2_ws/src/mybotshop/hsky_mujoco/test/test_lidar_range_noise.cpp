#include "../src/lidar_range_noise.hpp"

#include <cmath>
#include <iostream>
#include <limits>

#include <gtest/gtest.h>

using hsky_mujoco::lidar::RangeNoise;

TEST(LidarRangeNoise, GaussianStatisticsAwayFromLimits)
{
  RangeNoise noise(.01, 42, 0);
  noise.begin_scan(1000000000);
  constexpr int n = 100000;
  double sum = 0., sum_squared = 0.;
  for (int i = 0; i < n; ++i) {
    const double r = noise.apply(5., .3, 50.);
    ASSERT_GE(r, .3);
    ASSERT_LT(r, 50.);
    const double error = r - 5.;
    sum += error;
    sum_squared += error * error;
  }
  const double mean = sum / n;
  const double stddev = std::sqrt(sum_squared / n - mean * mean);
  std::cout << "Gaussian error: n=" << n << ", mean=" << mean
            << " m, stddev=" << stddev << " m\n";
  EXPECT_NEAR(mean, 0., .0002);
  EXPECT_NEAR(stddev, .01, .0002);
}

TEST(LidarRangeNoise, RepeatablePerSensorAndAcquisition)
{
  RangeNoise a(.01, 42, 0), b(.01, 42, 0), other_sensor(.01, 42, 1), other_seed(.01, 43, 0);
  a.begin_scan(100);
  b.begin_scan(100);
  other_sensor.begin_scan(100);
  other_seed.begin_scan(100);
  const double first = a.apply(5., .3, 50.);
  EXPECT_DOUBLE_EQ(first, b.apply(5., .3, 50.));
  EXPECT_NE(first, other_sensor.apply(5., .3, 50.));
  EXPECT_NE(first, other_seed.apply(5., .3, 50.));
  for (int i = 0; i < 100; ++i) {
    EXPECT_DOUBLE_EQ(a.apply(5., .3, 50.), b.apply(5., .3, 50.));
  }
  a.begin_scan(101);
  EXPECT_NE(first, a.apply(5., .3, 50.));
  a.begin_scan(100);
  EXPECT_DOUBLE_EQ(first, a.apply(5., .3, 50.));
  // Missed returns must not shift subsequent beams' random draws.
  a.begin_scan(200);
  b.begin_scan(200);
  EXPECT_EQ(a.apply(-1., .3, 50.), -1.);
  b.apply(5., .3, 50.);
  EXPECT_DOUBLE_EQ(a.apply(5., .3, 50.), b.apply(5., .3, 50.));
}

TEST(LidarRangeNoise, ZeroAndInvalidReturns)
{
  RangeNoise exact(0., 0, 0), noise(.01, 0, 0);
  exact.begin_scan(100);
  noise.begin_scan(100);
  EXPECT_DOUBLE_EQ(exact.apply(5., .3, 50.), 5.);
  EXPECT_DOUBLE_EQ(exact.apply(.3, .3, 50.), .3);
  for (double invalid : {-1., .29, 50., 51., std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()}) {
    EXPECT_EQ(exact.apply(invalid, .3, 50.), -1.);
    EXPECT_EQ(noise.apply(invalid, .3, 50.), -1.);
  }
  int rejected = 0;
  for (int i = 0; i < 1000; ++i) {
    for (double input : {.3, 49.9999}) {
      const double r = noise.apply(input, .3, 50.);
      if (r == -1.) {
        ++rejected;
      } else {
        EXPECT_GE(r, .3);
        EXPECT_LT(r, 50.);
      }
    }
  }
  EXPECT_GT(rejected, 700);
  EXPECT_LT(rejected, 1300);
  EXPECT_THROW(RangeNoise(-.01, 0, 0), std::invalid_argument);
  EXPECT_THROW(RangeNoise(std::numeric_limits<double>::infinity(), 0, 0), std::invalid_argument);
  EXPECT_THROW(RangeNoise(std::numeric_limits<double>::quiet_NaN(), 0, 0), std::invalid_argument);
}

// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, JunChen

#ifndef HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_FRAME_INFO_H_
#define HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_FRAME_INFO_H_

#include <cstdint>
#include <string>

namespace robot_self_filter_pipeline
{

struct TimeStamp
{
  int64_t sec = 0;
  uint32_t nanosec = 0;
};

struct FrameHeader
{
  std::string frame_id;
  TimeStamp time_stamp;
};

inline TimeStamp timeFromNanoseconds(uint64_t nanosec)
{
  TimeStamp time_stamp;
  time_stamp.sec = static_cast<int64_t>(nanosec / 1000000000ULL);
  time_stamp.nanosec = static_cast<uint32_t>(nanosec % 1000000000ULL);
  return time_stamp;
}

}  // namespace robot_self_filter_pipeline

#endif  // HSKY_LIDAR_FILTERING_CORE_ALGORITHMS_ROBOT_SELF_FILTER_FRAME_INFO_H_

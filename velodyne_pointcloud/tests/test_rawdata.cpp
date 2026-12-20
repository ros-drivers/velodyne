// Copyright 2026 czself
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <angles/angles.h>
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "velodyne_pointcloud/pointcloudXYZIRT.hpp"
#include "velodyne_pointcloud/rawdata.hpp"

namespace velodyne_rawdata
{

TEST(RawData, vls128_single_return_azimuth)
{
  const auto path = ament_index_cpp::get_package_share_directory("velodyne_pointcloud");
  RawData decoder(path + "/params/VLS128.yaml", "VLS128");
  decoder.setParameters(0.1, 10.0, 0.0, 2.0 * M_PI);

  // Three firing sequences, with a change in angular speed and a wrap at 360 degrees.
  const uint16_t rotations[] = {35880, 35940, 20};
  const uint16_t banks[] = {VLS128_BANK_1, VLS128_BANK_2, VLS128_BANK_3, VLS128_BANK_4};
  auto scan = std::make_shared<velodyne_msgs::msg::VelodyneScan>();
  scan->packets.resize(1);
  auto & packet = scan->packets.front();
  for (int i = 0; i < BLOCKS_PER_PACKET; ++i) {
    raw_block block{};
    block.header = banks[i % 4];
    block.rotation = rotations[i / 4];
    block.data[0] = 250;  // One valid return per block at 1 m.
    std::memcpy(&packet.data[i * SIZE_BLOCK], &block, sizeof(block));
  }
  packet.data[1204] = 0x37;  // Strongest return.
  packet.data[1205] = VLS128_MODEL_ID;

  velodyne_pointcloud::PointcloudXYZIRT points(
    0.1, 10.0, "", "", decoder.scansPerPacket(), std::make_shared<rclcpp::Clock>());
  points.setup(scan);
  decoder.unpack(packet, points, rclcpp::Time(packet.stamp));
  const auto & cloud = points.finishCloud();
  ASSERT_EQ(cloud.width, BLOCKS_PER_PACKET);

  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
  std::array<double, BLOCKS_PER_PACKET> azimuth;
  for (auto & angle : azimuth) {
    angle = std::atan2(-*y, *x);
    ++x;
    ++y;
  }

  // Compare the same laser across sequences to cancel its calibration offset.
  const double first_step = angles::shortest_angular_distance(azimuth[0], azimuth[4]);
  EXPECT_NEAR(angles::to_degrees(first_step), 0.6, 1e-4);
  for (int i = 4; i < 8; ++i) {
    const double step = angles::shortest_angular_distance(azimuth[i], azimuth[i + 4]);
    EXPECT_NEAR(angles::to_degrees(step), 0.8, 1e-4);
  }
}

}  // namespace velodyne_rawdata

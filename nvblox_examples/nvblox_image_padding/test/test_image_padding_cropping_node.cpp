// SPDX-FileCopyrightText: NVIDIA CORPORATION & AFFILIATES
// Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "nvblox_image_padding/image_padding_cropping_node.hpp"

namespace nvblox
{

class RclcppFixture : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  static void TearDownTestSuite() {rclcpp::shutdown();}
};

rclcpp::NodeOptions optionsWithPadding(int width, int height)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("desired_width", width);
  options.append_parameter_override("desired_height", height);
  return options;
}

TEST_F(RclcppFixture, ConstructsAndDeclaresParameters)
{
  ImagePaddingCroppingNode node(optionsWithPadding(64, 48));

  int width = 0;
  int height = 0;
  EXPECT_TRUE(node.get_parameter("desired_width", width));
  EXPECT_TRUE(node.get_parameter("desired_height", height));
  EXPECT_EQ(width, 64);
  EXPECT_EQ(height, 48);
}

TEST_F(RclcppFixture, PadsSmallerImageWithoutCrashing)
{
  ImagePaddingCroppingNode node(optionsWithPadding(8, 8));

  auto image = std::make_shared<sensor_msgs::msg::Image>();
  image->header.frame_id = "camera";
  image->height = 4;
  image->width = 4;
  image->encoding = "mono8";
  image->step = 4;
  image->data.resize(4 * 4, 255);

  EXPECT_NO_FATAL_FAILURE(node.imageCallback(image));
}

}  // namespace nvblox

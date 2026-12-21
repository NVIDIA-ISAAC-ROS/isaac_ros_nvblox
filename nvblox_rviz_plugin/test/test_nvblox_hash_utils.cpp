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

#include "nvblox_rviz_plugin/nvblox_hash_utils.hpp"

namespace nvblox_rviz_plugin
{

Index3D makeIndex(int32_t x, int32_t y, int32_t z)
{
  Index3D index;
  index.x = x;
  index.y = y;
  index.z = z;
  return index;
}

TEST(Index3DHash, SameIndexHashesEqual)
{
  const Index3DHash hash;
  EXPECT_EQ(hash(makeIndex(1, 2, 3)), hash(makeIndex(1, 2, 3)));
}

TEST(Index3DHash, DifferentIndicesHashDifferently)
{
  const Index3DHash hash;
  EXPECT_NE(hash(makeIndex(1, 2, 3)), hash(makeIndex(3, 2, 1)));
}

TEST(Index3DHashMapType, StoresAndRetrievesByIndex)
{
  Index3DHashMapType<int>::type map;
  map[makeIndex(0, 0, 0)] = 42;
  map[makeIndex(1, 1, 1)] = 7;

  EXPECT_EQ(map.at(makeIndex(0, 0, 0)), 42);
  EXPECT_EQ(map.at(makeIndex(1, 1, 1)), 7);
  EXPECT_EQ(map.count(makeIndex(2, 2, 2)), 0u);
}

}  // namespace nvblox_rviz_plugin

// Copyright 2026 Yadunund Vijay
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <set>
#include <string>

#include "rerun_ros_bridge/urdf_frames.hpp"

using rerun_ros_bridge::fixed_joint_children;

TEST(UrdfFrames, OnlyLinksOnFixedJointsAreTheImportersToPlace)
{
  const std::string urdf = R"(
<robot name="r">
  <link name="base"/><link name="mount"/><link name="camera"/><link name="lens"/><link name="arm"/>
  <joint name="mount_joint" type="fixed">
    <parent link="base"/>
    <child link="mount"/>
  </joint>
  <joint name="camera_joint" type="floating">
    <parent link="mount"/>
    <child link="camera"/>
  </joint>
  <joint type="fixed" name="lens_joint">
    <origin xyz="0 0 0"/>
    <parent link="camera"/>
    <child  link = "lens" />
  </joint>
  <joint name="arm_joint" type="revolute">
    <parent link="base"/>
    <child link="arm"/>
  </joint>
</robot>)";
  EXPECT_EQ(fixed_joint_children(urdf), (std::set<std::string>{"mount", "lens"}));
}

TEST(UrdfFrames, NoJointsNoLinks)
{
  EXPECT_TRUE(fixed_joint_children("<robot name=\"r\"><link name=\"base\"/></robot>").empty());
}

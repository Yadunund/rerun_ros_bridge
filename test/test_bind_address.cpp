// Copyright 2026 Yadunund Vijay
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "rerun_ros_bridge/bind_address.hpp"

using rerun_ros_bridge::is_loopback_address;
using rerun_ros_bridge::server_address;

TEST(BindAddress, LocalhostBecomesAnIpAddress) {
  EXPECT_EQ(server_address("localhost"), "127.0.0.1");
  EXPECT_TRUE(is_loopback_address(server_address("localhost")));
  EXPECT_EQ(server_address("0.0.0.0"), "0.0.0.0");
  EXPECT_EQ(server_address("[::1]"), "[::1]");
}

TEST(BindAddress, LoopbackAddresses) {
  EXPECT_TRUE(is_loopback_address("127.0.0.1"));
  EXPECT_TRUE(is_loopback_address("127.1.2.3"));
  EXPECT_TRUE(is_loopback_address("127.255.255.255"));
  EXPECT_TRUE(is_loopback_address("::1"));
  EXPECT_TRUE(is_loopback_address("[::1]"));
  EXPECT_TRUE(is_loopback_address("0:0:0:0:0:0:0:1"));
  EXPECT_TRUE(is_loopback_address("::ffff:127.0.0.1"));
}

TEST(BindAddress, ReachableAddresses) {
  EXPECT_FALSE(is_loopback_address("0.0.0.0"));
  EXPECT_FALSE(is_loopback_address("::"));
  EXPECT_FALSE(is_loopback_address("192.168.1.10"));
  EXPECT_FALSE(is_loopback_address("126.255.255.255"));
  EXPECT_FALSE(is_loopback_address("128.0.0.1"));
  EXPECT_FALSE(is_loopback_address("::ffff:10.0.0.1"));
  EXPECT_FALSE(is_loopback_address("fe80::1"));
  EXPECT_FALSE(is_loopback_address("robot.local"));
  EXPECT_FALSE(is_loopback_address(""));
}

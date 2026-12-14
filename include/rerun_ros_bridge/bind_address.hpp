// Copyright 2026 Yadunund Vijay
// SPDX-License-Identifier: Apache-2.0

#ifndef RERUN_ROS_BRIDGE__BIND_ADDRESS_HPP_
#define RERUN_ROS_BRIDGE__BIND_ADDRESS_HPP_

#include <arpa/inet.h>
#include <netinet/in.h>

#include <array>
#include <cstring>
#include <string>

namespace rerun_ros_bridge
{

/// The address Rerun's server takes for `address`: it parses IP addresses only, so `localhost`
/// becomes 127.0.0.1.
inline std::string server_address(const std::string & address)
{
  return address == "localhost" ? "127.0.0.1" : address;
}

/// True when a server on the IP address `address` only accepts connections from the same
/// computer: anything in 127.0.0.0/8, `::1` (bracketed or not) and its IPv4-mapped form.
inline bool is_loopback_address(std::string address)
{
  if (address.size() >= 2 && address.front() == '[' && address.back() == ']') {
    address = address.substr(1, address.size() - 2);
  }
  in_addr v4{};
  if (inet_pton(AF_INET, address.c_str(), &v4) == 1) {
    return (ntohl(v4.s_addr) >> 24) == 127;
  }
  in6_addr v6{};
  if (inet_pton(AF_INET6, address.c_str(), &v6) == 1) {
    if (std::memcmp(&v6, &in6addr_loopback, sizeof(v6)) == 0) {
      return true;
    }
    static const std::array<unsigned char, 12> mapped_prefix =
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0xff};
    return std::memcmp(&v6, mapped_prefix.data(), mapped_prefix.size()) == 0 &&
           v6.s6_addr[12] == 127;
  }
  return false;
}

}  // namespace rerun_ros_bridge

#endif  // RERUN_ROS_BRIDGE__BIND_ADDRESS_HPP_

// Copyright 2026 Yadunund Vijay
// SPDX-License-Identifier: Apache-2.0

#ifndef RERUN_ROS_BRIDGE__URDF_FRAMES_HPP_
#define RERUN_ROS_BRIDGE__URDF_FRAMES_HPP_

#include <regex>
#include <set>
#include <string>

namespace rerun_ros_bridge
{

// The links a URDF places with fixed joints: the child of every `<joint type="fixed">`.
// Rerun's URDF importer defines those transforms itself; a link on any other joint
// (revolute, prismatic, floating, ...) is placed only by what arrives on /tf or /tf_static.
inline std::set<std::string> fixed_joint_children(const std::string & urdf)
{
  static const std::regex joint(R"re(<joint\b([^>]*)>([\s\S]*?)</joint>)re");
  static const std::regex fixed(R"re(\btype\s*=\s*"fixed")re");
  static const std::regex child(R"re(<child\s+link\s*=\s*"([^"]+)")re");
  std::set<std::string> links;
  for (std::sregex_iterator it(urdf.begin(), urdf.end(), joint), end; it != end; ++it) {
    const std::string attributes = (*it)[1].str();
    const std::string body = (*it)[2].str();
    std::smatch c;
    if (std::regex_search(attributes, fixed) && std::regex_search(body, c, child)) {
      links.insert(c[1].str());
    }
  }
  return links;
}

// The URDF without its `<collision>` elements. Rerun's importer draws collision geometry
// alongside the visuals, and collision shapes (often boxes around cameras and grippers)
// hide the visual meshes.
inline std::string without_collisions(const std::string & urdf)
{
  static const std::regex collision(R"re(<collision\b[^>]*/>|<collision\b[\s\S]*?</collision>)re");
  return std::regex_replace(urdf, collision, "");
}

}  // namespace rerun_ros_bridge

#endif  // RERUN_ROS_BRIDGE__URDF_FRAMES_HPP_

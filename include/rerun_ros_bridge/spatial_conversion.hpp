// Copyright 2026 Yadunund Vijay
// SPDX-License-Identifier: Apache-2.0

#ifndef RERUN_ROS_BRIDGE__SPATIAL_CONVERSION_HPP_
#define RERUN_ROS_BRIDGE__SPATIAL_CONVERSION_HPP_

#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rerun.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace rerun_ros_bridge
{

/// Points and (optional) per-point colours extracted from a PointCloud2.
struct PointCloudData
{
  std::vector<rerun::Position3D> positions;
  // Empty when the cloud has neither an rgb/rgba nor an intensity field.
  std::vector<rerun::Color> colors;
};

/// Read every `stride`-th finite point of a little-endian PointCloud2. When
/// `max_points` is non-zero the stride is raised so at most that many points are
/// read. Colours come from a packed `rgb`/`rgba` field when present, otherwise
/// from `intensity` mapped through the turbo colormap (normalised per message).
PointCloudData pointcloud_to_points(
  const sensor_msgs::msg::PointCloud2 & msg, size_t stride, size_t max_points = 0);

/// A GridMap with ROS cell values (-1 -> 255 unknown, 0 free, 100 occupied),
/// posed at the grid origin. The caller supplies the coordinate frame.
rerun::GridMap occupancy_grid_to_grid_map(const nav_msgs::msg::OccupancyGrid & msg);

/// One line strip through the path's poses.
rerun::LineStrips3D path_to_line_strip(const nav_msgs::msg::Path & msg, float radius);

/// Apply `pose` (rotate, then translate) to `p`.
rerun::Position3D transform_point(
  const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Point & p);

rerun::Color to_color(const std_msgs::msg::ColorRGBA & c);

/// Sample the turbo colormap at t in [0, 1].
rerun::Color turbo(float t);

/// A string as one Rerun entity path part: characters Rerun cannot take are
/// replaced by `_`.
std::string path_part(const std::string & text);

/// The markers of one topic, logged as batched archetypes: one entity per
/// archetype group (cubes, spheres, lines, ...) and frame, instead of one per
/// marker. Publishers address markers by (ns, id); ADD replaces, DELETE removes,
/// DELETEALL empties, and every group touched since the last flush is re-logged
/// whole (a group left empty is cleared).
class MarkerBatch
{
public:
  explicit MarkerBatch(std::string root);

  /// Record one marker in coordinate frame `frame`. Returns a warning for markers
  /// that cannot be shown, or an empty string.
  std::string apply(const visualization_msgs::msg::Marker & marker, const std::string & frame);

  /// Log the groups changed by `apply` since the previous flush.
  void flush(const rerun::RecordingStream & rec);

  /// Number of markers currently held.
  size_t size() const {return markers_.size();}

  /// Entity a marker of this type in this frame is logged at.
  std::string entity_for(int32_t type, const std::string & frame);

private:
  // Archetype group of a marker type, or "" for types without a conversion.
  static const std::string & group_of(int32_t type);

  struct Stored
  {
    visualization_msgs::msg::Marker marker;
    std::string frame;
  };
  using Group = std::pair<std::string, std::string>;  // (group name, frame)

  void log_group(const rerun::RecordingStream & rec, const Group & group);
  std::string entity_for_group_name(const std::string & name, const std::string & frame);

  std::string root_;
  std::map<std::pair<std::string, int32_t>, Stored> markers_;  // by (ns, id)
  std::set<Group> dirty_;
  // First frame seen per group name; other frames get a frame suffix on the path.
  std::map<std::string, std::string> group_frame_;
  bool clear_all_{false};
};

}  // namespace rerun_ros_bridge

#endif  // RERUN_ROS_BRIDGE__SPATIAL_CONVERSION_HPP_

// Copyright 2026 Yadunund Vijay
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "rerun_ros_bridge/spatial_conversion.hpp"

using rerun_ros_bridge::covariance_to_ellipsoid;
using rerun_ros_bridge::laserscan_to_points;
using rerun_ros_bridge::MarkerBatch;
using rerun_ros_bridge::occupancy_grid_to_grid_map;
using rerun_ros_bridge::pose_arrow;
using rerun_ros_bridge::pose_to_arrow;
using rerun_ros_bridge::position_ellipse;
using rerun_ros_bridge::PositionTrail;
using rerun_ros_bridge::path_part;
using rerun_ros_bridge::pointcloud_to_points;
using rerun_ros_bridge::to_color;
using rerun_ros_bridge::transform_point;
using rerun_ros_bridge::turbo;
using sensor_msgs::msg::PointField;

namespace
{

sensor_msgs::msg::PointField field(const char * name, uint32_t offset, uint8_t datatype)
{
  sensor_msgs::msg::PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = datatype;
  f.count = 1;
  return f;
}

void put_float(std::vector<uint8_t> & data, size_t at, float v)
{
  std::memcpy(data.data() + at, &v, sizeof(v));
}

// An unorganised xyz + rgb cloud (PCL layout: 16-byte points, rgb packed as
// 0x00RRGGBB at offset 12) with `padding` unused bytes per row.
sensor_msgs::msg::PointCloud2 xyzrgb_cloud(size_t count, size_t padding)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.height = 1;
  msg.width = count;
  msg.fields = {field("x", 0, PointField::FLOAT32), field("y", 4, PointField::FLOAT32),
    field("z", 8, PointField::FLOAT32), field("rgb", 12, PointField::FLOAT32)};
  msg.point_step = 16;
  msg.row_step = msg.point_step * count + padding;
  msg.data.assign(msg.row_step, 0);
  for (size_t i = 0; i < count; ++i) {
    const size_t at = i * msg.point_step;
    put_float(msg.data, at, static_cast<float>(i));
    put_float(msg.data, at + 4, 2.f * i);
    put_float(msg.data, at + 8, 3.f * i);
    const uint32_t rgb = (0x10u * i) << 16 | 0x20u << 8 | 0x30u;  // R varies, G=0x20, B=0x30
    std::memcpy(msg.data.data() + at + 12, &rgb, 4);
  }
  return msg;
}

sensor_msgs::msg::LaserScan scan(std::vector<float> ranges)
{
  sensor_msgs::msg::LaserScan msg;
  msg.angle_min = 0.f;
  msg.angle_increment = static_cast<float>(M_PI / 2.0);
  msg.range_min = 0.1f;
  msg.range_max = 10.f;
  msg.ranges = std::move(ranges);
  return msg;
}

}  // namespace

TEST(SpatialConversion, PointCloudPositionsAndPackedRgb)
{
  const auto msg = xyzrgb_cloud(3, 5);
  const auto cloud = pointcloud_to_points(msg, 1);
  ASSERT_EQ(cloud.positions.size(), 3u);
  ASSERT_EQ(cloud.colors.size(), 3u);
  EXPECT_FLOAT_EQ(cloud.positions[2].x(), 2.f);
  EXPECT_FLOAT_EQ(cloud.positions[2].y(), 4.f);
  EXPECT_FLOAT_EQ(cloud.positions[2].z(), 6.f);
  // Point 2 packs 0x00202030: R=0x20, G=0x20, B=0x30.
  EXPECT_EQ(cloud.colors[2].r(), 0x20);
  EXPECT_EQ(cloud.colors[2].g(), 0x20);
  EXPECT_EQ(cloud.colors[2].b(), 0x30);
  EXPECT_EQ(cloud.colors[1].r(), 0x10);
}

TEST(SpatialConversion, PointCloudStrideAndNanSkipping)
{
  auto msg = xyzrgb_cloud(6, 0);
  put_float(msg.data, 2 * 16, std::numeric_limits<float>::quiet_NaN());  // point 2 invalid
  const auto every_other = pointcloud_to_points(msg, 2);                 // points 0, 2, 4
  EXPECT_EQ(every_other.positions.size(), 2u);                           // 2 dropped as NaN
  EXPECT_EQ(every_other.colors.size(), 2u);
  EXPECT_FLOAT_EQ(every_other.positions[1].x(), 4.f);
}

TEST(SpatialConversion, OrganisedCloudFollowsRowStep)
{
  // 2x2 cloud with 4 bytes of padding per row.
  auto msg = xyzrgb_cloud(2, 4);
  msg.height = 2;
  msg.data.resize(static_cast<size_t>(msg.row_step) * 2, 0);
  put_float(msg.data, msg.row_step, 10.f);
  put_float(msg.data, msg.row_step + msg.point_step, 11.f);
  const auto cloud = pointcloud_to_points(msg, 1);
  ASSERT_EQ(cloud.positions.size(), 4u);
  EXPECT_FLOAT_EQ(cloud.positions[2].x(), 10.f);
  EXPECT_FLOAT_EQ(cloud.positions[3].x(), 11.f);
}

TEST(SpatialConversion, PointCloudReadsDoubleFields)
{
  // xyz as doubles at 0/8/16: read field by field, not as packed floats.
  sensor_msgs::msg::PointCloud2 msg;
  msg.height = 1;
  msg.width = 3;
  msg.fields = {field("x", 0, PointField::FLOAT64), field("y", 8, PointField::FLOAT64),
    field("z", 16, PointField::FLOAT64)};
  msg.point_step = 24;
  msg.row_step = 24 * 3;
  msg.data.assign(msg.row_step, 0);
  for (size_t i = 0; i < 3; ++i) {
    const double v[3] = {1.0 * i, 2.0 * i, 3.0 * i};
    std::memcpy(msg.data.data() + i * 24, v, sizeof(v));
  }
  const auto cloud = pointcloud_to_points(msg, 1);
  ASSERT_EQ(cloud.positions.size(), 3u);
  EXPECT_FLOAT_EQ(cloud.positions[2].x(), 2.f);
  EXPECT_FLOAT_EQ(cloud.positions[2].y(), 4.f);
  EXPECT_FLOAT_EQ(cloud.positions[2].z(), 6.f);
}

TEST(SpatialConversion, PointCloudReadsScatteredFloatFields)
{
  // xyz as floats that are not consecutive (0, 8, 16): read field by field too.
  sensor_msgs::msg::PointCloud2 msg;
  msg.height = 1;
  msg.width = 2;
  msg.fields = {field("x", 0, PointField::FLOAT32), field("y", 8, PointField::FLOAT32),
    field("z", 16, PointField::FLOAT32)};
  msg.point_step = 20;
  msg.row_step = 40;
  msg.data.assign(40, 0);
  put_float(msg.data, 20, 7.f);
  put_float(msg.data, 28, 8.f);
  put_float(msg.data, 36, 9.f);
  const auto cloud = pointcloud_to_points(msg, 1);
  ASSERT_EQ(cloud.positions.size(), 2u);
  EXPECT_FLOAT_EQ(cloud.positions[1].x(), 7.f);
  EXPECT_FLOAT_EQ(cloud.positions[1].y(), 8.f);
  EXPECT_FLOAT_EQ(cloud.positions[1].z(), 9.f);
}

TEST(SpatialConversion, PointCloudMaxPointsRaisesStride)
{
  const auto msg = xyzrgb_cloud(10, 0);
  // ceil(10 / 4) = 3: points 0, 3, 6, 9.
  const auto capped = pointcloud_to_points(msg, 1, 4);
  ASSERT_EQ(capped.positions.size(), 4u);
  EXPECT_FLOAT_EQ(capped.positions[1].x(), 3.f);
  // A larger explicit stride wins over the cap; a cloud within budget is untouched.
  EXPECT_EQ(pointcloud_to_points(msg, 5, 4).positions.size(), 2u);
  EXPECT_EQ(pointcloud_to_points(msg, 1, 10).positions.size(), 10u);
}

TEST(SpatialConversion, PointCloudIntensityGetsTurboColours)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.height = 1;
  msg.width = 2;
  msg.fields = {field("x", 0, PointField::FLOAT32), field("y", 4, PointField::FLOAT32),
    field("z", 8, PointField::FLOAT32), field("intensity", 12, PointField::UINT16)};
  msg.point_step = 14;
  msg.row_step = 28;
  msg.data.assign(28, 0);
  const uint16_t lo = 100, hi = 900;
  std::memcpy(msg.data.data() + 12, &lo, 2);
  std::memcpy(msg.data.data() + 14 + 12, &hi, 2);
  const auto cloud = pointcloud_to_points(msg, 1);
  ASSERT_EQ(cloud.colors.size(), 2u);
  EXPECT_EQ(cloud.colors[0].rgba.rgba, turbo(0.f).rgba.rgba);
  EXPECT_EQ(cloud.colors[1].rgba.rgba, turbo(1.f).rgba.rgba);
  // Turbo runs from blue through green to red.
  EXPECT_GT(turbo(0.1f).b(), turbo(0.1f).r());
  EXPECT_GT(turbo(0.5f).g(), turbo(0.5f).b());
  EXPECT_GT(turbo(0.9f).r(), turbo(0.9f).b());
}

TEST(SpatialConversion, CloudWithoutXyzIsEmpty)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.width = 1;
  msg.height = 1;
  msg.point_step = 4;
  msg.row_step = 4;
  msg.data.assign(4, 0);
  msg.fields = {field("intensity", 0, PointField::FLOAT32)};
  EXPECT_TRUE(pointcloud_to_points(msg, 1).positions.empty());
}

TEST(SpatialConversion, TransformPointRotatesThenTranslates)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = 10.0;
  pose.position.y = 0.0;
  pose.position.z = 1.0;
  // 90 degrees about z: x -> y.
  pose.orientation.z = std::sqrt(0.5);
  pose.orientation.w = std::sqrt(0.5);
  geometry_msgs::msg::Point p;
  p.x = 1.0;
  const auto out = transform_point(pose, p);
  EXPECT_NEAR(out.x(), 10.f, 1e-5f);
  EXPECT_NEAR(out.y(), 1.f, 1e-5f);
  EXPECT_NEAR(out.z(), 1.f, 1e-5f);
}

TEST(SpatialConversion, ZeroQuaternionMeansNoRotation)
{
  geometry_msgs::msg::Pose pose;  // orientation left all-zero
  geometry_msgs::msg::Point p;
  p.x = 1.0;
  p.y = 2.0;
  p.z = 3.0;
  const auto out = transform_point(pose, p);
  EXPECT_FLOAT_EQ(out.x(), 1.f);
  EXPECT_FLOAT_EQ(out.y(), 2.f);
  EXPECT_FLOAT_EQ(out.z(), 3.f);
}

TEST(SpatialConversion, ColorRgbaToBytes)
{
  std_msgs::msg::ColorRGBA c;
  c.r = 1.0f;
  c.g = 0.5f;
  c.b = 0.0f;
  c.a = 2.0f;  // out of range is clamped
  const auto out = to_color(c);
  EXPECT_EQ(out.r(), 255);
  EXPECT_EQ(out.g(), 128);
  EXPECT_EQ(out.b(), 0);
  EXPECT_EQ(out.a(), 255);
}

TEST(SpatialConversion, PathPartIsSafe)
{
  EXPECT_EQ(path_part("obstacle markers:front"), "obstacle_markers_front");
  EXPECT_EQ(path_part("/map"), "_map");
}

namespace
{

visualization_msgs::msg::Marker marker(const char * ns, int32_t id, int32_t type, int32_t action)
{
  visualization_msgs::msg::Marker m;
  m.ns = ns;
  m.id = id;
  m.type = type;
  m.action = action;
  m.scale.x = m.scale.y = m.scale.z = 0.1;
  m.color.a = 1.0f;
  return m;
}

}  // namespace

TEST(MarkerBatch, GroupsByTypeAndFrame)
{
  using visualization_msgs::msg::Marker;
  MarkerBatch batch("markers/graph");
  EXPECT_EQ(batch.apply(marker("v", 1, Marker::CUBE, Marker::ADD), "map"), "");
  EXPECT_EQ(batch.apply(marker("v", 2, Marker::CUBE_LIST, Marker::ADD), "map"), "");
  EXPECT_EQ(batch.apply(marker("e", 1, Marker::LINE_STRIP, Marker::ADD), "map"), "");
  EXPECT_EQ(batch.size(), 3u);
  // Cubes and cube lists share one Boxes3D entity; the first frame owns the plain path.
  EXPECT_EQ(batch.entity_for(Marker::CUBE, "map"), "markers/graph/cubes");
  EXPECT_EQ(batch.entity_for(Marker::CUBE_LIST, "map"), "markers/graph/cubes");
  EXPECT_EQ(batch.entity_for(Marker::CUBE, "odom"), "markers/graph/cubes/odom");
  EXPECT_EQ(batch.entity_for(Marker::LINE_LIST, "map"), "markers/graph/lines");
}

TEST(MarkerBatch, DeleteAndDeleteAllRemoveMarkers)
{
  using visualization_msgs::msg::Marker;
  MarkerBatch batch("markers");
  batch.apply(marker("a", 1, Marker::SPHERE, Marker::ADD), "map");
  batch.apply(marker("a", 2, Marker::SPHERE, Marker::ADD), "map");
  batch.apply(marker("a", 1, Marker::SPHERE, Marker::DELETE), "map");
  EXPECT_EQ(batch.size(), 1u);
  batch.apply(marker("a", 1, Marker::SPHERE, Marker::DELETEALL), "map");
  EXPECT_EQ(batch.size(), 0u);
}

TEST(MarkerBatch, RejectsWhatItCannotShow)
{
  using visualization_msgs::msg::Marker;
  MarkerBatch batch("markers");
  EXPECT_NE(batch.apply(marker("a", 1, 99, Marker::ADD), "map"), "");
  EXPECT_NE(batch.apply(marker("a", 1, Marker::CUBE, Marker::ADD), ""), "");
  EXPECT_EQ(batch.size(), 0u);
}

TEST(MarkerBatch, FlushLogsWithoutASink)
{
  using visualization_msgs::msg::Marker;
  rerun::RecordingStream rec("rerun_ros_bridge_test");
  MarkerBatch batch("markers");
  for (int32_t type : {Marker::ARROW, Marker::CUBE, Marker::SPHERE, Marker::CYLINDER,
      Marker::LINE_STRIP, Marker::LINE_LIST, Marker::CUBE_LIST, Marker::SPHERE_LIST,
      Marker::POINTS, Marker::TEXT_VIEW_FACING, Marker::TRIANGLE_LIST})
  {
    auto m = marker("t", type, type, Marker::ADD);
    geometry_msgs::msg::Point p;
    for (int i = 0; i < 6; ++i) {
      p.x = i;
      m.points.push_back(p);
    }
    m.text = "label";
    ASSERT_EQ(batch.apply(m, "map"), "");
  }
  batch.flush(rec);
  batch.apply(marker("t", Marker::CUBE, Marker::CUBE, Marker::DELETEALL), "map");
  batch.flush(rec);
  EXPECT_EQ(batch.size(), 0u);
}

TEST(LaserScan, RangesBecomePointsInTheScanFrame)
{
  // Beams at 0, 90 and 180 degrees.
  const auto points = laserscan_to_points(scan({2.f, 3.f, 4.f}));
  ASSERT_EQ(points.size(), 3u);
  EXPECT_NEAR(points[0].x(), 2.f, 1e-5);
  EXPECT_NEAR(points[0].y(), 0.f, 1e-5);
  EXPECT_NEAR(points[1].x(), 0.f, 1e-5);
  EXPECT_NEAR(points[1].y(), 3.f, 1e-5);
  EXPECT_NEAR(points[2].x(), -4.f, 1e-5);
  EXPECT_FLOAT_EQ(points[2].z(), 0.f);
}

TEST(LaserScan, InvalidRangesAreSkipped)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  // NaN, infinity, below range_min, above range_max, then one valid beam at 4 * 90 degrees.
  const auto points = laserscan_to_points(scan({nan, inf, 0.05f, 11.f, 1.f}));
  ASSERT_EQ(points.size(), 1u);
  EXPECT_NEAR(points[0].x(), 1.f, 1e-5);
  EXPECT_NEAR(points[0].y(), 0.f, 1e-5);
  // Range limits are inclusive.
  EXPECT_EQ(laserscan_to_points(scan({0.1f, 10.f})).size(), 2u);
}

TEST(LaserScan, EmptyScanHasNoPoints)
{
  EXPECT_TRUE(laserscan_to_points(scan({})).empty());
}

TEST(PoseArrow, StartsAtThePositionAlongX)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = 1.0;
  pose.position.y = 2.0;
  pose.position.z = 3.0;
  // Quarter turn about z: +x maps to +y.
  pose.orientation.z = std::sqrt(0.5);
  pose.orientation.w = std::sqrt(0.5);
  const auto arrow = pose_arrow(pose, 2.f);
  EXPECT_FLOAT_EQ(arrow.origin.x(), 1.f);
  EXPECT_FLOAT_EQ(arrow.origin.y(), 2.f);
  EXPECT_FLOAT_EQ(arrow.origin.z(), 3.f);
  EXPECT_NEAR(arrow.vector.x(), 0.f, 1e-5);
  EXPECT_NEAR(arrow.vector.y(), 2.f, 1e-5);
  EXPECT_NEAR(arrow.vector.z(), 0.f, 1e-5);
}

TEST(PoseArrow, UnsetOrientationPointsAlongX)
{
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 0.0;
  const auto arrow = pose_arrow(pose, 0.5f);
  EXPECT_FLOAT_EQ(arrow.vector.x(), 0.5f);
  EXPECT_FLOAT_EQ(arrow.vector.y(), 0.f);
}

TEST(PositionEllipse, AxisAlignedCovariance)
{
  std::array<double, 36> cov{};
  cov[0] = 4.0;   // var x
  cov[7] = 1.0;   // var y
  const auto e = position_ellipse(cov, 2.0);
  ASSERT_TRUE(e.has_value());
  EXPECT_NEAR(e->semi_major, 4.f, 1e-5);
  EXPECT_NEAR(e->semi_minor, 2.f, 1e-5);
  EXPECT_NEAR(e->angle, 0.f, 1e-5);
}

TEST(PositionEllipse, MajorAxisFollowsTheLargerVariance)
{
  std::array<double, 36> cov{};
  cov[0] = 1.0;
  cov[7] = 9.0;
  const auto e = position_ellipse(cov, 1.0);
  ASSERT_TRUE(e.has_value());
  EXPECT_NEAR(e->semi_major, 3.f, 1e-5);
  EXPECT_NEAR(e->semi_minor, 1.f, 1e-5);
  EXPECT_NEAR(std::abs(e->angle), static_cast<float>(M_PI / 2.0), 1e-5);
}

TEST(PositionEllipse, CorrelatedCovarianceTiltsTheEllipse)
{
  // Equal variances with positive correlation: major axis along (1, 1).
  std::array<double, 36> cov{};
  cov[0] = 2.0;
  cov[7] = 2.0;
  cov[1] = 1.0;
  cov[6] = 1.0;
  const auto e = position_ellipse(cov, 1.0);
  ASSERT_TRUE(e.has_value());
  EXPECT_NEAR(e->semi_major, std::sqrt(3.f), 1e-5);
  EXPECT_NEAR(e->semi_minor, 1.f, 1e-5);
  EXPECT_NEAR(e->angle, static_cast<float>(M_PI / 4.0), 1e-5);
}

TEST(PositionEllipse, ZeroAndNonFiniteCovariance)
{
  std::array<double, 36> cov{};
  const auto zero = position_ellipse(cov, 2.0);
  ASSERT_TRUE(zero.has_value());
  EXPECT_FLOAT_EQ(zero->semi_major, 0.f);
  EXPECT_FLOAT_EQ(zero->semi_minor, 0.f);
  cov[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(position_ellipse(cov, 2.0).has_value());
}

TEST(PositionEllipse, EllipsoidIsLoggable)
{
  geometry_msgs::msg::PoseWithCovariance pose;
  pose.pose.position.x = 1.0;
  pose.covariance[0] = 0.25;
  pose.covariance[7] = 0.25;
  auto ellipsoid = covariance_to_ellipsoid(pose, 2.0, 0.01f);
  ASSERT_TRUE(ellipsoid.has_value());
  rerun::RecordingStream rec("rerun_ros_bridge_test");
  rec.log("pose/covariance", *ellipsoid);
  pose.covariance[0] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(covariance_to_ellipsoid(pose, 2.0, 0.01f).has_value());
  rec.log("pose", pose_to_arrow(pose.pose, 0.5f, 0.02f));
}

geometry_msgs::msg::Point point(double x)
{
  geometry_msgs::msg::Point p;
  p.x = x;
  return p;
}

TEST(PositionTrail, KeepsTheMostRecentPositions)
{
  PositionTrail trail(3);
  for (int i = 0; i < 5; ++i) {
    trail.add("odom", point(i));
  }
  EXPECT_EQ(trail.size(), 3u);
  rerun::RecordingStream rec("rerun_ros_bridge_test");
  rec.log("odom/trail", trail.strip(0.05f));
}

TEST(PositionTrail, RestartsWhenTheFrameChanges)
{
  PositionTrail trail(10);
  trail.add("odom", point(0));
  trail.add("odom", point(1));
  trail.add("map", point(2));
  EXPECT_EQ(trail.size(), 1u);
}

TEST(PositionTrail, ZeroLengthKeepsNothing)
{
  PositionTrail trail(0);
  trail.add("odom", point(0));
  EXPECT_EQ(trail.size(), 0u);
}

TEST(OccupancyGrid, CostmapTopicsAreRecognised)
{
  using rerun_ros_bridge::is_costmap_topic;
  EXPECT_TRUE(is_costmap_topic("/local_costmap/costmap", {}));
  EXPECT_TRUE(is_costmap_topic("/grid", {"/grid"}));
  EXPECT_FALSE(is_costmap_topic("/map", {"/grid"}));
}

TEST(OccupancyGrid, CarriesTheRequestedColormap)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.width = 2;
  grid.info.height = 1;
  grid.info.resolution = 0.05f;
  grid.data = {0, -1};
  EXPECT_TRUE(occupancy_grid_to_grid_map(grid).colormap.has_value());
  EXPECT_TRUE(
    occupancy_grid_to_grid_map(grid, rerun::components::Colormap::Costmap).colormap.has_value());
}

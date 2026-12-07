// Copyright 2026 Yadunund Vijay
// SPDX-License-Identifier: Apache-2.0

#include "rerun_ros_bridge/spatial_conversion.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iterator>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <sensor_msgs/msg/point_field.hpp>

namespace rerun_ros_bridge
{

namespace
{

using sensor_msgs::msg::PointField;
using visualization_msgs::msg::Marker;

struct Quat
{
  float x, y, z, w;
};

Quat to_quat(const geometry_msgs::msg::Quaternion & q)
{
  Quat out{static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z),
    static_cast<float>(q.w)};
  // An all-zero quaternion (unset in many publishers) means "no rotation".
  const float n = std::sqrt(out.x * out.x + out.y * out.y + out.z * out.z + out.w * out.w);
  if (n < 1e-6f) {
    return {0.f, 0.f, 0.f, 1.f};
  }
  return {out.x / n, out.y / n, out.z / n, out.w / n};
}

rerun::components::RotationQuat to_rotation(const geometry_msgs::msg::Quaternion & q)
{
  const Quat n = to_quat(q);
  return rerun::components::RotationQuat(rerun::Quaternion::from_xyzw(n.x, n.y, n.z, n.w));
}

// Rotate v by the unit quaternion q: v' = v + 2w(q x v) + 2(q x (q x v)).
rerun::Vec3D rotate(const Quat & q, float vx, float vy, float vz)
{
  const float tx = 2.f * (q.y * vz - q.z * vy);
  const float ty = 2.f * (q.z * vx - q.x * vz);
  const float tz = 2.f * (q.x * vy - q.y * vx);
  return {
    vx + q.w * tx + (q.y * tz - q.z * ty),
    vy + q.w * ty + (q.z * tx - q.x * tz),
    vz + q.w * tz + (q.x * ty - q.y * tx)};
}

rerun::components::Translation3D center_of(const Marker & m)
{
  return {static_cast<float>(m.pose.position.x), static_cast<float>(m.pose.position.y),
    static_cast<float>(m.pose.position.z)};
}

rerun::components::HalfSize3D half_size_of(const Marker & m)
{
  return {static_cast<float>(m.scale.x) / 2.f, static_cast<float>(m.scale.y) / 2.f,
    static_cast<float>(m.scale.z) / 2.f};
}

struct FieldRef
{
  uint32_t offset{0};
  uint8_t datatype{0};
  bool found{false};
};

FieldRef find_field(const sensor_msgs::msg::PointCloud2 & msg, const char * name)
{
  for (const auto & f : msg.fields) {
    if (f.name == name) {
      return {f.offset, f.datatype, true};
    }
  }
  return {};
}

// Little-endian only: big-endian clouds are rare and not produced by the
// platforms this bridge runs on.
float read_scalar(const uint8_t * p, uint8_t datatype)
{
  switch (datatype) {
    case PointField::FLOAT32: {float v; std::memcpy(&v, p, 4); return v;}
    case PointField::FLOAT64: {double v; std::memcpy(&v, p, 8); return static_cast<float>(v);}
    case PointField::UINT8: return static_cast<float>(*p);
    case PointField::INT8: return static_cast<float>(static_cast<int8_t>(*p));
    case PointField::UINT16: {uint16_t v; std::memcpy(&v, p, 2); return static_cast<float>(v);}
    case PointField::INT16: {int16_t v; std::memcpy(&v, p, 2); return static_cast<float>(v);}
    case PointField::UINT32: {uint32_t v; std::memcpy(&v, p, 4); return static_cast<float>(v);}
    case PointField::INT32: {int32_t v; std::memcpy(&v, p, 4); return static_cast<float>(v);}
    default: return std::numeric_limits<float>::quiet_NaN();
  }
}

uint8_t unit_to_byte(float v)
{
  return static_cast<uint8_t>(std::lround(std::clamp(v, 0.f, 1.f) * 255.f));
}

// Colour of the i-th point of a marker: its own when the publisher filled one per
// point, otherwise the marker colour.
rerun::Color point_color(const Marker & m, size_t i)
{
  if (m.colors.size() == m.points.size() && i < m.colors.size()) {
    return to_color(m.colors[i]);
  }
  return to_color(m.color);
}

std::vector<rerun::Position3D> marker_points(const Marker & m)
{
  std::vector<rerun::Position3D> out;
  out.reserve(m.points.size());
  for (const auto & p : m.points) {
    out.push_back(transform_point(m.pose, p));
  }
  return out;
}

// Resolve a marker mesh_resource URI to a local file. package:// URIs are
// searched under <prefix>/share/<package> for every AMENT_PREFIX_PATH entry.
std::optional<std::filesystem::path> resolve_resource(const std::string & uri)
{
  static const std::string file_scheme = "file://";
  static const std::string package_scheme = "package://";
  if (uri.rfind(file_scheme, 0) == 0) {
    return std::filesystem::path(uri.substr(file_scheme.size()));
  }
  if (uri.rfind(package_scheme, 0) != 0) {
    return std::filesystem::path(uri);
  }
  const std::string rest = uri.substr(package_scheme.size());
  const auto slash = rest.find('/');
  if (slash == std::string::npos) {
    return std::nullopt;
  }
  const std::string package = rest.substr(0, slash);
  const std::string relative = rest.substr(slash + 1);
  const char * prefixes = std::getenv("AMENT_PREFIX_PATH");
  if (prefixes == nullptr) {
    return std::nullopt;
  }
  std::stringstream ss(prefixes);
  std::string prefix;
  while (std::getline(ss, prefix, ':')) {
    const auto candidate = std::filesystem::path(prefix) / "share" / package / relative;
    if (std::filesystem::exists(candidate)) {
      return candidate;
    }
  }
  return std::nullopt;
}

}  // namespace

rerun::Color to_color(const std_msgs::msg::ColorRGBA & c)
{
  return rerun::Color(unit_to_byte(c.r), unit_to_byte(c.g), unit_to_byte(c.b), unit_to_byte(c.a));
}

rerun::Color turbo(float t)
{
  // Polynomial fit of Google's turbo colormap (Mikhail Popov).
  t = std::clamp(t, 0.f, 1.f);
  const float t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;
  const float r = 0.13572138f + 4.61539260f * t - 42.66032258f * t2 + 132.13108234f * t3 -
    152.94239396f * t4 + 59.28637943f * t5;
  const float g = 0.09140261f + 2.19418839f * t + 4.84296658f * t2 - 14.18503333f * t3 +
    4.27729857f * t4 + 2.82956604f * t5;
  const float b = 0.10667330f + 12.64194608f * t - 60.58204836f * t2 + 110.36276771f * t3 -
    89.90310912f * t4 + 27.34824973f * t5;
  return rerun::Color(unit_to_byte(r), unit_to_byte(g), unit_to_byte(b));
}

rerun::Position3D transform_point(
  const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Point & p)
{
  const auto r = rotate(to_quat(pose.orientation), static_cast<float>(p.x),
    static_cast<float>(p.y), static_cast<float>(p.z));
  return {
    r.x() + static_cast<float>(pose.position.x),
    r.y() + static_cast<float>(pose.position.y),
    r.z() + static_cast<float>(pose.position.z)};
}

PointCloudData pointcloud_to_points(
  const sensor_msgs::msg::PointCloud2 & msg, size_t stride, size_t max_points)
{
  PointCloudData out;
  const auto fx = find_field(msg, "x");
  const auto fy = find_field(msg, "y");
  const auto fz = find_field(msg, "z");
  if (!fx.found || !fy.found || !fz.found || msg.point_step == 0) {
    return out;
  }
  auto frgb = find_field(msg, "rgb");
  if (!frgb.found) {
    frgb = find_field(msg, "rgba");
  }
  const auto fintensity = find_field(msg, "intensity");
  // PCL lays x, y and z out as three consecutive floats; one copy reads all of them.
  const bool packed_xyz = fx.datatype == PointField::FLOAT32 &&
    fy.datatype == PointField::FLOAT32 && fz.datatype == PointField::FLOAT32 &&
    fy.offset == fx.offset + 4 && fz.offset == fx.offset + 8;
  const size_t total = static_cast<size_t>(msg.width) * msg.height;
  stride = std::max<size_t>(1, stride);
  if (max_points > 0 && total > max_points) {
    stride = std::max(stride, (total + max_points - 1) / max_points);
  }
  out.positions.reserve(total / stride + 1);
  std::vector<float> intensities;
  if (frgb.found) {
    out.colors.reserve(total / stride + 1);
  } else if (fintensity.found) {
    intensities.reserve(total / stride + 1);
  }

  for (size_t i = 0; i < total; i += stride) {
    // An unorganised cloud is one row, so its row_step plays no part.
    const size_t base = msg.height == 1 ? i * msg.point_step :
      (i / msg.width) * msg.row_step + (i % msg.width) * msg.point_step;
    if (base + msg.point_step > msg.data.size()) {
      break;
    }
    const uint8_t * p = msg.data.data() + base;
    float xyz[3];
    if (packed_xyz) {
      std::memcpy(xyz, p + fx.offset, sizeof(xyz));
    } else {
      xyz[0] = read_scalar(p + fx.offset, fx.datatype);
      xyz[1] = read_scalar(p + fy.offset, fy.datatype);
      xyz[2] = read_scalar(p + fz.offset, fz.datatype);
    }
    if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) {
      continue;
    }
    out.positions.emplace_back(xyz[0], xyz[1], xyz[2]);
    if (frgb.found) {
      // PCL packs colour as a little-endian 0x00RRGGBB (or AARRGGBB) word, so
      // the bytes in memory are B, G, R, A.
      const uint8_t * c = p + frgb.offset;
      out.colors.emplace_back(c[2], c[1], c[0]);
    } else if (fintensity.found) {
      intensities.push_back(read_scalar(p + fintensity.offset, fintensity.datatype));
    }
  }

  if (!intensities.empty()) {
    float lo = std::numeric_limits<float>::infinity();
    float hi = -std::numeric_limits<float>::infinity();
    for (float v : intensities) {
      if (std::isfinite(v)) {
        lo = std::min(lo, v);
        hi = std::max(hi, v);
      }
    }
    const float span = hi > lo ? hi - lo : 1.f;
    out.colors.reserve(intensities.size());
    for (float v : intensities) {
      out.colors.push_back(turbo(std::isfinite(v) ? (v - lo) / span : 0.f));
    }
  }
  return out;
}

bool is_costmap_topic(const std::string & topic, const std::vector<std::string> & costmap_topics)
{
  return topic.find("costmap") != std::string::npos ||
         std::find(costmap_topics.begin(), costmap_topics.end(), topic) != costmap_topics.end();
}

rerun::GridMap occupancy_grid_to_grid_map(
  const nav_msgs::msg::OccupancyGrid & msg, rerun::components::Colormap colormap)
{
  const uint32_t width = msg.info.width;
  const uint32_t height = msg.info.height;
  // GridMap is an image whose first row is its top edge and whose lower-left
  // corner sits at the translation; OccupancyGrid row 0 is the row at the
  // origin. Reversing the rows lines the two up. int8 -1 (unknown) becomes 255,
  // which Rerun's grid colormaps treat as unknown.
  std::vector<uint8_t> cells;
  cells.reserve(msg.data.size());
  const size_t rows = width > 0 ? msg.data.size() / width : 0;
  for (size_t r = rows; r-- > 0;) {
    const auto begin = msg.data.begin() + static_cast<std::ptrdiff_t>(r * width);
    std::transform(begin, begin + width, std::back_inserter(cells),
      [](int8_t v) {return static_cast<uint8_t>(v);});
  }

  const auto & origin = msg.info.origin;
  return rerun::GridMap()
         .with_data(rerun::ImageBuffer(rerun::Collection<uint8_t>::take_ownership(std::move(cells))))
         .with_format(rerun::components::ImageFormat(
      {width, height}, rerun::ColorModel::L, rerun::ChannelDatatype::U8))
         .with_cell_size(msg.info.resolution)
         .with_translation(rerun::components::Translation3D(
      static_cast<float>(origin.position.x), static_cast<float>(origin.position.y),
      static_cast<float>(origin.position.z)))
         .with_quaternion(to_rotation(origin.orientation))
         .with_colormap(colormap);
}

rerun::LineStrips3D path_to_line_strip(const nav_msgs::msg::Path & msg, float radius)
{
  std::vector<rerun::Vec3D> points;
  points.reserve(msg.poses.size());
  for (const auto & p : msg.poses) {
    points.emplace_back(static_cast<float>(p.pose.position.x),
      static_cast<float>(p.pose.position.y), static_cast<float>(p.pose.position.z));
  }
  return rerun::LineStrips3D({rerun::components::LineStrip3D(std::move(points))})
         .with_radii({radius});
}

std::vector<rerun::Position3D> laserscan_to_points(const sensor_msgs::msg::LaserScan & msg)
{
  std::vector<rerun::Position3D> points;
  points.reserve(msg.ranges.size());
  for (size_t i = 0; i < msg.ranges.size(); ++i) {
    const float range = msg.ranges[i];
    if (!std::isfinite(range) || range < msg.range_min || range > msg.range_max) {
      continue;
    }
    const float angle = msg.angle_min + static_cast<float>(i) * msg.angle_increment;
    points.emplace_back(range * std::cos(angle), range * std::sin(angle), 0.f);
  }
  return points;
}

PoseArrow pose_arrow(const geometry_msgs::msg::Pose & pose, float length)
{
  return {
    {static_cast<float>(pose.position.x), static_cast<float>(pose.position.y),
      static_cast<float>(pose.position.z)},
    rotate(to_quat(pose.orientation), length, 0.f, 0.f)};
}

rerun::Arrows3D pose_to_arrow(const geometry_msgs::msg::Pose & pose, float length, float radius)
{
  const auto arrow = pose_arrow(pose, length);
  return rerun::Arrows3D::from_vectors({arrow.vector}).with_origins({arrow.origin})
         .with_radii({radius});
}

std::optional<PositionEllipse> position_ellipse(
  const std::array<double, 36> & covariance, double sigma)
{
  const double xx = covariance[0];
  const double yy = covariance[7];
  // Only the symmetric part of the off-diagonal terms is meaningful.
  const double xy = 0.5 * (covariance[1] + covariance[6]);
  if (!std::isfinite(xx) || !std::isfinite(yy) || !std::isfinite(xy)) {
    return std::nullopt;
  }
  const double mean = 0.5 * (xx + yy);
  const double spread = std::hypot(0.5 * (xx - yy), xy);
  const double major_var = std::max(0.0, mean + spread);
  const double minor_var = std::max(0.0, mean - spread);
  return PositionEllipse{
    static_cast<float>(0.5 * std::atan2(2.0 * xy, xx - yy)),
    static_cast<float>(sigma * std::sqrt(major_var)),
    static_cast<float>(sigma * std::sqrt(minor_var))};
}

std::optional<rerun::Ellipsoids3D> covariance_to_ellipsoid(
  const geometry_msgs::msg::PoseWithCovariance & pose, double sigma, float line_radius)
{
  const auto ellipse = position_ellipse(pose.covariance, sigma);
  if (!ellipse) {
    return std::nullopt;
  }
  // The ellipse lies in the xy plane; its thickness only keeps the ellipsoid valid.
  constexpr float kThickness = 1e-3f;
  const float half = 0.5f * ellipse->angle;
  const rerun::components::Translation3D center(static_cast<float>(pose.pose.position.x),
    static_cast<float>(pose.pose.position.y), static_cast<float>(pose.pose.position.z));
  const rerun::components::HalfSize3D half_size(
    ellipse->semi_major, ellipse->semi_minor, kThickness);
  const rerun::components::RotationQuat rotation(
    rerun::Quaternion::from_xyzw(0.f, 0.f, std::sin(half), std::cos(half)));
  return rerun::Ellipsoids3D::from_centers_and_half_sizes({center}, {half_size})
         .with_quaternions({rotation}).with_line_radii({line_radius});
}

PositionTrail::PositionTrail(size_t max_points)
: max_points_(max_points)
{
}

void PositionTrail::add(const std::string & frame, const geometry_msgs::msg::Point & position)
{
  if (max_points_ == 0) {
    return;
  }
  if (frame != frame_) {
    points_.clear();
    frame_ = frame;
  }
  points_.emplace_back(static_cast<float>(position.x), static_cast<float>(position.y),
    static_cast<float>(position.z));
  while (points_.size() > max_points_) {
    points_.pop_front();
  }
}

rerun::LineStrips3D PositionTrail::strip(float radius) const
{
  if (points_.size() < 2) {
    return rerun::LineStrips3D(std::vector<rerun::components::LineStrip3D>{});
  }
  return rerun::LineStrips3D({rerun::components::LineStrip3D(
      std::vector<rerun::Vec3D>(points_.begin(), points_.end()))}).with_radii({radius});
}

std::string path_part(const std::string & text)
{
  std::string part = text;
  for (char & c : part) {
    const bool ok = std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-' || c == '.';
    if (!ok) {
      c = '_';
    }
  }
  return part;
}

MarkerBatch::MarkerBatch(std::string root)
: root_(std::move(root))
{
}

const std::string & MarkerBatch::group_of(int32_t type)
{
  // Returned by reference: log_group asks for every stored marker's group on each flush.
  static const std::string cubes = "cubes", spheres = "spheres", cylinders = "cylinders",
    arrows = "arrows", lines = "lines", points = "points", labels = "labels",
    triangles = "triangles", meshes = "meshes", none;
  switch (type) {
    case Marker::CUBE: case Marker::CUBE_LIST: return cubes;
    case Marker::SPHERE: case Marker::SPHERE_LIST: return spheres;
    case Marker::CYLINDER: return cylinders;
    case Marker::ARROW: return arrows;
    case Marker::LINE_STRIP: case Marker::LINE_LIST: return lines;
    case Marker::POINTS: return points;
    case Marker::TEXT_VIEW_FACING: return labels;
    case Marker::TRIANGLE_LIST: return triangles;
    case Marker::MESH_RESOURCE: return meshes;
    default: return none;
  }
}

std::string MarkerBatch::entity_for(int32_t type, const std::string & frame)
{
  const std::string group = group_of(type);
  auto it = group_frame_.find(group);
  if (it == group_frame_.end()) {
    group_frame_[group] = frame;
    return root_ + "/" + group;
  }
  if (it->second == frame) {
    return root_ + "/" + group;
  }
  return root_ + "/" + group + "/" + path_part(frame);
}

std::string MarkerBatch::apply(const Marker & m, const std::string & frame)
{
  if (m.action == Marker::DELETEALL) {
    markers_.clear();
    dirty_.clear();
    clear_all_ = true;
    return "";
  }
  const auto key = std::make_pair(m.ns, m.id);
  if (m.action == Marker::DELETE) {
    auto it = markers_.find(key);
    if (it != markers_.end()) {
      dirty_.insert({group_of(it->second.marker.type), it->second.frame});
      markers_.erase(it);
    }
    return "";
  }
  if (m.action != Marker::ADD) {
    return "";
  }
  const std::string group = group_of(m.type);
  if (group.empty()) {
    return "unsupported marker type " + std::to_string(m.type);
  }
  if (frame.empty()) {
    return "marker without a frame_id";
  }
  auto it = markers_.find(key);
  if (it != markers_.end()) {
    // A marker may change type or frame between updates; its old group shrinks.
    dirty_.insert({group_of(it->second.marker.type), it->second.frame});
    it->second = Stored{m, frame};
  } else {
    markers_.emplace(key, Stored{m, frame});
  }
  dirty_.insert({group, frame});
  return "";
}

void MarkerBatch::flush(const rerun::RecordingStream & rec)
{
  if (clear_all_) {
    // DELETEALL is usually followed by the replacement markers in the same
    // message; the clear goes first so only they remain.
    rec.log(root_, rerun::Clear::RECURSIVE);
    clear_all_ = false;
  }
  for (const auto & group : dirty_) {
    log_group(rec, group);
  }
  dirty_.clear();
}

void MarkerBatch::log_group(const rerun::RecordingStream & rec, const Group & group)
{
  const auto & [name, frame] = group;
  std::vector<const Marker *> members;
  for (const auto & [key, stored] : markers_) {
    if (stored.frame == frame && group_of(stored.marker.type) == name) {
      members.push_back(&stored.marker);
    }
  }
  const std::string entity = entity_for(members.empty() ? -1 : members.front()->type, frame);
  const std::string group_entity = members.empty() ?
    entity_for_group_name(name, frame) : entity;
  if (members.empty()) {
    rec.log(group_entity, rerun::Clear::RECURSIVE);
    return;
  }
  const rerun::CoordinateFrame in_frame(frame);

  if (name == "cubes" || name == "spheres") {
    std::vector<rerun::components::Translation3D> centers;
    std::vector<rerun::components::HalfSize3D> halves;
    std::vector<rerun::components::RotationQuat> quats;
    std::vector<rerun::Color> colors;
    for (const Marker * m : members) {
      const auto q = to_rotation(m->pose.orientation);
      if (m->type == Marker::CUBE || m->type == Marker::SPHERE) {
        centers.push_back(center_of(*m));
        halves.push_back(half_size_of(*m));
        quats.push_back(q);
        colors.push_back(to_color(m->color));
        continue;
      }
      const auto pts = marker_points(*m);
      for (size_t i = 0; i < pts.size(); ++i) {
        centers.emplace_back(pts[i].x(), pts[i].y(), pts[i].z());
        halves.push_back(half_size_of(*m));
        quats.push_back(q);
        colors.push_back(point_color(*m, i));
      }
    }
    if (name == "cubes") {
      rec.log(entity, rerun::Boxes3D::from_centers_and_half_sizes(centers, halves)
        .with_quaternions(quats).with_colors(colors)
        .with_fill_mode(rerun::components::FillMode::Solid), in_frame);
    } else {
      rec.log(entity, rerun::Ellipsoids3D::from_centers_and_half_sizes(centers, halves)
        .with_quaternions(quats).with_colors(colors)
        .with_fill_mode(rerun::components::FillMode::Solid), in_frame);
    }
  } else if (name == "cylinders") {
    std::vector<rerun::components::Length> lengths;
    std::vector<rerun::components::Radius> radii;
    std::vector<rerun::components::Translation3D> centers;
    std::vector<rerun::components::RotationQuat> quats;
    std::vector<rerun::Color> colors;
    for (const Marker * m : members) {
      // Both ROS and Rerun cylinders extend along the local z axis.
      lengths.emplace_back(static_cast<float>(m->scale.z));
      radii.emplace_back(static_cast<float>(m->scale.x) / 2.f);
      centers.push_back(center_of(*m));
      quats.push_back(to_rotation(m->pose.orientation));
      colors.push_back(to_color(m->color));
    }
    rec.log(entity, rerun::Cylinders3D::from_lengths_and_radii(lengths, radii)
      .with_centers(centers).with_quaternions(quats).with_colors(colors)
      .with_fill_mode(rerun::components::FillMode::Solid), in_frame);
  } else if (name == "arrows") {
    std::vector<rerun::components::Vector3D> vectors;
    std::vector<rerun::Position3D> origins;
    std::vector<rerun::components::Radius> radii;
    std::vector<rerun::Color> colors;
    for (const Marker * m : members) {
      const auto sx = static_cast<float>(m->scale.x);
      const auto sy = static_cast<float>(m->scale.y);
      if (m->points.size() >= 2) {
        // Two points: start and end; scale.x is the shaft diameter.
        const auto a = transform_point(m->pose, m->points[0]);
        const auto b = transform_point(m->pose, m->points[1]);
        origins.push_back(a);
        vectors.emplace_back(b.x() - a.x(), b.y() - a.y(), b.z() - a.z());
        radii.emplace_back(sx / 2.f);
      } else {
        // Pose form: the arrow points along the pose's +x, scale.x is its
        // length and scale.y its width.
        const auto c = center_of(*m);
        origins.emplace_back(c.x(), c.y(), c.z());
        const auto v = rotate(to_quat(m->pose.orientation), sx, 0.f, 0.f);
        vectors.emplace_back(v.x(), v.y(), v.z());
        radii.emplace_back(sy / 2.f);
      }
      colors.push_back(to_color(m->color));
    }
    rec.log(entity, rerun::Arrows3D::from_vectors(vectors).with_origins(origins)
      .with_radii(radii).with_colors(colors), in_frame);
  } else if (name == "lines") {
    std::vector<rerun::components::LineStrip3D> strips;
    std::vector<rerun::components::Radius> radii;
    std::vector<rerun::Color> colors;
    for (const Marker * m : members) {
      const auto pts = marker_points(*m);
      const rerun::components::Radius radius(static_cast<float>(m->scale.x) / 2.f);
      if (m->type == Marker::LINE_STRIP) {
        std::vector<rerun::Vec3D> strip;
        strip.reserve(pts.size());
        for (const auto & p : pts) {
          strip.push_back(p.xyz);
        }
        strips.emplace_back(std::move(strip));
        radii.push_back(radius);
        colors.push_back(to_color(m->color));
        continue;
      }
      for (size_t i = 0; i + 1 < pts.size(); i += 2) {
        strips.emplace_back(std::vector<rerun::Vec3D>{pts[i].xyz, pts[i + 1].xyz});
        radii.push_back(radius);
        colors.push_back(point_color(*m, i));
      }
    }
    rec.log(entity, rerun::LineStrips3D(strips).with_radii(radii).with_colors(colors), in_frame);
  } else if (name == "points" || name == "labels") {
    std::vector<rerun::Position3D> positions;
    std::vector<rerun::components::Radius> radii;
    std::vector<rerun::Color> colors;
    std::vector<rerun::components::Text> labels;
    for (const Marker * m : members) {
      if (m->type == Marker::TEXT_VIEW_FACING) {
        const auto c = center_of(*m);
        positions.emplace_back(c.x(), c.y(), c.z());
        // The anchor dot scales with the text height (scale.z), so labels on a tabletop
        // and labels in a warehouse both stay unobtrusive.
        radii.emplace_back(m->scale.z > 0.0 ? static_cast<float>(m->scale.z) * 0.1f : 0.02f);
        colors.push_back(to_color(m->color));
        labels.emplace_back(m->text);
        continue;
      }
      const auto pts = marker_points(*m);
      for (size_t i = 0; i < pts.size(); ++i) {
        positions.push_back(pts[i]);
        radii.emplace_back(static_cast<float>(m->scale.x) / 2.f);
        colors.push_back(point_color(*m, i));
      }
    }
    auto points = rerun::Points3D(positions).with_radii(radii).with_colors(colors);
    if (name == "labels") {
      points = std::move(points).with_labels(labels).with_show_labels(true);
    }
    rec.log(entity, points, in_frame);
  } else if (name == "triangles") {
    // Every triplet of positions is a triangle, so all members concatenate.
    std::vector<rerun::Position3D> positions;
    std::vector<rerun::Color> colors;
    for (const Marker * m : members) {
      const auto pts = marker_points(*m);
      for (size_t i = 0; i < pts.size(); ++i) {
        positions.push_back(pts[i]);
        colors.push_back(point_color(*m, i));
      }
    }
    rec.log(entity, rerun::Mesh3D(positions).with_vertex_colors(colors), in_frame);
  } else if (name == "meshes") {
    // Assets cannot share an entity; each marker keeps one under the group.
    rec.log(entity, rerun::Clear::RECURSIVE);
    for (const Marker * m : members) {
      const auto path = resolve_resource(m->mesh_resource);
      if (!path) {
        continue;
      }
      auto asset = rerun::Asset3D::from_file_path(*path);
      if (asset.is_err()) {
        continue;
      }
      if (!m->mesh_use_embedded_materials) {
        asset.value = std::move(asset.value).with_albedo_factor(
          rerun::components::AlbedoFactor(to_color(m->color).rgba));
      }
      // An instance pose keeps the entity in `frame` and is not inherited.
      rec.log(entity + "/" + path_part(m->ns) + "/" + std::to_string(m->id), asset.value,
        rerun::InstancePoses3D().with_translations({center_of(*m)})
        .with_quaternions({to_rotation(m->pose.orientation)})
        .with_scales({rerun::components::Scale3D(static_cast<float>(m->scale.x),
          static_cast<float>(m->scale.y), static_cast<float>(m->scale.z))}), in_frame);
    }
  }
}

std::string MarkerBatch::entity_for_group_name(const std::string & name, const std::string & frame)
{
  auto it = group_frame_.find(name);
  if (it == group_frame_.end() || it->second == frame) {
    return root_ + "/" + name;
  }
  return root_ + "/" + name + "/" + path_part(frame);
}

}  // namespace rerun_ros_bridge
